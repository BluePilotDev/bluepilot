"""Name where each drive started and ended, for the Companion's drive list.

Runs when enabled, while parked with a paired phone. Each route's first and last GPS fix comes from its qlogs. OpenStreetMap
Nominatim names them ("Springfield, IL"). Coordinates are rounded to 0.01 degrees (about 1 km) before they leave the
comma, and names are cached by that rounded key, so a place is looked up once. The result goes in the route's
metrics_cache file, which companion.cached_route_summary reads; older caches with other fields are kept and merged.
"""
import fcntl
import json
import logging
import math
import os
import tempfile
import time
import urllib.error
import urllib.request
from contextlib import contextmanager, suppress
from pathlib import Path

from bluepilot.backend.companion import QLOG_NAMES, external_recording_root, recording_index, route_clips
from bluepilot.backend.config import METRICS_CACHE, ROUTES_DIR
from bluepilot.system.bluetooth import setup

PROCESS = "bp_route_places"
GEOCODE_CACHE = Path(METRICS_CACHE) / "geocoding_cache.json"
NOMINATIM = "https://nominatim.openstreetmap.org/reverse?lat={lat}&lon={lon}&format=json&zoom=10"
USER_AGENT = "BluePilot/1.0 (drive place names)"
REQUEST_SPACING = 1.0  # Nominatim's usage policy: at most one request a second
SETTLE_SECONDS = 120  # a route still being written is named on a later pass
PASS_SECONDS = 300
ROUTES_PER_PASS = 20
RETRY_SECONDS = 1800

log = logging.getLogger(__name__)


def _key(lat, lon):
    return f"{lat:.2f}_{lon:.2f}"


class Geocoder:
    def __init__(self, cache_file=GEOCODE_CACHE, opener=urllib.request.urlopen, clock=time.monotonic, sleep=time.sleep):
        self.cache_file = Path(cache_file)
        self.opener, self.clock, self.sleep = opener, clock, sleep
        self.last_request = -math.inf
        self.cache = {}
        with suppress(OSError, ValueError):
            if isinstance(loaded := json.loads(self.cache_file.read_text()), dict):
                self.cache = {key: value for key, value in loaded.items() if value is None or isinstance(value, str)}

    def name(self, lat, lon):
        """The place's name, None for a place with no name, or raises OSError while offline."""
        key = _key(lat, lon)
        if key in self.cache:
            return self.cache[key]
        if (wait := REQUEST_SPACING - (self.clock() - self.last_request)) > 0:
            self.sleep(wait)
        # Manager can still be stopping this process. Check again after the rate-limit
        # wait, including between the two endpoints of the same drive.
        if not setup.can_name_drives():
            raise PermissionError("Drive place lookup is off")
        request = urllib.request.Request(NOMINATIM.format(lat=f"{lat:.2f}", lon=f"{lon:.2f}"), headers={"User-Agent": USER_AGENT})
        try:
            with self.opener(request, timeout=5) as response:
                data = json.loads(response.read(64 * 1024))
        except ValueError:
            data = {}
        finally:
            self.last_request = self.clock()
        address = data.get("address", {}) if isinstance(data, dict) else {}
        city = next((address[part] for part in ("city", "town", "village", "county") if isinstance(address.get(part), str)), None)
        state = address.get("state") if isinstance(address.get("state"), str) else None
        place = ", ".join(part for part in (city, state) if part) or None
        self.cache[key] = place[:120] if place else None
        self._save()
        return self.cache[key]

    def _save(self):
        temporary = self.cache_file.with_suffix(".tmp")
        with suppress(OSError):
            self.cache_file.parent.mkdir(parents=True, exist_ok=True)
            temporary.write_text(json.dumps(self.cache, separators=(",", ":")))
            os.replace(temporary, self.cache_file)


def _fix(clip, last):
    """The first (or last) GPS fix in one clip's qlog, as (lat, lon)."""
    from openpilot.tools.lib.logreader import LogReader

    qlog = next((path for name in QLOG_NAMES if (path := clip / name).is_file() and not path.is_symlink()), None)
    if qlog is None:
        return None
    found = None
    with suppress(Exception):  # a damaged log names nothing rather than stopping the pass
        for msg in LogReader(str(qlog), sort_by_time=True):
            if msg.which() not in ("gpsLocationExternal", "gpsLocation"):
                continue
            gps = getattr(msg, msg.which())
            if gps.hasFix and abs(gps.latitude) <= 90 and abs(gps.longitude) <= 180 and (gps.latitude or gps.longitude):
                found = (gps.latitude, gps.longitude)
                if not last:
                    break
    return found


def route_ends(clips):
    """The route's first fix, from its earliest clip that has one, and its last fix, from its latest."""
    ordered = [path for path, _ in clips.values()]
    start = next((fix for clip in ordered if (fix := _fix(clip, last=False))), None)
    end = next((fix for clip in reversed(ordered) if (fix := _fix(clip, last=True))), None) if start else None
    return start, end


def _cache(route):
    path = Path(METRICS_CACHE) / f"{route}.json"
    with suppress(OSError, ValueError):
        if not path.is_symlink() and isinstance(cached := json.loads(path.read_text()), dict):
            return path, cached, path.stat().st_mtime_ns
    return path, {}, None


def name_route(route, clips, geocoder, now=time.time):  # noqa: TID251  # compared with file mtimes, which are wall time
    """Name the route: "cached" (already named), "waiting" (still being written), "named", or "failed" (lookup failed)."""
    try:
        newest = max(clip.stat().st_mtime_ns for clip, _ in clips.values())
    except (OSError, ValueError):
        return "cached"
    path, cached, written = _cache(route)
    if written is not None and written >= newest and "start_location" in cached:
        return "cached"
    if now() - newest / 1e9 < SETTLE_SECONDS:
        return "waiting"
    start, end = route_ends(clips)
    try:
        names = {"start_location": geocoder.name(*start) if start else None,
                 "end_location": geocoder.name(*end) if end else None}
    except (OSError, urllib.error.URLError, TimeoutError) as error:
        log.info("Place lookup for %s failed: %s", route, error)
        return "failed"
    temporary = path.with_suffix(".tmp")
    with suppress(OSError):
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary.write_text(json.dumps({**cached, **names}))
        os.replace(temporary, path)
    return "named"


def run_pass(geocoder, retry_after, now=time.time, monotonic=time.monotonic):  # noqa: TID251  # file mtimes are wall time
    external = external_recording_root()
    looked_up = 0
    for route in recording_index(ROUTES_DIR, external=external):
        if looked_up >= ROUTES_PER_PASS or not setup.can_name_drives():
            break
        name = route["baseName"]
        if retry_after.get(name, 0) > monotonic():
            continue
        result = name_route(name, route_clips(ROUTES_DIR, name, external=external), geocoder, now)
        if result == "failed":
            retry_after[name] = monotonic() + RETRY_SECONDS
        looked_up += result in ("named", "failed")


@contextmanager
def _exclusive_cache():
    # Never wait on a network request in the Bluetooth action. Retry after the active pass finishes.
    root = Path(METRICS_CACHE)
    root.mkdir(parents=True, exist_ok=True)
    with (root / ".places.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield root


def clear_labels():
    """Remove only lookup data. Preserve legacy metrics and their freshness relative to recordings."""
    with _exclusive_cache() as root:
        if setup.drive_places_enabled():
            raise PermissionError("Turn off Drive place names on the comma first.")
        (root / GEOCODE_CACHE.name).unlink(missing_ok=True)
        cleared = 0
        unreadable = False
        for path in root.glob("*.json"):
            if path.is_symlink() or not path.is_file():
                continue
            try:
                stat = path.stat()
                data = json.loads(path.read_text())
            except (OSError, ValueError):
                # Preserve unreadable metrics but finish the other routes before reporting a partial result.
                unreadable = True
                continue
            if not isinstance(data, dict) or not {"start_location", "end_location"}.intersection(data):
                continue
            data.pop("start_location", None)
            data.pop("end_location", None)
            with tempfile.NamedTemporaryFile(dir=root, mode="w", delete=False) as output:
                temporary = Path(output.name)
                try:
                    json.dump(data, output)
                    output.flush()
                    os.fchmod(output.fileno(), stat.st_mode & 0o777)
                    os.utime(temporary, ns=(stat.st_atime_ns, stat.st_mtime_ns))
                    os.replace(temporary, path)
                finally:
                    temporary.unlink(missing_ok=True)
            cleared += 1
        if unreadable:
            raise ValueError("Could not read all route caches")
        return cleared


def main():
    retry_after = {}
    while True:
        try:
            with _exclusive_cache():
                # Reload after a clear, including when consent was quickly re-enabled.
                run_pass(Geocoder(), retry_after)
        except BlockingIOError:
            pass
        except Exception:
            log.exception("Route place pass failed")
        time.sleep(PASS_SECONDS)


if __name__ == "__main__":
    main()
