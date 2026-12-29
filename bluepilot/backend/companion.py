"""Recorded routes and display preferences for the phone app."""
import json
import math
import os
import re
from contextlib import contextmanager, suppress
from dataclasses import dataclass, field
from datetime import datetime
from functools import lru_cache
from io import BytesIO
from itertools import pairwise
from pathlib import Path
from threading import Lock

from bluepilot.backend.config import CAMERA_FILES, METRICS_CACHE, THUMBNAIL_CACHE
from bluepilot.backend.route_clock import parse_route_datetime

PAGE_SIZE = 40
ROUTE = re.compile(r"([a-zA-Z0-9_-]+)--([0-9]+)")
CAMERAS = set(CAMERA_FILES)
QLOG_NAMES = ('qlog.zst', 'qlog.bz2', 'qlog')
RLOG_NAMES = ('rlog.zst', 'rlog.bz2', 'rlog')
MAX_THUMBNAIL_BYTES = 2400
MAX_SOURCE_JPEG_BYTES = 512 * 1024
MAX_FULL_LOG_BYTES = 160 * 1024 * 1024
MAX_TIMELINE_LOG_BYTES = 8 * 1024 * 1024
FRAME_PERIOD_NS = 50_000_000
NANOSECONDS = 1_000_000_000
ACTIVITY_GAP_NS = 600_000_000
MAX_ACTIVITY_CHANGES = 320
MAX_LANE_SAMPLE_GAP_NS = NANOSECONDS
# openpilot's lane-change warnings: the drive's lane-change events stand for them, so they are not counted as alerts.
LANE_CHANGE_WARNINGS = {"preLaneChangeLeft", "preLaneChangeRight", "laneChange", "laneChangeBlocked"}
STOPPED_MPS, MOVING_MPS = .25, 1.0  # a stop starts below STOPPED_MPS after moving, and ends above MOVING_MPS
MIN_STOP_NS = 2 * NANOSECONDS
CAMERA_INDEX = {
    'lq': 'qNarrowRoadEncodeIdx',
    'front': 'narrowRoadEncodeIdx',
    'wide': 'wideRoadEncodeIdx',
    'driver': 'cabinEncodeIdx',
}
DISPLAY_PREFERENCES = {
    'onroadBorder': ('BPHideOnroadBorder', True),
    'rainbowLines': ('BPRainbowLines', False),
    'steeringWheelAnimation': ('BPAnimateSteeringWheel', False),
}
COMPANION_DISPLAY_PREFERENCES = {
    **DISPLAY_PREFERENCES,
    'seasonalTheme': ('BPThemeAutoSeasonal', False),
    'laneChangeAnimation': ('BPLaneChangeAnimation', False),
}


def external_recording_root():
    from openpilot.common.hardware.hw import Paths

    root = Path(Paths.log_root_external())
    with suppress(OSError):
        if not root.is_symlink() and root.is_mount():
            return root
    return None


def recording_directory(directory, clip, *, external=None):
    """Resolve an exact segment name, preferring its internal copy during a move."""
    if ROUTE.fullmatch(clip):
        for root in (directory, external):
            if root is not None:
                path = Path(root) / clip
                with suppress(OSError):
                    if not path.is_symlink() and path.is_dir():
                        return path
    return None


def _recording_entries(directory, external, route=None):
    seen = set()
    for root, external_source in ((directory, False), (external, True)):
        if root is None:
            continue
        with suppress(OSError), os.scandir(root) as entries:
            for entry in entries:
                match = ROUTE.fullmatch(entry.name)
                if not match or (route is not None and match[1] != route):
                    continue
                number = int(match[2])
                key = match[1], number
                if number >= 1 << 22 or key in seen:
                    continue
                with suppress(OSError):
                    if entry.is_dir(follow_symlinks=False):
                        seen.add(key)
                        yield key, entry, external_source


def _segment_cameras(entry):
    with suppress(OSError), os.scandir(entry.path) as files:
        names = {item.name for item in files if item.is_file(follow_symlinks=False)}
        return [camera for camera, filename in CAMERA_FILES.items() if filename in names]
    return []


def recording_index(directory, *, external=None):
    routes = {}
    external_segments = {}
    for (name, _), entry, external_source in _recording_entries(directory, external):
        route = routes.get(name)
        if route is None:
            recorded = parse_route_datetime(name)
            if recorded is None:
                try:
                    recorded = datetime.fromtimestamp(entry.stat(follow_symlinks=False).st_mtime)
                except OSError:
                    continue
            # With the comma's offset: without one the phone reads the comma's UTC clock as its own local time.
            route = routes[name] = {'baseName': name, 'timestamp': recorded.astimezone().isoformat(), 'segments': 0,
                                    'cameras': set()}
        route['segments'] += 1
        if external_source:
            external_segments[name] = external_segments.get(name, 0) + 1
        if route['cameras'] != CAMERAS:
            route['cameras'].update(_segment_cameras(entry))

    for name, count in external_segments.items():
        routes[name]['storage'] = 'external' if count == routes[name]['segments'] else 'mixed'
    return sorted(routes.values(), key=lambda route: (route['timestamp'], route['baseName']), reverse=True)


def route_catalog(directory, offset):
    ordered = recording_index(directory)
    page = ordered[offset:offset + PAGE_SIZE]
    for route in page:
        route['cameras'] = sorted(route['cameras'])
    end = offset + len(page)
    return {'routes': page, 'nextOffset': end if end < len(ordered) else None}


def route_clips(directory, route, *, external=None):
    clips = {number: (Path(entry.path), _segment_cameras(entry))
             for (_, number), entry, _ in _recording_entries(directory, external, route)}
    return dict(sorted(clips.items()))


def _qlog(directory):
    return next((path for name in QLOG_NAMES if (path := directory / name).is_file() and not path.is_symlink()), None)


def full_log(directory):
    if not directory.is_symlink():
        for name in RLOG_NAMES:
            path = directory / name
            try:
                if not path.is_symlink() and path.is_file() and 0 < path.stat().st_size <= MAX_FULL_LOG_BYTES:
                    return path
            except OSError:
                continue
    return None


def _thumbnail_jpeg(jpeg):
    from PIL import Image

    if not 0 < len(jpeg) <= MAX_SOURCE_JPEG_BYTES:
        return None
    try:
        with Image.open(BytesIO(jpeg), formats=("JPEG",)) as image:
            if not 0 < image.width * image.height <= 1024 * 1024:
                return None
            image.thumbnail((144, 90))
            rgb = image.convert("RGB")
            for quality in (52, 36, 20):
                with BytesIO() as output:
                    rgb.save(output, "JPEG", quality=quality, optimize=True)
                    if output.tell() <= MAX_THUMBNAIL_BYTES:
                        return output.getvalue()
    except (OSError, ValueError, Image.DecompressionBombError):
        pass
    return None


# Thumbnail, timeline and telemetry requests arrive on different threads. Never expand
# two qlogs at once in the radio process, and release native arenas after a cache miss.
_LOG_LOCK = Lock()
_MAX_EXPANDED_QLOG = 16 * 1024 * 1024
_MAX_QLOG_EVENTS = 48000


@contextmanager
def _log_read():
    from bluepilot.system.bluetooth import heap

    with _LOG_LOCK:
        try:
            yield
        finally:
            heap.release()


def _log_messages(path):
    import bz2
    from capnp import KjException
    from zstandard import ZstdDecompressor
    from openpilot.cereal import log

    # A local, already resolved qlog needs no route discovery or remote log sources.
    with path.open("rb") as source:
        prefix = source.peek(4)[:4]
        if path.suffix == ".zst" or prefix == bytes.fromhex("28b52ffd"):
            with ZstdDecompressor().stream_reader(source) as reader:
                data = reader.read(_MAX_EXPANDED_QLOG + 1)
        elif path.suffix == ".bz2" or prefix.startswith(b"BZh"):
            with bz2.open(source, "rb") as reader:
                data = reader.read(_MAX_EXPANDED_QLOG + 1)
        else:
            data = source.read(_MAX_EXPANDED_QLOG + 1)
    if len(data) > _MAX_EXPANDED_QLOG:
        raise ValueError("Oversized recording timeline")
    # As with LogReader, a truncated last event leaves preceding complete messages usable.
    with suppress(KjException):
        for index, message in enumerate(log.Event.read_multiple_bytes(data)):
            if index >= _MAX_QLOG_EVENTS:
                raise ValueError("Too many recording events")
            yield message


@lru_cache(maxsize=96)
def _log_thumbnail(path, modification_ns, size):
    from capnp import KjException
    from zstandard import ZstdError

    try:
        with _log_read():
            for message in _log_messages(path):
                if message.which() != "thumbnail":
                    continue
                if preview := _thumbnail_jpeg(message.thumbnail.thumbnail):
                    return preview
    except (OSError, EOFError, KjException, ValueError, ZstdError):
        pass
    return None


def clip_thumbnail(directory):
    """Return the road thumbnail recorded in a single clip's qlog."""
    if (path := _qlog(directory)) is None:
        return None
    try:
        stat = path.stat()
    except OSError:
        return None
    if stat.st_size <= 4 * 1024 * 1024:
        return _log_thumbnail(path, stat.st_mtime_ns, stat.st_size)
    return None


def route_thumbnail(directory, route, *, external=None):
    """Return a small road-camera frame from a qlog or an existing road preview."""
    clips = route_clips(directory, route, external=external)
    numbers = list(clips)
    if not numbers:
        return None
    probe = dict.fromkeys([*numbers[:3], numbers[len(numbers) // 2], numbers[-1]])
    for number in probe:
        clip, _ = clips[number]
        if image := clip_thumbnail(clip):
            return image
    first = clips.get(0)
    if first and "front" in first[1]:
        cached = Path(THUMBNAIL_CACHE) / f"{route}.jpg"
        front = first[0] / CAMERA_FILES["front"]
        try:
            if not cached.is_symlink() and cached.is_file() and cached.stat().st_mtime_ns >= front.stat().st_mtime_ns:
                with cached.open("rb") as source:
                    return _thumbnail_jpeg(source.read(MAX_SOURCE_JPEG_BYTES + 1))
        except OSError:
            pass
    return None


def _cached_summary(path, newer_than):
    try:
        if not path.is_symlink() and path.stat().st_mtime_ns >= newer_than:
            with path.open("rb") as file:
                raw = file.read(128 * 1024 + 1)
            if len(raw) <= 128 * 1024 and isinstance(cached := json.loads(raw), dict):
                return cached
    except (OSError, ValueError):
        pass
    return {}


def cached_route_summary(route, clips, metric):
    # Place names come from route_places.py; drives measured by the retired portal keep their cached figures.
    try:
        newest_clip = max(clip.stat().st_mtime_ns for clip, _ in clips.values())
    except OSError:
        return {}
    filename = f'{route}.json'
    directory = Path(METRICS_CACHE)
    metrics = _cached_summary(directory / filename, newest_clip)

    details = {}
    for key in ('start_location', 'end_location'):
        if isinstance(value := metrics.get(key), str):
            details['startLocation' if key == 'start_location' else 'endLocation'] = value[:120]

    for key, source, scale, unit in (
        ('distance', 'total_distance_meters', 1 / (1000 if metric else 1609.344), 'km' if metric else 'mi'),
        ('avgSpeed', 'avg_speed_ms', 3.6 if metric else 2.23694, 'km/h' if metric else 'mph'),
        ('topSpeed', 'max_speed_ms', 3.6 if metric else 2.23694, 'km/h' if metric else 'mph'),
    ):
        if (value := metrics.get(source)) is not None and isinstance(value, (int, float)) and math.isfinite(value):
            details[key] = f'{value * scale:.1f} {unit}'

    stats = _cached_summary(directory.with_name("drive_stats_cache") / filename, newest_clip)
    details['driveStats'] = {
        key: value for key in ('opEngagedPercent', 'alertCount', 'disengagementCount', 'laneChanges')
        if isinstance(value := stats.get(key), (int, float)) and math.isfinite(value)
    }
    return details


COMMA_CONNECT = "https://connect.comma.ai"
DONGLE_ID = re.compile(r"[0-9a-f]{16}")
# The route names comma connect knows: the older date names and the counter names openpilot uses now.
CONNECT_ROUTE = re.compile(r"\d{4}-\d{2}-\d{2}--\d{2}-\d{2}-\d{2}|[0-9a-f]{8}--[0-9a-f]{10}")


def comma_connect_url(params, route):
  """The route's page on comma connect while this comma is paired to an account there, else None.

  The comma's UI writes PrimeType from comma's API: -1 unpaired, -2 not known yet, 0 and up paired. An unregistered
  comma has no dongle ID of its own (UnregisteredDevice), so it has no page either.
  """
  from openpilot.common.params import UnknownKeyName

  try:
    dongle = params.get("DongleId")
    prime = params.get("PrimeType")
  except (UnknownKeyName, TypeError, ValueError):
    return None
  if isinstance(dongle, bytes):
    dongle = dongle.decode(errors="replace")
  try:
    paired = prime is not None and int(prime) >= 0
  except (TypeError, ValueError):
    return None
  if not paired or not isinstance(dongle, str) or not DONGLE_ID.fullmatch(dongle) or not CONNECT_ROUTE.fullmatch(route):
    return None
  return f"{COMMA_CONNECT}/{dongle}/{route}"


def display_settings(params, writable, keys=DISPLAY_PREFERENCES):
    selected = {key: COMPANION_DISPLAY_PREFERENCES[key] for key in keys}
    return {
        'writable': writable,
        'values': {
            key: params.get_bool(param) != invert
            for key, (param, invert) in selected.items()
        },
    }


def set_display_setting(params, key, value):
    param, invert = COMPANION_DISPLAY_PREFERENCES[key]
    params.put_bool(param, value != invert, block=True)


@dataclass
class RecordedActivity:
    changes: list = field(default_factory=list)
    last: int | None = None

    def observe(self, time, state):
        if len(self.changes) >= MAX_ACTIVITY_CHANGES:
            return
        if self.last is not None and time - self.last > ACTIVITY_GAP_NS:
            self.changes.append((self.last + ACTIVITY_GAP_NS, None))
        if not self.changes or self.changes[-1][1] != state:
            self.changes.append((time, state))
        self.last = time

    def clip(self, start, end):
        if self.last is None:
            return []
        # The last known state expires when samples stop, including after the change limit.
        changes = [*self.changes, (self.last + ACTIVITY_GAP_NS, None)]
        current = None
        result = []
        for time, state in changes:
            if time <= start:
                current = state
            elif time < end:
                result.append([round((time - start) / NANOSECONDS, 3), state])
        if current is not None or result:
            result.insert(0, [0, current])
        return result


@dataclass
class RecordedClip:
    start: int
    end: int
    windows: dict
    points: list
    events: list
    frame_counts: dict
    activity: dict = field(default_factory=dict)
    metrics: dict = field(default_factory=dict)
    scene: list = field(default_factory=list)
    leads: list = field(default_factory=list)
    hud: list = field(default_factory=list)
    projection: list | None = None
    road_aspect: float | None = None

    def bounds(self, camera):
        return self.windows.get(camera, (self.start, self.end))


def _span(nanoseconds):
    seconds = round(nanoseconds / NANOSECONDS)
    return f"{seconds} s" if seconds < 60 else f"{seconds // 60} min {seconds % 60} s"


@dataclass
class LaneChanges:
    """Lane changes from the model's lane-change state: each one that starts, which way, and how it ended, and each
    wait for a change the blind spot blocked. A change already under way when the clip starts is the previous clip's."""
    events: list
    state: str | None = None
    direction: str = "none"
    current: dict | None = None
    blocked: bool = False

    def model(self, time, state, direction):
        if direction in ("left", "right"):
            self.direction = direction
        if state == "laneChangeStarting" and self.state == "preLaneChange" and self.current is None:
            self.current = {"time": time, "name": f"Lane change {self.direction}", "kind": "laneChange"}
            self.events.append(self.current)
        elif state == "laneChangeFinishing" and self.current is not None:
            self.current["detail"] = "Completed"
        elif state in ("off", "preLaneChange") and self.current is not None:
            self.current.setdefault("detail", "Canceled before reaching the lane")
            self.current = None
        if state != "preLaneChange":
            self.blocked = False
        self.state = state

    def blind_spot(self, time):
        if self.state == "preLaneChange" and not self.blocked:
            self.blocked = True
            self.events.append({"time": time, "name": f"Lane change {self.direction} blocked", "kind": "laneChange",
                                "detail": "Vehicle in the blind spot"})


@dataclass
class Stops:
    """Stops of at least MIN_STOP_NS after moving, at the time the car stopped, with how long it stayed stopped. A stop
    the clip starts in is the previous clip's."""
    events: list
    moving: bool = False
    since: int | None = None
    last: int | None = None

    def speed(self, time, mps):
        if mps >= MOVING_MPS:
            self._close(time, "for {}")
            self.moving = True
        elif mps <= STOPPED_MPS and self.moving and self.since is None:
            self.since = time
        self.last = time

    def finish(self):
        if self.last is not None:
            self._close(self.last, "{}, still stopped when the clip ends")

    def _close(self, time, detail):
        if self.since is not None and time - self.since >= MIN_STOP_NS:
            self.events.append({"time": self.since, "name": "Stopped", "kind": "stop", "detail": detail.format(_span(time - self.since))})
        self.since = None


def _observed_pairs(samples, start, end, gap=ACTIVITY_GAP_NS):
    for (left, before), (right, after) in pairwise(samples):
        if start <= left < right <= end and right - left <= gap and before is not None and after is not None:
            yield (right - left) / NANOSECONDS, before, after


def _clip_metrics(speed, assist, lane, alerts_seen, events, start, end):
    result = {}
    speeds = [value for stamp, value in speed if start <= stamp <= end and value is not None]
    if speeds:
        seconds = meters = 0.0
        for duration, before, after in _observed_pairs(speed, start, end):
            seconds += duration
            meters += (before + after) / 2 * duration
        result["speed"] = {"seconds": round(seconds, 3), "meters": round(meters, 2), "topMps": round(max(speeds), 3)}

    seconds = engaged = 0.0
    disengagements = 0
    for duration, before, after in _observed_pairs(assist, start, end):
        seconds += duration
        engaged += duration if before else 0.0
        disengagements += int(before and not after)
    if seconds:
        result["assist"] = {"seconds": round(seconds, 3), "engaged": round(engaged, 3), "disengagements": disengagements}

    if any(start <= stamp <= end for stamp in alerts_seen):
        result["alerts"] = sum(event["kind"] == "alert" and start <= event["time"] <= end for event in events)
    if any(start <= stamp <= end and value is not None for stamp, value in speed):
        result["stops"] = sum(event["kind"] == "stop" and start <= event["time"] <= end for event in events)
    if any(start <= stamp <= end and value is not None for stamp, value in lane):
        result["laneChanges"] = sum(before == "laneChangeStarting" and after == "laneChangeFinishing"
                                    for _, before, after in _observed_pairs(lane, start, end, MAX_LANE_SAMPLE_GAP_NS))
    return result


# The road the phone draws during log playback, on the Live view's forward grid (bluetooth/live.py DISTANCES).
SCENE_DISTANCES = (5, 10, 15, 20, 30, 45, 60, 80)
SCENE_TIMES = [index / 8 for index in range(81)]  # 0 to 10 s, the span drivingModelData's path polynomials cover
LANE_PROB = .35


def _poly(coefficients, t):
    return sum(c * t ** power for power, c in enumerate(coefficients))


def _along(track, distance, axis):
    """The track's value on `axis` where it reaches `distance` ahead, linearly between samples; None past its end."""
    for (x0, *a), (x1, *b) in pairwise(track):
        if x0 <= distance <= x1 and x1 > x0:
            return a[axis] + (b[axis] - a[axis]) * (distance - x0) / (x1 - x0)
    return None


def _scene_sample(model):
    """[path, left, right, heights]: lateral offsets in cm (right positive, as the model frame) at SCENE_DISTANCES,
    and the path's height in cm (down positive, as the calibrated frame), or None.

    drivingModelData carries the path as polynomials over time and each lane line's offset at the car only, so a
    lane line is drawn as its offset at the car carried along the path's curve. The heights let the phone lay the
    road on the camera video over a hill or a dip; heights is null when the model gave none."""
    xs, ys, zs = list(model.path.xCoefficients), list(model.path.yCoefficients), list(model.path.zCoefficients)
    if not xs or not ys:
        return None
    track = [(_poly(xs, t), _poly(ys, t), _poly(zs, t) if zs else 0.0) for t in SCENE_TIMES]
    if not all(math.isfinite(value) for point in track for value in point):
        return None
    path = [_along(track, distance, 0) for distance in SCENE_DISTANCES]
    if path[0] is None:
        return None
    heights = [_along(track, distance, 1) for distance in SCENE_DISTANCES] if zs else None
    origin = track[0][1]
    meta = model.laneLineMeta

    def lane(offset, probability):
        if not (math.isfinite(offset) and math.isfinite(probability)) or probability < LANE_PROB or abs(offset) > 10:
            return None
        return [None if value is None else round((offset + value - origin) * 100) for value in path]

    return [[None if value is None or abs(value) > 100 else round(value * 100) for value in path],
            lane(meta.leftY, meta.leftProb), lane(meta.rightY, meta.rightProb),
            heights and [None if value is None or abs(value) > 50 else round(value * 100) for value in heights]]


def _road_camera(device, sensor):
    from openpilot.common.transformations.camera import DEVICE_CAMERAS
    camera = DEVICE_CAMERAS.get((device, sensor))
    if camera is None and sensor in (None, "unknown") and device in ("tici", "tizi"):
        camera = DEVICE_CAMERAS[("tici", "unknown")]
    return camera


def _road_aspect(device, sensor):
    """The road camera's frame, width over height: the low-res video squeezes it to 526 x 330 on every comma, so the
    phone draws that video at this shape (1.77 on the comma four's OS04C10, 1.60 on the 3X's OX03C10). None when the
    camera isn't known."""
    camera = _road_camera(device, sensor)
    return None if camera is None else round(camera.narrow_road.width / camera.narrow_road.height, 4)


def display_aspect(aspect):
    """ffmpeg's -aspect for a 526 x 330 low-res clip of a road camera whose frame is `aspect` wide over high, or
    nothing where the clip is already within 1 % of it (every comma 3X). The low-res video squeezes a comma four's
    1.77:1 frame; the tag has players draw it at its own shape, as the phone's drive player does."""
    if aspect is None or not 1 < aspect < 3 or abs(526 / 330 / aspect - 1) < .01:
        return []
    return ["-aspect", f"{aspect:.4f}"]


def _road_projection(device, sensor, calibration):
    """The road camera's projection for the phone's video overlay: a 3x4 matrix from the calibrated frame (x ahead,
    y right, z down, origin on the road under the camera) to image coordinates as fractions of the frame's width and
    height, so it fits the full-size and the low-res road video alike. None until the comma is calibrated."""
    from openpilot.common.transformations.camera import get_view_frame_from_calib_frame
    camera = _road_camera(device, sensor)
    if camera is None or calibration is None:
        return None
    rpy, height = calibration
    road = camera.narrow_road
    intrinsics = [[road.focal_length / road.width, 0, .5], [0, road.focal_length / road.height, .5], [0, 0, 1]]
    view = get_view_frame_from_calib_frame(*rpy, height)
    return [[round(sum(intrinsics[row][k] * view[k][column] for k in range(3)), 6) for column in range(4)] for row in range(3)]


HUD_PERIOD_NS = 250_000_000  # the onroad readouts at 4 Hz: wheel angle, set speed, speed limit, driver monitoring


def _speed_limit(plan):
    resolver = plan.speedLimit.resolver
    for value, valid in ((resolver.speedLimit, resolver.speedLimitValid), (resolver.speedLimitLast, resolver.speedLimitLastValid)):
        if valid and math.isfinite(value) and 0 < value < 70:
            return round(value, 2)
    return None


def _driver_monitoring(state):
    """[watching, face, distracted, awareness %, yaw deg, pitch deg]: watching is the camera policy (else wheel touch);
    yaw is positive to the driver's left and pitch includes the onroad view's 6 degree upward bias."""
    vision = state.visionPolicyState
    pose = vision.pose
    yaw = math.degrees(pose.yaw) * (1 if state.isRHD else -1)
    pitch = math.degrees(pose.pitch) + 6
    return [int(str(state.activePolicy) == "vision"), int(vision.faceDetected), int(vision.isDistracted),
            min(max(int(vision.awarenessPercent), 0), 100),
            round(yaw) if math.isfinite(yaw) else 0, round(pitch) if math.isfinite(pitch) else 0]


@lru_cache(maxsize=8)
def _read_clip(path, modification_ns, size):
    with _log_read():
        return _parse_clip(path)


def _parse_clip(path):
    points = {}
    events = []
    previous = set()
    lane_changes, stops = LaneChanges(events), Stops(events)
    camera_kinds = {kind: camera for camera, kind in CAMERA_INDEX.items()}
    windows = {}
    first = last = start = end = None
    frame_counts = {}
    activity = {key: RecordedActivity() for key in ("driver", "assist")}
    speed, assist, lane, alerts_seen = [], [], [], []
    scene, leads = [], []
    # Latest wheel angle, set speed (km/h), speed limit (m/s) and driver monitoring (_driver_monitoring)
    hud, readout, next_hud = [], {"steer": None, "cruise": None, "limit": None, "dm": None}, 0
    device = sensor = calibration = None
    for msg in sorted(_log_messages(path), key=lambda event: event.logMonoTime):
        kind = msg.which()
        if kind == "initData":
            device = str(msg.initData.deviceType)
            continue
        if kind == "narrowRoadCameraState":
            sensor = str(msg.narrowRoadCameraState.sensor)
        elif kind == "extrinsicsCalibration" and msg.valid:
            # The clip's last calibrated value: the comma refines it slowly, so one per clip is close enough.
            value = msg.extrinsicsCalibration
            height = value.height[0] if len(value.height) else 1.22
            if str(value.calStatus) == "calibrated" and len(value.rpyCalib) == 3 and all(map(math.isfinite, [*value.rpyCalib, height])):
                calibration = (tuple(value.rpyCalib), height)
        time = msg.logMonoTime
        if first is None:
            first = time
        last = time
        if kind == "sentinel":
            marker = str(msg.sentinel.type)
            if marker in ("startOfRoute", "startOfSegment"):
                start = time
            elif marker in ("endOfRoute", "endOfSegment"):
                end = time
        elif kind in camera_kinds:
            index = getattr(msg, kind)
            timestamp = index.timestampSof
            if timestamp:
                camera = camera_kinds[kind]
                left, right = windows.get(camera, (timestamp, timestamp))
                windows[camera] = min(left, timestamp), max(right, timestamp)
                frame_counts[camera] = max(frame_counts.get(camera, 0), index.segmentId + 1)
        elif kind == "carState":
            car = msg.carState
            point = points.setdefault(time // NANOSECONDS, {"time": time})
            if math.isfinite(car.vEgo):
                point["speedMps"] = round(car.vEgo, 1)
            speed.append((time, car.vEgo if msg.valid and 0 <= car.vEgo <= 200 else None))
            if msg.valid and 0 <= car.vEgo <= 200:
                stops.speed(time, car.vEgo)
            if math.isfinite(car.steeringAngleDeg):
                point["steeringDeg"] = round(car.steeringAngleDeg, 1)
            point["brakePressed"] = car.brakePressed
            point["gasPressed"] = car.gasPressed
            # The driver's torque on the wheel, in the car's own units (newton-metres on a Ford).
            if msg.valid and math.isfinite(car.steeringTorque):
                point["torque"] = round(car.steeringTorque, 2)
            if math.isfinite(car.steeringAngleDeg):
                readout["steer"] = round(car.steeringAngleDeg, 1)
            readout["cruise"] = round(car.vCruiseCluster) if math.isfinite(car.vCruiseCluster) and 0 < car.vCruiseCluster < 255 else None
            if time >= next_hud and readout["steer"] is not None:
                hud.append((time, json.dumps([readout["steer"], readout["cruise"], readout["limit"], readout["dm"]], separators=(",", ":"))))
                next_hud = time + HUD_PERIOD_NS
            if msg.valid:
                # BLE driver mask bit order: brake, accelerator, steering override, left and right signals.
                inputs = (car.brakePressed, car.gasPressed, car.steeringPressed, car.leftBlinker, car.rightBlinker)
                activity["driver"].observe(time, sum(int(active) << bit for bit, active in enumerate(inputs)))
        elif kind == "controlsState" and msg.valid:
            # The path's curvature from the vehicle model and the one the lateral controller asked for (1/m); the
            # phone draws them as lateral acceleration against speed. Past 1/m is not a road.
            controls = msg.controlsState
            point = points.setdefault(time // NANOSECONDS, {"time": time})
            for field, value in (("curvature", controls.curvature), ("desiredCurvature", controls.desiredCurvature)):
                if math.isfinite(value) and abs(value) < 1:
                    point[field] = round(value, 5)
        elif kind in ("gpsLocation", "gpsLocationExternal"):
            gps = getattr(msg, kind)
            if gps.hasFix and abs(gps.latitude) <= 90 and abs(gps.longitude) <= 180:
                points.setdefault(time // NANOSECONDS, {"time": time})["position"] = [round(gps.latitude, 6), round(gps.longitude, 6)]
        elif kind == "selfdriveState":
            active = msg.selfdriveState.active
            points.setdefault(time // NANOSECONDS, {"time": time})["engaged"] = active
            assist.append((time, active if msg.valid else None))
            if msg.valid:
                activity["assist"].observe(time, int(active))
        elif kind == "drivingModelData":
            meta = msg.drivingModelData.meta
            lane.append((time, str(meta.laneChangeState) if msg.valid else None))
            if msg.valid:
                lane_changes.model(time, str(meta.laneChangeState), str(meta.laneChangeDirection))
            if msg.valid and (sample := _scene_sample(msg.drivingModelData)) is not None:
                # Keep the small playback window encoded instead of caching nested lists of ints.
                scene.append((time, json.dumps(sample, separators=(",", ":"))))
        elif kind == "longitudinalPlanSP":
            readout["limit"] = _speed_limit(msg.longitudinalPlanSP) if msg.valid else None
        elif kind == "driverMonitoringState":
            readout["dm"] = _driver_monitoring(msg.driverMonitoringState) if msg.valid else None
        elif kind == "radarState":
            # Radar lateral position is positive to the left, the model frame's to the right.
            lead = msg.radarState.leadOne
            present = msg.valid and lead.present and math.isfinite(lead.dRel) and 0 <= lead.dRel <= 250 and math.isfinite(lead.yRel)
            leads.append((time, (round(lead.dRel, 1), round(-lead.yRel, 2)) if present else None))
        elif kind == "userBookmark":
            events.append({"time": time, "name": "Driver bookmark", "kind": "tag"})
        elif kind == "onroadEvents" and msg.valid:
            active = {
                (str(event.name), "disengagement" if event.userDisable or event.immediateDisable or event.softDisable else "alert")
                for event in msg.onroadEvents
                if event.userDisable or event.immediateDisable or event.softDisable or event.warning
            }
            for name, event_kind in sorted(active - previous):
                if name == "laneChangeBlocked":
                    lane_changes.blind_spot(time)
                elif name not in LANE_CHANGE_WARNINGS:
                    events.append({"time": time, "name": name, "kind": event_kind})
            previous = active
            alerts_seen.append(time)

    if first is None:
        return None
    stops.finish()
    events.sort(key=lambda event: event["time"])
    start = first if start is None else start
    end = max(start, last if end is None else end)
    # Older recordings may contain only sparse camera indexes. In that case
    # use the log end instead of treating the final sampled frame as EOF.
    frame_counts = {camera: frames for camera, frames in frame_counts.items()
                    if end - windows[camera][1] <= NANOSECONDS and
                    abs(windows[camera][1] - windows[camera][0] + FRAME_PERIOD_NS - frames * FRAME_PERIOD_NS) <= 200_000_000}
    windows = {camera: (left, right + FRAME_PERIOD_NS if end - right <= 1_000_000_000 else end)
               for camera, (left, right) in windows.items()}
    metrics = _clip_metrics(speed, assist, lane, alerts_seen, events, start, end)
    return RecordedClip(start, end, windows, list(points.values()), events, frame_counts, activity, metrics, scene, leads, hud,
                        _road_projection(device, sensor, calibration), _road_aspect(device, sensor))


def recorded_clip(directory):
    from capnp import KjException
    from zstandard import ZstdError

    try:
        if (log := _qlog(Path(directory))) is not None:
            stat = log.stat()
            if 0 < stat.st_size <= MAX_TIMELINE_LOG_BYTES:
                return _read_clip(log, stat.st_mtime_ns, stat.st_size)
    except (OSError, EOFError, KjException, ValueError, ZstdError):
        pass
    return None


def _relative(samples, start, end):
    return [{**sample, "time": round((sample["time"] - start) / NANOSECONDS, 3)}
            for sample in samples if start <= sample["time"] <= end]


def _lead_changes(leads, start, end):
    """Lead samples in the clip, dropping repeats of "no lead" so an empty road costs one entry."""
    rows, previous = [], False
    for time, lead in leads:
        if start <= time <= end and (lead is not None or previous is not None):
            rows.append([round((time - start) / NANOSECONDS, 2), list(lead) if lead is not None else None])
        if start <= time <= end:
            previous = lead
    return rows


def clip_telemetry(directory, camera):
    """Read one clip using the selected camera clock where it was recorded."""
    data = recorded_clip(directory)
    if data is None:
        return {"points": [], "events": [], "duration": 0, "activity": {}}
    start, end = data.bounds(camera)
    activity = {key: changes for key, track in data.activity.items() if (changes := track.clip(start, end))}
    return {
        "points": _relative(data.points, start, end),
        "events": _relative(data.events, start, end),
        "duration": round((end - start) / NANOSECONDS, 3),
        "startMs": start // 1_000_000,
        "activity": activity,
        # [seconds, path, left, right, heights] and [seconds, [distance m, lateral m] or None], for the playback road render
        "scene": [[round((time - start) / NANOSECONDS, 2), *json.loads(sample)] for time, sample in data.scene if start <= time <= end],
        "leads": _lead_changes(data.leads, start, end),
        # [seconds, wheel angle deg, set speed km/h, speed limit m/s, driver monitoring], nulls when unknown
        "hud": [[round((time - start) / NANOSECONDS, 2), *json.loads(row)] for time, row in data.hud if start <= time <= end],
        # Lays the scene on the road camera's video (_road_projection); null before calibration
        "roadProjection": data.projection,
        # The road camera's shape, width over height, for drawing its low-res video (_road_aspect); null when unknown
        "roadAspect": data.road_aspect,
    }


def clip_timing(directory, cameras):
    data = recorded_clip(directory)
    if data is None:
        return {}
    camera = next((camera for camera in CAMERA_INDEX if camera in cameras and camera in data.windows), None)
    if camera is None:
        camera = "lq" if "lq" in data.windows else None
    start, end = data.bounds(camera)
    events = {}
    for event in _relative(data.events, start, end):
        kind = event["kind"]
        # Keep bookmarks, lane changes and stops exact, and at most one alert of each kind per five seconds.
        exact = kind in ("tag", "laneChange", "stop")
        events.setdefault((kind, event["time"] if exact else int(event["time"] / 5), event["name"] if exact else ""), event)
    tags = [event for event in events.values() if event["kind"] == "tag"]
    alerts = [event for event in events.values() if event["kind"] != "tag"]
    return {
        "startMs": start // 1_000_000,
        "endMs": end // 1_000_000,
        "roadFrames": data.frame_counts.get("lq", 0) if "lq" in cameras else 0,
        "cameraFrames": {camera: frames for camera, frames in data.frame_counts.items() if camera in cameras},
        "cameras": {camera: [left // 1_000_000, right // 1_000_000] for camera, (left, right) in data.windows.items()},
        "events": sorted((tags + alerts)[:40], key=lambda event: event["time"]),
        **({"metrics": data.metrics} if data.metrics else {}),
    }
