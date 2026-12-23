import io
import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

from zstandard import ZstdCompressor

from bluepilot.backend import route_places
from bluepilot.system.bluetooth import bond, pairing, setup
from openpilot.cereal import log


def qlog(clip, fixes):
    events = []
    for offset, (lat, lon) in enumerate(fixes):
        event = log.Event.new_message(logMonoTime=(offset + 1) * 1_000_000_000, valid=True)
        gps = event.init("gpsLocationExternal")
        gps.hasFix, gps.latitude, gps.longitude = True, lat, lon
        events.append(event)
    clip.mkdir()
    (clip / "qlog.zst").write_bytes(ZstdCompressor().compress(b"".join(event.to_bytes() for event in events)))


class TestRoutePlaces(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.root = Path(self.folder.name)
        self.requests = []
        patcher = patch.object(route_places, "METRICS_CACHE", str(self.root / "cache"))
        patcher.start()
        self.addCleanup(patcher.stop)
        self.addCleanup(self.folder.cleanup)

    def opener(self, request, timeout):
        self.requests.append(request.full_url)
        return io.BytesIO(json.dumps({"address": {"town": "Exampleton", "state": "Example State"}}).encode())

    def geocoder(self, opener=None):
        return route_places.Geocoder(self.root / "cache/geocoding_cache.json", opener or self.opener, sleep=lambda _: None)

    def route(self):
        for number, fixes in ((0, []), (1, [(12.3456, -45.6789), (12.4, -45.7)]), (2, [(12.5, -45.8), (12.51111, -45.79999)])):
            qlog(self.root / f"route--{number}", fixes)
        old = time.time() - 600  # noqa: TID251  # file mtimes are wall time
        for number in range(3):
            os.utime(self.root / f"route--{number}", (old, old))
        return {number: (self.root / f"route--{number}", []) for number in range(3)}

    def test_lookups_require_explicit_parked_consent_and_a_paired_phone(self):
        with (patch.multiple(setup, STATE=self.root, DRIVE_PLACES=self.root / "drive-places"),
              patch.object(pairing, "parked", return_value=True) as parked,
              patch.object(bond, "paired", return_value=True) as paired):
            geocoder = self.geocoder()
            for contents in (None, b"0", b"bad", b"\xff"):
                if contents is not None:
                    setup.DRIVE_PLACES.write_bytes(contents)
                self.assertFalse(setup.can_name_drives())
                with self.assertRaises(PermissionError):
                    geocoder.name(12.34, 45.67)
            setup.set_drive_places(True, parked=False)
            self.assertFalse(setup.drive_places_enabled())
            setup.set_drive_places(True, parked=True)
            self.assertTrue(setup.can_name_drives())
            paired.return_value = False
            with self.assertRaises(PermissionError):
                geocoder.name(12.34, 45.67)
            paired.return_value = True
            parked.return_value = False
            with self.assertRaises(PermissionError):
                geocoder.name(12.34, 45.67)
            self.assertEqual(self.requests, [])

    def test_opt_out_during_rate_limit_stops_the_next_request_and_preserves_cached_names(self):
        with (patch.multiple(setup, STATE=self.root, DRIVE_PLACES=self.root / "drive-places"),
              patch.object(pairing, "parked", return_value=True), patch.object(bond, "paired", return_value=True)):
            setup.set_drive_places(True, parked=True)
            geocoder = route_places.Geocoder(self.root / "names.json", self.opener, clock=lambda: 1.,
                                             sleep=lambda _: setup.set_drive_places(False, parked=True))
            first = geocoder.name(12.34, 45.67)
            with self.assertRaises(PermissionError):
                geocoder.name(12.55, 45.88)
            self.assertEqual(geocoder.name(12.34, 45.67), first)
            self.assertEqual(len(self.requests), 1)

    def test_names_the_first_and_last_fix_and_sends_only_rounded_coordinates(self):
        self.enterContext(patch.object(setup, "can_name_drives", return_value=True))
        clips = self.route()
        self.assertEqual(route_places.name_route("route", clips, self.geocoder()), "named")
        written = json.loads((self.root / "cache/route.json").read_text())
        self.assertEqual(written, {"start_location": "Exampleton, Example State", "end_location": "Exampleton, Example State"})
        self.assertEqual(len(self.requests), 2)
        self.assertIn("lat=12.35&lon=-45.68", self.requests[0])
        self.assertIn("lat=12.51&lon=-45.80", self.requests[1])
        # Named once: the next pass reads the cache.
        self.assertEqual(route_places.name_route("route", clips, self.geocoder()), "cached")
        self.assertEqual(len(self.requests), 2)

    def test_an_offline_lookup_writes_nothing_and_keeps_older_cache_fields(self):
        self.enterContext(patch.object(setup, "can_name_drives", return_value=True))
        clips = self.route()
        (self.root / "cache").mkdir()
        (self.root / "cache/route.json").write_text(json.dumps({"total_distance_meters": 1200}))
        old = time.time() - 3600  # noqa: TID251  # file mtimes are wall time
        os.utime(self.root / "cache/route.json", (old, old))

        def offline(request, timeout):
            raise OSError("no network")
        self.assertEqual(route_places.name_route("route", clips, self.geocoder(offline)), "failed")
        self.assertEqual(json.loads((self.root / "cache/route.json").read_text()), {"total_distance_meters": 1200})
        self.assertEqual(route_places.name_route("route", clips, self.geocoder()), "named")
        written = json.loads((self.root / "cache/route.json").read_text())
        self.assertEqual(written["total_distance_meters"], 1200)
        self.assertEqual(written["start_location"], "Exampleton, Example State")

    def test_clear_preserves_statistics_freshness_and_recordings(self):
        self.enterContext(patch.object(setup, "drive_places_enabled", return_value=False))
        root = self.root / "cache"
        root.mkdir()
        route = root / "route.json"
        route.write_text(json.dumps({"start_location": "A", "end_location": "B", "total_distance_meters": 23}))
        route.chmod(0o640)
        stamp = route.stat().st_mtime_ns
        (root / "geocoding_cache.json").write_text('{"x":"A"}')
        recording = self.root / "recording"
        recording.write_bytes(b"original")
        (root / "external.json").symlink_to(recording)
        with route_places._exclusive_cache(), self.assertRaises(BlockingIOError):
            route_places.clear_labels()
        self.assertEqual(route_places.clear_labels(), 1)
        self.assertEqual(route.stat().st_mtime_ns, stamp)
        self.assertEqual(route.stat().st_mode & 0o777, 0o640)
        self.assertEqual(json.loads(route.read_text()), {"total_distance_meters": 23})
        self.assertFalse((root / "geocoding_cache.json").exists())
        self.assertEqual(recording.read_bytes(), b"original")
        self.assertEqual(route_places.clear_labels(), 0)

    def test_unreadable_cache_is_preserved_and_reported_after_other_routes_are_cleared(self):
        self.enterContext(patch.object(setup, "drive_places_enabled", return_value=False))
        root = self.root / "cache"
        root.mkdir()
        (root / "broken.json").write_text("{")
        (root / "good.json").write_text('{"end_location":"B","distance":5}')
        with self.assertRaisesRegex(ValueError, "route caches"):
            route_places.clear_labels()
        self.assertEqual((root / "broken.json").read_text(), "{")
        self.assertEqual(json.loads((root / "good.json").read_text()), {"distance": 5})

    def test_a_route_still_being_written_waits(self):
        clips = self.route()
        os.utime(self.root / "route--2")
        self.assertEqual(route_places.name_route("route", clips, self.geocoder()), "waiting")
        self.assertEqual(self.requests, [])


if __name__ == "__main__":
    unittest.main()
