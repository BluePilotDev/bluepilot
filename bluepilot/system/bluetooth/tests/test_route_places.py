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


class Response(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False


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
        return Response(json.dumps({"address": {"town": "Exampleton", "state": "Example State"}}).encode())

    def geocoder(self, opener=None):
        return route_places.Geocoder(self.root / "cache/geocoding_cache.json", opener or self.opener, sleep=lambda _: None)

    def route(self):
        for number, fixes in ((0, []), (1, [(12.3456, -45.6789), (12.4, -45.7)]), (2, [(12.5, -45.8), (12.51111, -45.79999)])):
            qlog(self.root / f"route--{number}", fixes)
        old = time.time() - 600  # noqa: TID251  # file mtimes are wall time
        for number in range(3):
            os.utime(self.root / f"route--{number}", (old, old))
        return {number: (self.root / f"route--{number}", []) for number in range(3)}

    def test_names_the_first_and_last_fix_and_sends_only_rounded_coordinates(self):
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
        clips = self.route()
        (self.root / "cache").mkdir()
        (self.root / "cache/route.json").write_text(json.dumps({"total_distance_meters": 1200}))
        os.utime(self.root / "cache/route.json", (time.time() - 3600,) * 2)  # noqa: TID251  # file mtimes are wall time

        def offline(request, timeout):
            raise OSError("no network")
        self.assertEqual(route_places.name_route("route", clips, self.geocoder(offline)), "failed")
        self.assertEqual(json.loads((self.root / "cache/route.json").read_text()), {"total_distance_meters": 1200})
        self.assertEqual(route_places.name_route("route", clips, self.geocoder()), "named")
        written = json.loads((self.root / "cache/route.json").read_text())
        self.assertEqual(written["total_distance_meters"], 1200)
        self.assertEqual(written["start_location"], "Exampleton, Example State")

    def test_a_route_still_being_written_waits(self):
        clips = self.route()
        os.utime(self.root / "route--2")
        self.assertEqual(route_places.name_route("route", clips, self.geocoder()), "waiting")
        self.assertEqual(self.requests, [])


if __name__ == "__main__":
    unittest.main()
