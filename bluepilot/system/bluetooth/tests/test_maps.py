import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth import maps


class FakeParams:
  def __init__(self, values=None):
    self.values = dict(values or {})

  def get(self, key):
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.values.get(key))

  def put(self, key, value):
    self.values[key] = value

  def put_bool(self, key, value):
    self.values[key] = bool(value)

  def remove(self, key):
    self.values.pop(key, None)


def region(**fields):
  return json.dumps(fields).encode()


class TestCompanionMaps(unittest.TestCase):
  def setUp(self):
    self.params = FakeParams({"OsmStateName": "All"})
    self.memory = FakeParams()
    self.parked = self.enterContext(patch.object(maps.pairing, "parked", return_value=True))
    self.root = Path(self.enterContext(TemporaryDirectory()))
    self.enterContext(patch.object(maps.Paths, "mapd_root", return_value=str(self.root)))
    maps._forget_size()

  def test_a_country_is_saved_and_downloaded_like_the_comma_panel(self):
    self.params.values.update({"OsmStateName": "OH", "OsmStateTitle": "Ohio"})
    self.assertEqual(maps.select(self.params, region(country="DE", countryTitle="Germany"), self.memory), maps.ACCEPTED)
    self.assertEqual({key: self.params.values.get(key) for key in ("OsmLocal", "OsmLocationName", "OsmLocationTitle",
                                                                    "OsmStateName", "OsmStateTitle", "OsmDbUpdatesCheck")},
                     {"OsmLocal": True, "OsmLocationName": "DE", "OsmLocationTitle": "Germany",
                      "OsmStateName": None, "OsmStateTitle": None, "OsmDbUpdatesCheck": True})
    status = maps.snapshot(self.params, self.memory)
    self.assertEqual(status["country"], {"code": "DE", "title": "Germany"})
    self.assertIsNone(status["state"])
    self.assertTrue(status["pending"])

  def test_the_united_states_needs_a_state_or_all(self):
    with self.assertRaises(ValueError):
      maps.select(self.params, region(country="US", countryTitle="United States"), self.memory)
    maps.select(self.params, region(country="US", countryTitle="United States", state="OH", stateTitle="Ohio"), self.memory)
    self.assertEqual(maps.snapshot(self.params, self.memory)["state"], {"code": "OH", "title": "Ohio"})
    maps.select(self.params, region(country="US", countryTitle="United States", state="All", stateTitle="All states"), self.memory)
    self.assertEqual(maps.snapshot(self.params, self.memory)["state"], {"code": "All", "title": "All states"})

  def test_malformed_regions_change_nothing(self):
    for value in (b"not json", b"[]", region(country="de", countryTitle="Germany"), region(country="DEU", countryTitle="Germany"),
                  region(country="DE"), region(country="DE", countryTitle="x" * 65), region(country="DE", countryTitle="Bad\nname"),
                  region(country="DE", countryTitle="Germany", state="BY", stateTitle="Bavaria"),
                  region(country="DE", countryTitle="Germany", extra=1),
                  region(country="US", countryTitle="United States", state="Ohio", stateTitle="Ohio"),
                  b"{" + b" " * maps.MAX_REQUEST + b"}"):
      with self.subTest(value=value[:40]), self.assertRaises(ValueError):
        maps.select(self.params, value, self.memory)
    self.assertEqual(self.params.values, {"OsmStateName": "All"})

  def test_a_busy_or_driving_comma_answers_why_and_changes_nothing(self):
    france = region(country="FR", countryTitle="France")
    self.parked.return_value = False
    self.assertEqual(maps.select(self.params, france, self.memory), maps.DRIVING)
    self.parked.return_value = True
    self.memory.values["OSMDownloadLocations"] = {"nations": ["DE"], "states": []}
    self.assertEqual(maps.select(self.params, france, self.memory), maps.DOWNLOADING)
    self.assertEqual(maps.request(self.params, maps.DELETE, self.memory), maps.DOWNLOADING)
    self.assertNotIn("OsmLocationName", self.params.values)
    self.assertNotIn("Mapd_ClearCache", self.params.values)
    self.memory.values.clear()
    self.params.values["Mapd_ClearCache"] = True
    self.assertEqual(maps.select(self.params, france, self.memory), maps.DELETING)
    self.assertNotIn("OsmLocationName", self.params.values)

  def test_update_needs_a_saved_region_and_delete_asks_mapd_manager(self):
    self.assertEqual(maps.request(self.params, maps.UPDATE, self.memory), maps.NO_REGION)
    self.assertNotIn("OsmDbUpdatesCheck", self.params.values)
    self.params.values.update({"OsmLocationName": "DE", "OsmLocationTitle": "Germany"})
    self.assertEqual(maps.request(self.params, maps.UPDATE, self.memory), maps.ACCEPTED)
    self.assertTrue(self.params.values["OsmDbUpdatesCheck"])
    self.assertEqual(maps.request(self.params, maps.DELETE, self.memory), maps.ACCEPTED)
    self.assertTrue(self.params.values["Mapd_ClearCache"])
    status = maps.snapshot(self.params, self.memory)
    self.assertTrue(status["deleting"])
    self.assertIsNone(status["size"])
    with self.assertRaises(ValueError):
      maps.request(self.params, 2, self.memory)

  def test_status_reports_progress_size_and_dates_it_can_trust(self):
    offline = self.root / "offline" / "tiles"
    offline.mkdir(parents=True)
    (offline / "a").write_bytes(b"x" * 1000)
    (offline / "b").write_bytes(b"x" * 24)
    self.params.values.update({"MapdVersion": "v1.12.0", "OsmDownloadedDate": "1770000000.5",
                               "OSMDownloadProgress": {"downloaded_files": 3, "total_files": 12},
                               "Offroad_OSMUpdateRequired": {"text": "update"}})
    self.memory.values["OSMDownloadLocations"] = {"nations": ["DE"], "states": []}
    status = maps.snapshot(self.params, self.memory)
    self.assertEqual((status["version"], status["downloadedAt"], status["size"], status["progress"], status["outdated"]),
                     ("v1.12.0", 1770000000.5, 1024, {"done": 3, "total": 12}, True))
    self.assertTrue(status["downloading"])
    self.params.values.update({"OsmDownloadedDate": "nan", "OSMDownloadProgress": {"downloaded_files": 13, "total_files": 12}})
    status = maps.snapshot(self.params, self.memory)
    self.assertIsNone(status["downloadedAt"])
    self.assertIsNone(status["progress"])
    self.assertFalse(status["failed"])

  def test_a_download_that_stopped_short_is_reported_as_failed(self):
    self.params.values.update({"OsmDbUpdatesCheck": True, "OSMDownloadProgress": {"downloaded_files": 4, "total_files": 12}})
    self.assertTrue(maps.snapshot(self.params, self.memory)["failed"])
    self.memory.values["OSMDownloadLocations"] = {"nations": ["DE"], "states": []}
    self.assertFalse(maps.snapshot(self.params, self.memory)["failed"])


if __name__ == "__main__":
  unittest.main()
