"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import os
import unittest
from pathlib import Path

from opendbc.bluepilot_lateral.params.manifest import SETTINGS, STARTUP, STARTUP_KEYS, TUNING_KEYS
from openpilot.common.basedir import BASEDIR

SETTINGS_UI = Path(__file__).resolve().parents[1] / "settings_ui.json"
OFFROAD_ONLY = ("FordPrefLateralControl", "FordPrefSteerAngleCurvature")
NOT_IN_BP_SUNNYPILOT = ("disable_BP_lat_UI", "FordPrefFirmwareLateral")
FULL_BLUEPILOT = os.path.isfile(os.path.join(BASEDIR, "BPVERSION"))  # the tree decides, as in process_replay/bp_refs.py
# who steers: read once, at car start (the panda is told then), and never grayed out
CHOOSERS = ("disable_BP_lat_UI", "FordPrefFirmwareLateral")
# the lateral tuning is grayed out while firmware control steers the car (_macros.yaml bp_lateral_tuning)
GRAYED_WITH_FIRMWARE = {"type": "any", "conditions": [{"type": "param", "key": "FordPrefFirmwareLateral", "equals": False},
                                                     {"type": "param", "key": "FordLateralFirmwareActive", "equals": False}]}


class TestFordSettingsMatchManifest(unittest.TestCase):
  """BluePilot: sunnylink's Ford section holds every setting the lateral library reads (bp-sunnypilot #12),
  with the manifest's limits. In bp-sunnypilot the section is exactly the manifest without the disable toggle
  (BluePilot is always on there) and without Database Tuning (never offered there). Full BluePilot also lists
  the toggle and its own settings (UI, longitudinal, hybrid gauges), so there the section is a superset of the
  manifest."""

  @classmethod
  def setUpClass(cls):
    cls.items = {i["key"]: i for i in json.loads(SETTINGS_UI.read_text())["vehicle_settings"]["ford"]["items"]}
    cls.manifest = {s.key: s for s in SETTINGS if FULL_BLUEPILOT or s.key not in NOT_IN_BP_SUNNYPILOT}

  def test_same_keys(self):
    self.assertEqual(set(self.manifest) - set(self.items), set())
    if not FULL_BLUEPILOT:
      self.assertEqual(set(self.items) - set(self.manifest), set())

  def test_limits_match_the_manifest(self):
    for key, item in self.items.items():
      if key not in self.manifest:  # one of full BluePilot's own settings
        continue
      rng = self.manifest[key].range
      with self.subTest(key=key):
        if item["widget"] == "option":
          self.assertEqual((item["min"], item["max"]), rng)
        elif item["widget"] == "multiple_button":
          values = [o["value"] for o in item["options"]]
          self.assertEqual((min(values), max(values)), rng)

  def test_mode_and_pinion_are_offroad_only(self):
    for key in OFFROAD_ONLY:
      with self.subTest(key=key):
        assert {"type": "offroad_only"} in self.items[key].get("enablement", [])

  def test_mode_settings_show_only_for_their_mode(self):
    for key, item in self.items.items():
      mode = 0 if key.endswith("_curv") else 1 if key.endswith("_ang") else None
      if mode is None:
        continue
      with self.subTest(key=key):
        assert {"type": "param", "key": "FordPrefLateralControl", "equals": mode} in item.get("visibility", [])

  def test_who_steers_is_changed_offroad_only(self):
    # read at car start: sunnylink writes them only while the device is offroad, as the device's own toggles do
    for key in CHOOSERS:
      if key not in self.manifest:  # bp-sunnypilot lists neither
        continue
      with self.subTest(key=key):
        assert {"type": "offroad_only"} in self.items[key].get("enablement", [])

  def test_who_steers_is_read_at_start_with_the_manifests_text(self):
    for key in CHOOSERS:
      if key not in self.manifest:  # bp-sunnypilot has no disable toggle
        continue
      with self.subTest(key=key):
        setting, item = self.manifest[key], self.items[key]
        self.assertEqual(setting.read, STARTUP)
        self.assertEqual(item["widget"], "toggle")
        self.assertTrue(item["title"].endswith(setting.label))
        self.assertEqual(" ".join(item["description"].split()), setting.description)
        self.assertTrue(item["needs_onroad_cycle"])
        self.assertNotIn(GRAYED_WITH_FIRMWARE, item.get("enablement", []))

  def test_every_setting_read_at_start_has_the_manifests_text(self):
    # who steers and the pinion source: written offroad only, with the library's own text ("Offroad only: ...")
    for key in STARTUP_KEYS:
      if key not in self.manifest:  # bp-sunnypilot lists neither who-steers setting
        continue
      with self.subTest(key=key):
        item = self.items[key]
        self.assertEqual(" ".join(item["description"].split()), self.manifest[key].description)
        self.assertTrue(item["needs_onroad_cycle"])
        assert {"type": "offroad_only"} in item.get("enablement", [])

  def test_the_tuning_is_grayed_while_firmware_control_steers(self):
    for key in TUNING_KEYS:
      with self.subTest(key=key):
        self.assertTrue(GRAYED_WITH_FIRMWARE in self.items[key].get("enablement", []), key)


if __name__ == "__main__":
  unittest.main()
