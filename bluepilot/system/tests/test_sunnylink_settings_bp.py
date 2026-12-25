"""sunnylink's Theme setting lists the device's own themes, Database Tuning's description starts with the Steering
Support row, and a failure leaves the built item alone."""
import unittest
from unittest import mock

from openpilot.bluepilot.selfdrive.car.ford_lateral_support import SUPPORT_PARAM, support_row
from openpilot.bluepilot.system import sunnylink_settings_bp
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from opendbc.bluepilot_lateral.host_types import LateralController, SupportLevel
from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import _walk_all_items


def schema_with(item: dict) -> dict:
  return {"vehicle_settings": {"ford": {"items": [item]}}}


class TestSunnylinkSettingsBP(unittest.TestCase):
  def test_theme_options_are_the_device_selector(self):
    item = {"key": "BPThemePack", "widget": "option", "options": [{"value": "", "label": "Off"}]}
    entries = [("Off", ""), ("8-Bit Racer", "rad_racer"), ("my_pack", "my_pack")]
    with mock.patch("openpilot.selfdrive.ui.bp.lib.theme_pack.selector_entries", return_value=entries):
      sunnylink_settings_bp.inject(_walk_all_items, schema_with(item))
    self.assertEqual(item["options"], [{"value": v, "label": label} for label, v in entries])

  def test_failure_keeps_the_built_options(self):
    built = [{"value": "", "label": "Off"}]
    item = {"key": "BPThemePack", "widget": "option", "options": list(built)}
    with mock.patch("openpilot.selfdrive.ui.bp.lib.theme_pack.selector_entries", side_effect=OSError):
      sunnylink_settings_bp.inject(_walk_all_items, schema_with(item))
    self.assertEqual(item["options"], built)

  def test_other_items_untouched(self):
    item = {"key": "BPCarGps", "widget": "toggle"}
    sunnylink_settings_bp.inject(_walk_all_items, schema_with(item))
    self.assertEqual(item, {"key": "BPCarGps", "widget": "toggle"})


DESCRIPTION = "On by default. At each start, read the steering module's software."  # as settings_ui.json has it
RECORD = {"vin": "TESTVIN0000000003", "fingerprint": "FORD_F_150_MK14", "matchedBy": "fw", "fuzzy": False, "active": True,
          "controller": int(LateralController.classic), "firmwareSetting": False, "level": int(SupportLevel.full),
          "reason": "Steering software and data file match BluePilot's database", "pathAngle": True,
          "strategy": "ML3V-14D003-BD", "dataFile": "ML34-14D007-EDL", "calibration": "", "otaCounter": "",
          "fromLastAnswer": False, "degradedReason": "", "dashcamOnly": False, "passive": False}


class TestDatabaseTuningShowsSteeringSupport(OpenpilotTestCase):
  def _inject(self) -> dict:
    item = {"key": "FordPrefFirmwareLateral", "widget": "toggle", "description": DESCRIPTION}
    sunnylink_settings_bp.inject(_walk_all_items, schema_with(item))
    return item

  def test_the_row_comes_first(self):
    Params().put(SUPPORT_PARAM, RECORD, block=True)
    value, text = support_row(RECORD)
    self.assertEqual(self._inject()["description"], f"Steering Support: {value}. {text} {DESCRIPTION}")
    self.assertTrue(value == "BluePilot lateral" and "Steering module: ML3V-14D003-BD / ML34-14D007-EDL." in text)

  def test_before_the_first_start(self):
    value, text = support_row(None)
    self.assertEqual(self._inject()["description"], f"Steering Support: {value}. {text} {DESCRIPTION}")

  def test_failure_keeps_the_built_description(self):
    with mock.patch("openpilot.bluepilot.selfdrive.car.ford_lateral_support.support_row", side_effect=KeyError):
      self.assertEqual(self._inject()["description"], DESCRIPTION)


if __name__ == "__main__":
  unittest.main()
