"""sunnylink's Theme setting lists the device's own themes, and a failure leaves the built list alone."""
import unittest
from unittest import mock

from openpilot.bluepilot.system import sunnylink_settings_bp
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


if __name__ == "__main__":
  unittest.main()
