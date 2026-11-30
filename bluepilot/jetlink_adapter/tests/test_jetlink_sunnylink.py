"""
JetLink's two settings on sunnylink's Vehicle page (the Ford section of settings_ui.json): the text, values and
offroad rule of the on-device menus (openpilot/selfdrive/ui/bp/lib/jetlink_settings.py), so the two can't drift.
"""
import json
import unittest
from pathlib import Path

from openpilot.bluepilot import jetlink_adapter
from openpilot.common.basedir import BASEDIR
from openpilot.selfdrive.ui.bp.lib import jetlink_settings

SETTINGS_UI = Path(BASEDIR) / "openpilot" / "sunnypilot" / "sunnylink" / "settings_ui.json"
OFFROAD_ONLY = {"type": "offroad_only"}  # the compiled #/macros/offroad


class TestJetlinkOnSunnylink(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.items = {i["key"]: i for i in json.loads(SETTINGS_UI.read_text())["vehicle_settings"]["ford"]["items"]}

  def test_link_selector_matches_the_device(self):
    item = self.items[jetlink_settings.LINK_PARAM]
    self.assertEqual(item["widget"], "multiple_button")
    self.assertEqual([o["value"] for o in item["options"]], list(jetlink_adapter.SELECTABLE_MODES))
    self.assertEqual([o["label"] for o in item["options"]],
                     [jetlink_settings.LINK_LABELS[v] for v in jetlink_adapter.SELECTABLE_MODES])
    self.assertEqual(item["description"], jetlink_settings.DESCRIPTION)
    # a change applies while parked (#319): no reboot in the text, no Restart badge
    self.assertTrue(jetlink_settings.DESCRIPTION.endswith("Change offroad only."))
    self.assertFalse(item.get("needs_onroad_cycle", False))

  def test_charge_phone_toggle_matches_the_device(self):
    item = self.items[jetlink_settings.CHARGE_PHONE_PARAM]
    self.assertEqual(item["widget"], "toggle")
    self.assertEqual(item["description"], jetlink_settings.CHARGE_PHONE_DESCRIPTION)
    # the warning (#327): a supply that can't carry the phone restarts the comma
    self.assertTrue(jetlink_settings.CHARGE_PHONE_DESCRIPTION.endswith(
      "a supply that can't carry it restarts the comma. Use it only on harness power. Change offroad only."))
    self.assertFalse(item.get("needs_onroad_cycle", False))
    self.assertNotIn("visibility", item)  # shown whatever the link is set to

  def test_both_are_offroad_only(self):
    for key in (jetlink_settings.LINK_PARAM, jetlink_settings.CHARGE_PHONE_PARAM):
      with self.subTest(key=key):
        self.assertIn(OFFROAD_ONLY, self.items[key].get("enablement", []))


if __name__ == "__main__":
  unittest.main()
