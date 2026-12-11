"""Driving personality settings list all five personalities, closest first, on the comma four and the comma 3X (#572).

No window here: fonts and textures are stubbed.
"""
import unittest
from unittest import mock

import raylib_nb as rl

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.application import gui_app

P = log.LongitudinalPersonality
NAMES = {P.aggressive: "aggressive", P.standard: "standard", P.relaxed: "relaxed", P.yolo: "yolo", P.texas: "texas"}


class TestPersonalitySettings(OpenpilotTestCase):
  def setUp(self):
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture())):
      patch.start()
      self.addCleanup(patch.stop)
    # ui_state is one object per process: point its params at this test's prefix, not an earlier test's
    from openpilot.selfdrive.ui.ui_state import ui_state
    patch = mock.patch.object(ui_state, "params", Params())
    patch.start()
    self.addCleanup(patch.stop)

  def test_comma_four_builds_with_every_saved_value(self):
    from openpilot.selfdrive.ui.mici.layouts.settings.driving import DrivingLayoutMici  # inside the test's params prefix
    for value, name in NAMES.items():
      with self.subTest(value=value):
        Params().put("LongitudinalPersonality", value)
        toggle = DrivingLayoutMici()._personality_toggle
        self.assertEqual(toggle._options, ["texas", "yolo", "aggressive", "standard", "relaxed"])
        self.assertEqual(toggle.value, name)

  def test_comma_four_saves_the_enum_value(self):
    from openpilot.selfdrive.ui.mici.layouts.settings.driving import DrivingLayoutMici
    from openpilot.selfdrive.ui.ui_state import ui_state
    toggle = DrivingLayoutMici()._personality_toggle
    assert toggle._select_callback is not None
    with mock.patch.object(ui_state.params, "put") as put:  # the write is not blocking: check what is written
      for name in ("texas", "yolo", "aggressive", "standard", "relaxed"):
        toggle._select_callback(name)
    self.assertEqual([c.args for c in put.call_args_list],
                     [("LongitudinalPersonality", v) for v in (P.texas, P.yolo, P.aggressive, P.standard, P.relaxed)])

  def test_comma_3x_buttons_closest_first(self):
    from openpilot.selfdrive.ui.layouts.settings.toggles import TogglesLayout
    order = (P.texas, P.yolo, P.aggressive, P.standard, P.relaxed)
    for value in NAMES:
      with self.subTest(value=value):
        Params().put("LongitudinalPersonality", value)
        layout = TogglesLayout()
        buttons = layout._long_personality_setting.action_item
        self.assertEqual([b() if callable(b) else b for b in buttons.buttons], ["Texas", "YOLO", "Aggressive", "Standard", "Relaxed"])
        self.assertEqual(buttons.selected_button, order.index(value))
    for index, value in enumerate(order):
      layout._set_longitudinal_personality(index)
      self.assertEqual(Params().get("LongitudinalPersonality"), value)


if __name__ == "__main__":
  unittest.main()
