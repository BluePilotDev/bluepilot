"""A saved setting outside its option list must not stop the UI from starting (#565).

The comma four builds its settings pages when the UI starts, and the manager does not restart a UI that exits, so one
saved value the build doesn't offer (from another fork, another build or a restored backup) meant a blank screen.
The widget shows the setting's declared default when that is an option, otherwise the first option, and writes
nothing until an option is picked. The comma 3X page falls back the same way for its two enum settings.

No window here: fonts and textures are stubbed.
"""
from unittest import mock

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.application import gui_app

PERSONALITIES = ["aggressive", "standard", "relaxed"]  # declared default 1 = standard


def _save_raw(key: str, raw: bytes):
  """Save bytes the param's type can't read, as a file written by something else would be."""
  with open(Params().get_param_path(key), "wb") as f:
    f.write(raw)


class _UICase(OpenpilotTestCase):
  def setUp(self):
    from openpilot.selfdrive.ui.ui_state import ui_state
    # ui_state is a singleton: its Params can belong to an earlier test's params directory
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture()),
                  mock.patch.object(ui_state, "params", Params()),
                  mock.patch("raylib_nb.get_time", return_value=0.0)):
      patch.start()
      self.addCleanup(patch.stop)


class TestMiciMultiOptionSetting(_UICase):
  def _personality(self):
    from openpilot.selfdrive.ui.mici.widgets.button import BigMultiParamToggle
    return BigMultiParamToggle("driving personality", "LongitudinalPersonality", PERSONALITIES)

  def test_driving_page_starts_with_a_too_high_personality_and_shows_standard(self):
    Params().put("LongitudinalPersonality", 9, block=True)  # past texas (4), the highest this build offers (#572)
    from openpilot.selfdrive.ui.mici.layouts.settings.driving import DrivingLayoutMici
    self.assertEqual(DrivingLayoutMici()._personality_toggle.value, "standard")

  def test_negative_value_shows_the_declared_default(self):
    Params().put("LongitudinalPersonality", -1, block=True)
    self.assertEqual(self._personality().value, "standard")

  def test_value_of_the_wrong_type_shows_the_declared_default(self):
    _save_raw("LongitudinalPersonality", b"relaxed")
    self.assertEqual(self._personality().value, "standard")

  def test_saved_value_is_left_as_it_was(self):
    params = Params()
    params.put("LongitudinalPersonality", 4, block=True)
    self._personality()
    self.assertEqual(params.get("LongitudinalPersonality"), 4)

  def test_value_in_range_is_shown(self):
    Params().put("LongitudinalPersonality", 2, block=True)
    self.assertEqual(self._personality().value, "relaxed")

  def test_bluepilot_widget_falls_back_to_the_declared_default(self):
    from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigMultiParamToggleBP
    Params().put("BPEgpuBadge", 9, block=True)  # declared default 1 = always
    widget = BigMultiParamToggleBP("External GPU Badge", "BPEgpuBadge", ["off", "always", "warnings only"])
    self.assertEqual(widget.value, "always")

  def test_bluepilot_widget_without_a_declared_default_shows_the_first_option(self):
    from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigMultiParamToggleBP
    Params().put("BPDMStylingChoice", 5, block=True)  # no declared default
    widget = BigMultiParamToggleBP("DM Icon Style", "BPDMStylingChoice", ["Comma 4", "Comma 3x"])
    self.assertEqual(widget.value, "Comma 4")


class TestTiciUnknownEnumSetting(_UICase):
  def test_page_opens_with_unknown_gauge_style_and_lateral_control(self):
    params = Params()
    params.put("FordPrefGaugeStyle", 7, block=True)
    params.put("FordPrefLateralControl", 5, block=True)
    from openpilot.selfdrive.ui.bp.layouts.settings.bluepilot import BluePilotLayout
    layout = BluePilotLayout()
    layout.show_event()  # the refresh reads both again
    self.assertEqual(layout._hybrid_gauge_style_btn.action_item.selected_button, 0)  # flat, the declared default
    self.assertEqual(layout._primary_lateral_control_btn.action_item.selected_button, 0)  # curvature, the declared default
    self.assertEqual((params.get("FordPrefGaugeStyle"), params.get("FordPrefLateralControl")), (7, 5))
