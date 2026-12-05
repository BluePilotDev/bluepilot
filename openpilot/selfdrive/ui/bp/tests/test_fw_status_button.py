"""Report Firmware Status in BluePilot's Vehicle section: shown for Fords only; confirm, send off the UI thread, then
a dialog with the outcome. No window: fonts and textures are stubbed, and nothing is sent."""
from unittest import mock

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import DialogResult


def _text(dialog) -> str:
  label = dialog._label._text
  return label() if callable(label) else label


class TestFwStatusButton(OpenpilotTestCase):
  def setUp(self):
    from openpilot.selfdrive.ui.ui_state import ui_state
    self.ui_state = ui_state
    self.pushed = []
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture()),
                  mock.patch.object(gui_app, "push_widget", side_effect=self.pushed.append),
                  mock.patch.object(ui_state, "params", Params()),
                  mock.patch.object(ui_state, "update_params"),
                  mock.patch("raylib_nb.get_time", return_value=0.0)):
      patch.start()
      self.addCleanup(patch.stop)

  def _layout(self, brand):
    from opendbc.car.structs import car
    from openpilot.selfdrive.ui.bp.layouts.settings.bluepilot import BluePilotLayout
    CP = None
    if brand is not None:
      CP = car.CarParams.new_message()
      CP.brand = brand
    with mock.patch.object(self.ui_state, "CP", CP):
      layout = BluePilotLayout()
      layout.show_event()
    return layout

  def test_in_the_vehicle_section_for_fords_only(self):
    for brand, shown in (("ford", True), ("toyota", False), (None, False)):
      layout = self._layout(brand)
      with self.subTest(brand=brand):
        self.assertTrue(layout._fw_report_btn in layout._vehicle_header._managed_items, "Firmware report button is missing from Vehicle")
        self.assertEqual(layout._vehicle_header._item_visible.get(id(layout._fw_report_btn), True), shown)

  def test_confirm_sends_on_a_thread_then_shows_the_outcome(self):
    layout = self._layout("ford")
    with mock.patch("openpilot.bluepilot.system.fw_status.report.report_now", return_value=(True, "Sent. Thank you!")) as report_now:
      layout._report_fw_status()
      confirm = self.pushed.pop()
      message = _text(confirm)
      self.assertTrue("first 12 characters of the VIN" in message, message)
      confirm._callback(DialogResult.CONFIRM)
      self.assertFalse(layout._fw_report_action.enabled)  # busy while sending
      layout._fw_report_thread.join(5)
      layout._check_fw_report_done()
    report_now.assert_called_once()
    self.assertIsNone(layout._fw_report_thread)
    self.assertTrue(layout._fw_report_action.enabled)
    self.assertEqual(_text(self.pushed.pop()), "Sent. Thank you!")

  def test_cancel_sends_nothing(self):
    layout = self._layout("ford")
    with mock.patch("openpilot.bluepilot.system.fw_status.report.report_now") as report_now:
      layout._report_fw_status()
      self.pushed.pop()._callback(DialogResult.CANCEL)
    self.assertIsNone(layout._fw_report_thread)
    report_now.assert_not_called()
