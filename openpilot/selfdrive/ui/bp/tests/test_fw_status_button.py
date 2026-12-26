"""Report Firmware Status in BluePilot's Vehicle section: shown for Fords only; confirm, send off the UI thread, then
a dialog with the outcome. A second button under the Database Tuning heading runs the same report (#807). No window:
fonts and textures are stubbed, and nothing is sent."""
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

  def test_the_database_tuning_button_runs_the_same_report(self):
    for brand, shown in (("ford", True), ("toyota", False)):
      layout = self._layout(brand)
      with self.subTest(brand=brand):
        self.assertTrue(layout._fw_report_db_btn in layout._database_header._managed_items)
        self.assertEqual(layout._database_header._item_visible.get(id(layout._fw_report_db_btn), True), shown)
        self.assertEqual(layout._fw_report_db_btn.callback, layout._report_fw_status)  # the one call site


class TestFwStatusButtonMici(TestFwStatusButton):
  """The comma 4 twin in its Vehicle panel: a big button, a slide-to-confirm, then a dialog."""

  def _layout(self, brand):
    from opendbc.car.structs import car
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.vehicle_mici import VehicleLayoutMici
    CP = None
    if brand is not None:
      CP = car.CarParams.new_message()
      CP.brand = brand
    self.CP = CP
    patch = mock.patch.object(self.ui_state, "CP", CP)
    patch.start()
    self.addCleanup(patch.stop)
    return VehicleLayoutMici()

  def test_in_the_vehicle_section_for_fords_only(self):
    for brand, shown in (("ford", True), ("toyota", False), (None, False)):
      with self.subTest(brand=brand):
        layout = self._layout(brand)
        self.assertTrue(layout.fw_report_btn in layout._scroller._items, "Firmware report button is missing from Vehicle")
        self.assertEqual(layout.fw_report_btn.is_visible, shown)

  def test_confirm_sends_on_a_thread_then_shows_the_outcome(self):
    from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog
    layout = self._layout("ford")
    with mock.patch("openpilot.bluepilot.system.fw_status.report.report_now", return_value=(True, "Sent. Thank you!")) as report_now:
      layout._report_fw_status()
      confirm = self.pushed.pop()
      layout.fw_report_btn._long_press_callback()  # holding the button says what's sent
      details = " ".join(c.value for c in self.pushed.pop()._scroller._items)
      self.assertTrue("first 12 characters of the VIN" in details, details)
      confirm._confirm_callback()
      self.assertFalse(layout.fw_report_btn.enabled)  # busy while sending
      layout._fw_report_thread.join(5)
      layout._check_fw_report_done()
    report_now.assert_called_once()
    self.assertIsNone(layout._fw_report_thread)
    self.assertTrue(layout.fw_report_btn.enabled)
    self.assertIsInstance(self.pushed.pop(), BigDialog)

  def test_a_failed_send_shows_why(self):
    from openpilot.selfdrive.ui.mici.widgets.dialog import SettingDescriptionDialog
    layout = self._layout("ford")
    message = "Not sent: no internet (ConnectionError). Press Report again when the device is online."
    with mock.patch("openpilot.bluepilot.system.fw_status.report.report_now", return_value=(False, message)):
      layout._report_fw_status()
      self.pushed.pop()._confirm_callback()
      layout._fw_report_thread.join(5)
      layout._check_fw_report_done()
    self.assertIsInstance(self.pushed.pop(), SettingDescriptionDialog)

  def test_cancel_sends_nothing(self):
    layout = self._layout("ford")
    with mock.patch("openpilot.bluepilot.system.fw_status.report.report_now") as report_now:
      layout._report_fw_status()
      self.pushed.pop()  # backed out of the slider: its callback never runs
    self.assertIsNone(layout._fw_report_thread)
    report_now.assert_not_called()

  def test_the_database_tuning_button_runs_the_same_report(self):
    """The Lateral page's button runs the Vehicle page's report: one send at a time, whichever page it was tapped on."""
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.lateral_mici import LateralLayoutMici
    vehicle = self._layout("ford")
    lateral = LateralLayoutMici(fw_report=vehicle)
    self.assertTrue(lateral.fw_report_btn.is_visible)
    with mock.patch("openpilot.bluepilot.system.fw_status.report.report_now", return_value=(True, "Sent. Thank you!")) as report_now:
      tap = lateral.fw_report_btn._click_callback
      assert tap is not None
      tap()  # tapped on the Lateral page
      self.pushed.pop()._confirm_callback()
      self.assertFalse(lateral.fw_report_btn.enabled)  # busy on both pages
      self.assertFalse(vehicle.fw_report_btn.enabled)
      vehicle._report_fw_status()  # tapped on the Vehicle page while it sends: nothing more starts
      self.assertEqual(self.pushed, [])
      vehicle._fw_report_thread.join(5)
      vehicle._check_fw_report_done()
    report_now.assert_called_once()
    self.assertTrue(lateral.fw_report_btn.enabled)
