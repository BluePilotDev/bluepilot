"""The Database Tuning heading in the lateral settings, on both devices (#807): it says which database the car ran at its
last start and holds the setting, Update Database and Report Firmware Status. Update Database runs off the UI thread,
only while the car is off, and says what happened. No window: fonts and textures are stubbed, and nothing is
downloaded."""
from unittest import mock

import raylib_nb as rl

from openpilot.bluepilot.selfdrive.car import ford_lateral_support as support
from openpilot.bluepilot.system import database_update
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.application import gui_app

# a FordLateralSupport record as card stores it (ford_lateral_support.start_record)
RECORD = {"vin": "", "fingerprint": "FORD_F_150_MK14", "matchedBy": "fw", "fuzzy": False, "active": True, "controller": 1,
          "firmwareSetting": True, "level": 0, "reason": "", "pathAngle": False, "strategy": "ZZ9V-14D003-AA",
          "dataFile": "ZZ94-14D007-AAA", "calibration": "", "otaCounter": "", "fromLastAnswer": False, "degradedReason": "",
          "dashcamOnly": False, "passive": False, "database": support.BUILT_IN_DATABASE}
DOWNLOADED = RECORD | {"database": {"source": "downloaded", "commit": "0123456789abcdef0123456789abcdef01234567",
                                    "date": "2026-12-20T23:30:00-05:00", "reason": ""}}
NOT_IN_DATABASE = RECORD | {"reason": "This steering software isn't in BluePilot's database yet"}
UPDATED = (database_update.UPDATED, "Updated: the database of 2026-12-20 (0123456) is used from the next car start.")


def _text(dialog) -> str:
  label = dialog._label._text
  return label() if callable(label) else label


class SettingsCase(OpenpilotTestCase):
  def setUp(self):
    from openpilot.selfdrive.ui.ui_state import ui_state
    from opendbc.car.structs import car
    self.ui_state = ui_state
    self.params = Params()
    self.params.remove(support.SUPPORT_PARAM)
    self.offroad = True
    self.pushed = []
    CP = car.CarParams.new_message()
    CP.brand = "ford"
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture()),
                  mock.patch.object(gui_app, "push_widget", side_effect=self.pushed.append),
                  mock.patch.object(ui_state, "params", self.params),
                  mock.patch.object(ui_state, "update_params"),
                  mock.patch.object(ui_state, "CP", CP),
                  mock.patch.object(type(ui_state), "is_offroad", lambda _: self.offroad),
                  mock.patch("raylib_nb.get_time", return_value=0.0)):
      patch.start()
      self.addCleanup(patch.stop)

  def _press_update(self, layout):
    raise NotImplementedError  # each device presses its own way

  def _update_enabled(self, layout) -> bool:
    raise NotImplementedError

  def _run_update(self, layout, result=UPDATED):
    """Press Update Database and let its thread finish; returns what update() was called with."""
    with mock.patch.object(database_update, "update", return_value=result) as update:
      self._press_update(layout)
      self.assertFalse(self._update_enabled(layout))  # busy while it runs
      layout._database_update_thread.join(5)
      layout._check_database_update_done()
    self.assertIsNone(layout._database_update_thread)
    return update


class TestComma3X(SettingsCase):
  def _layout(self, record=None):
    from openpilot.selfdrive.ui.bp.layouts.settings.bluepilot import BluePilotLayout
    if record is None:
      self.params.remove(support.SUPPORT_PARAM)
    else:
      self.params.put(support.SUPPORT_PARAM, record, block=True)  # written before the layout reads it
    layout = BluePilotLayout()
    layout.show_event()
    return layout

  def _press_update(self, layout):
    layout._update_database()

  def _update_enabled(self, layout) -> bool:
    return layout._update_database_action.enabled

  def test_one_heading_in_the_lateral_section_holds_the_three_controls(self):
    layout = self._layout()
    header = layout._database_header
    self.assertTrue(layout._lateral_header.owns_header(header))
    self.assertEqual(header._managed_items, [layout._firmware_lateral, layout._update_database_btn, layout._fw_report_db_btn])
    self.assertIn(layout._fw_report_btn, layout._vehicle_header._managed_items)  # the original stays where it was

  def test_the_heading_says_which_database_the_car_runs(self):
    self.assertEqual(self._layout(DOWNLOADED)._database_header._subtitle, "Downloaded 2026-12-20 (0123456)")
    self.assertEqual(self._layout(None)._database_header._subtitle, "Not read yet")

  def test_a_module_not_in_the_database_is_told_to_report_then_update(self):
    layout = self._layout(NOT_IN_DATABASE)
    self.assertEqual(layout._database_header._subtitle, support.NOT_IN_DATABASE_VALUE)
    self.assertIn("Report Firmware Status", layout._update_database_btn.description)

  def test_update_runs_on_a_thread_and_says_what_happened(self):
    layout = self._layout()
    self._run_update(layout).assert_called_once()
    self.assertTrue(self._update_enabled(layout))
    self.assertEqual(_text(self.pushed.pop()), UPDATED[1])

  def test_update_only_while_the_car_is_off(self):
    layout = self._layout()
    self.offroad = False
    self.assertFalse(self._update_enabled(layout))


class TestCommaFour(SettingsCase):
  def _layout(self, record=None):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.lateral_mici import LateralLayoutMici
    if record is None:
      self.params.remove(support.SUPPORT_PARAM)
    else:
      self.params.put(support.SUPPORT_PARAM, record, block=True)  # written before the layout reads it
    layout = LateralLayoutMici()
    layout.show_event()
    return layout

  def _press_update(self, layout):
    from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
    layout._update_database()
    confirm = self.pushed.pop()
    self.assertIsInstance(confirm, BigConfirmationDialog)
    confirm._confirm_callback()

  def _update_enabled(self, layout) -> bool:
    return layout.update_database.enabled

  def test_backing_out_of_the_slider_downloads_nothing(self):
    layout = self._layout()
    with mock.patch.object(database_update, "update") as update:
      layout._update_database()
      self.pushed.pop()  # backed out of the slider: its callback never runs
    self.assertIsNone(layout._database_update_thread)
    update.assert_not_called()

  def test_one_heading_on_the_lateral_page_holds_the_three_controls(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.vehicle_mici import VehicleLayoutMici
    layout = self._layout()
    items = layout._scroller._items
    start = items.index(layout.database)
    self.assertEqual(items[start:start + 4], [layout.database, layout.firmware_lateral, layout.update_database, layout.fw_report_btn])
    vehicle = VehicleLayoutMici()
    self.assertIs(vehicle._scroller._items[-1], vehicle.fw_report_btn)  # the original stays where it was, last

  def test_the_heading_says_which_database_the_car_runs(self):
    from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog
    layout = self._layout(DOWNLOADED)
    self.assertEqual(layout.database.value, "Downloaded 2026-12-20 (0123456)")
    layout.database._click_callback()
    self.assertIsInstance(self.pushed.pop(), BigDialog)

  def test_a_module_not_in_the_database_is_told_to_report_then_update(self):
    layout = self._layout(NOT_IN_DATABASE)
    self.assertEqual(layout.database.value, support.NOT_IN_DATABASE_VALUE)
    self.assertIn("Report Firmware Status", layout._database[1])

  def test_update_runs_on_a_thread_and_says_what_happened(self):
    from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog
    layout = self._layout()
    self._run_update(layout).assert_called_once()
    self.assertTrue(self._update_enabled(layout))
    self.assertEqual(layout.update_database.value, "updated")
    self.assertIsInstance(self.pushed.pop(), BigDialog)

  def test_a_failed_update_says_why(self):
    from openpilot.selfdrive.ui.mici.widgets.dialog import SettingDescriptionDialog
    layout = self._layout()
    self._run_update(layout, (database_update.FAILED, "Not updated: no internet."))
    self.assertEqual(layout.update_database.value, "failed")
    self.assertIsInstance(self.pushed.pop(), SettingDescriptionDialog)

  def test_update_only_while_the_car_is_off(self):
    layout = self._layout()
    self.offroad = False
    layout.show_event()
    self.assertFalse(self._update_enabled(layout))
    self.assertEqual(layout.update_database.value, "Offroad only")

