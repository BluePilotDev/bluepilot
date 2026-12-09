"""BluePilot's comma four vehicle selector: the confirmation says when the choice applies, and the panel shows the vehicle."""
import unittest
from unittest import mock

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.application import gui_app


class TestVehicleSelectMici(OpenpilotTestCase):
  def _confirm_title(self, started: bool) -> str:
    from openpilot.selfdrive.ui.ui_state import ui_state  # inside the test's params prefix: building it writes params
    from openpilot.selfdrive.ui.bp.mici.widgets import vehicle_select_mici as mod
    titles = []
    with mock.patch.object(gui_app, "font", return_value=rl.Font()), \
         mock.patch.object(gui_app, "texture", return_value=rl.Texture()), \
         mock.patch.object(gui_app, "push_widget"), \
         mock.patch.object(mod, "BigConfirmationDialog", lambda title, *a, **k: titles.append(title)), \
         mock.patch.object(ui_state, "started", started):
      mod.VehicleModelSelectMici({}, [])._ask_confirm("FORD_F_150_MK14")
    return titles[0]

  def test_offroad_applies_now(self):
    self.assertEqual(self._confirm_title(started=False), "slide to\napply now")

  def test_onroad_applies_when_offroad(self):
    self.assertEqual(self._confirm_title(started=True), "slide to\napply when offroad")

  def test_model_buttons_show_the_whole_name_small(self):
    from openpilot.selfdrive.ui.bp.mici.widgets import vehicle_select_mici as mod
    long_name = "Hyundai Ioniq 5 (Southeast Asia and Europe only) 2022-24"
    with mock.patch.object(gui_app, "font", return_value=rl.Font()), \
         mock.patch.object(gui_app, "texture", return_value=rl.Texture()):
      panel = mod.VehicleModelSelectMici({}, ["Ford F-150 2021-23", long_name])
    buttons = [b for b in panel._scroller._items if isinstance(b, mod.VehicleNameButton)]
    self.assertEqual(len(buttons), len(panel._scroller._items))
    self.assertEqual([b.text for b in buttons], ["ford f-150 2021-23", long_name.lower()])
    for b in buttons:
      self.assertEqual(b._label.font_size, mod.VEHICLE_NAME_FONT_SIZE)
      self.assertIsNone(b._txt_icon)

  def _status(self, bundle: dict | None = None, fingerprint: str | None = None, by_vin: bool = False) -> str:
    from openpilot.selfdrive.ui.ui_state import ui_state
    from openpilot.selfdrive.ui.bp.mici.widgets import vehicle_select_mici as mod
    params = Params()  # this test's own: ui_state's was opened in the first test's params prefix
    if bundle is not None:
      params.put("CarPlatformBundle", bundle, block=True)
    CP = None if fingerprint is None else mock.Mock(carFingerprint=fingerprint)
    with mock.patch.object(ui_state, "params", params), mock.patch.object(ui_state, "CP", CP), \
         mock.patch.object(mod, "_fingerprinted_by_vin", return_value=by_vin):
      return mod.vehicle_status_text()

  def test_status_manual_selection_wins(self):
    self.assertEqual(self._status({"platform": "FORD_MAVERICK_MK1", "name": "Ford Maverick 2022-24"}, "FORD_F_150_MK14"),
                     "manual: Ford Maverick 2022-24")

  def test_status_fingerprinted(self):
    self.assertEqual(self._status(fingerprint="FORD_F_150_MK14"), "auto: FORD_F_150_MK14")

  def test_status_fingerprinted_by_vin(self):
    self.assertEqual(self._status(fingerprint="FORD_F_150_MK14", by_vin=True), "auto: FORD_F_150_MK14 (by VIN)")

  def test_status_long_name_truncated(self):
    from openpilot.selfdrive.ui.bp.mici.widgets.vehicle_select_mici import STATUS_MAX_LEN
    status = self._status({"name": "Lincoln Aviator Plug-in Hybrid 2020-24 extra"})
    self.assertEqual(len(status), STATUS_MAX_LEN)
    self.assertTrue(status.endswith("..."))

  def test_status_not_recognized(self):
    self.assertEqual(self._status(), "not recognized")
    self.assertEqual(self._status(fingerprint="MOCK"), "not recognized")


if __name__ == "__main__":
  unittest.main()
