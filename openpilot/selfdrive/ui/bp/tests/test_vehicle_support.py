"""Car-dependent settings: the hybrid/EV gauges need a car whose fingerprint set the hybrid data flags, the BlueCruise
cluster display a CAN FD Ford that isn't a 16-byte one. A setting the car can't use stays listed, grayed out, saying
why; before any car is known everything is usable. No window: fonts and textures are stubbed."""
from unittest import mock

import raylib_nb as rl

from opendbc.car.ford.values import FordFlags
from opendbc.car.structs import car
from opendbc.sunnypilot.car.ford.bluepilot.carstate_ext import FORD_FLAG_BP_HEV_BATTERY_DATA, FORD_FLAG_BP_HEV_CLUSTER_DATA
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.bp.lib.vehicle_support import battery_supported, cluster_display_supported, power_flow_supported
from openpilot.system.ui.lib.application import gui_app

BOTH = FORD_FLAG_BP_HEV_CLUSTER_DATA | FORD_FLAG_BP_HEV_BATTERY_DATA
CANFD = int(FordFlags.CANFD)
NOTE, MICI_NOTE = "Not supported on this vehicle.", "not supported on this vehicle"


def _cp(brand: str = "ford", flags: int = 0):
  CP = car.CarParams.new_message()
  CP.brand = brand
  CP.flags = flags
  return CP


class TestHybridSupport(OpenpilotTestCase):
  def test_no_car_yet_shows_both(self):
    self.assertTrue(power_flow_supported(None))
    self.assertTrue(battery_supported(None))

  def test_each_gauge_follows_its_own_flag(self):
    for flags, power_flow, battery in ((0, False, False), (FORD_FLAG_BP_HEV_CLUSTER_DATA, True, False),
                                       (FORD_FLAG_BP_HEV_BATTERY_DATA, False, True), (BOTH, True, True)):
      with self.subTest(flags=flags):
        self.assertEqual(power_flow_supported(_cp(flags=flags)), power_flow)
        self.assertEqual(battery_supported(_cp(flags=flags)), battery)

  def test_other_brands_never(self):
    # another brand's flag bits mean something else
    self.assertFalse(power_flow_supported(_cp("toyota", BOTH)))
    self.assertFalse(battery_supported(_cp("toyota", BOTH)))

  def test_empty_opendbc_shows_both(self):
    with mock.patch("openpilot.selfdrive.ui.bp.lib.vehicle_support._hybrid_flags", return_value=None):
      self.assertTrue(power_flow_supported(_cp(flags=0)))
      self.assertTrue(battery_supported(_cp(flags=0)))

  def test_cluster_display_on_canfd_fords_on_the_public_pin(self):
    for CP, shown in ((None, True), (_cp(flags=CANFD), True), (_cp(), False), (_cp("toyota", CANFD), False)):
      with self.subTest(brand=None if CP is None else CP.brand, flags=None if CP is None else CP.flags):
        self.assertEqual(cluster_display_supported(CP), shown)

  def test_cluster_display_when_the_pin_exposes_tron(self):
    tron = 1 << 5
    with mock.patch.object(FordFlags, "TRON", tron, create=True):
      self.assertTrue(cluster_display_supported(_cp(flags=CANFD)))
      self.assertFalse(cluster_display_supported(_cp(flags=CANFD | tron)))


class TestSettingsRows(OpenpilotTestCase):
  def setUp(self):
    from openpilot.selfdrive.ui.ui_state import ui_state
    self.ui_state = ui_state
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture()),
                  mock.patch.object(ui_state, "params", Params()),
                  mock.patch.object(ui_state, "update_params"),
                  mock.patch("raylib_nb.get_time", return_value=0.0)):
      patch.start()
      self.addCleanup(patch.stop)

  def _tici(self, CP):
    from openpilot.selfdrive.ui.bp.layouts.settings.bluepilot import BluePilotLayout
    with mock.patch.object(self.ui_state, "CP", CP):
      layout = BluePilotLayout()
      layout.show_event()
    return layout

  def _assert_tici_row(self, header, item, supported: bool):
    """Still listed; grayed out with the note first in its description when the car can't use it."""
    self.assertTrue(item in header._managed_items)
    self.assertTrue(header._item_visible.get(id(item), True))
    self.assertEqual(item.action_item.enabled, supported)
    self.assertEqual(item.description.startswith(NOTE), not supported, item.description)

  def test_tici_hybrid_rows(self):
    Params().put_bool("FordPrefHybridPowerFlow", True, block=True)  # gauge size and style also need the power flow gauge on
    for CP, power_flow, battery in ((None, True, True), (_cp(flags=0), False, False),
                                    (_cp(flags=FORD_FLAG_BP_HEV_CLUSTER_DATA), True, False),
                                    (_cp(flags=FORD_FLAG_BP_HEV_BATTERY_DATA), False, True), (_cp(flags=BOTH), True, True)):
      layout = self._tici(CP)
      header = next(h for h in layout._section_headers if layout._show_hybrid_power_flow in h._managed_items)
      with self.subTest(flags=None if CP is None else CP.flags):
        self._assert_tici_row(header, layout._show_hybrid_battery_status, battery)
        for item in (layout._show_hybrid_power_flow, layout._hybrid_gauge_size_btn, layout._hybrid_gauge_style_btn):
          self._assert_tici_row(header, item, power_flow)
        self.assertTrue(layout._park_sensors.action_item.enabled)  # the rest of the section is untouched

  def test_tici_cluster_rows(self):
    Params().put_bool("send_hands_free_cluster_msg", True, block=True)
    for CP, supported in ((None, True), (_cp(flags=CANFD), True), (_cp(), False)):
      layout = self._tici(CP)
      with self.subTest(flags=None if CP is None else CP.flags):
        for item in (layout._show_hands_free_ui, layout._lane_change_cluster):
          self._assert_tici_row(layout._vehicle_header, item, supported)
        reader = layout._module_read_btn
        self.assertTrue(reader in layout._vehicle_header._managed_items)
        self.assertEqual(layout._vehicle_header._item_visible.get(id(reader), True), CP is not None)
        self.assertTrue(reader.action_item.enabled)

  def test_mici_power_flow(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.visuals_mici import VisualsLayoutMici
    Params().put_bool("FordPrefHybridPowerFlow", True, block=True)
    for CP, supported in ((None, True), (_cp(flags=FORD_FLAG_BP_HEV_BATTERY_DATA), False),
                          (_cp(flags=FORD_FLAG_BP_HEV_CLUSTER_DATA), True)):
      with mock.patch.object(self.ui_state, "CP", CP):
        panel = VisualsLayoutMici()
        panel.show_event()
      with self.subTest(flags=None if CP is None else CP.flags):
        self.assertTrue(panel.show_hybrid_power_flow.is_visible)
        self.assertEqual(panel.show_hybrid_power_flow.enabled, supported)
        self.assertEqual(panel.show_hybrid_power_flow.value, "" if supported else MICI_NOTE)
        self.assertEqual(panel.hybrid_power_flow_style.enabled, supported)

  def test_mici_cluster(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.vehicle_mici import VehicleLayoutMici
    Params().put_bool("send_hands_free_cluster_msg", True, block=True)
    for CP, supported in ((None, True), (_cp(flags=CANFD), True), (_cp(), False)):
      with mock.patch.object(self.ui_state, "CP", CP), self.subTest(flags=None if CP is None else CP.flags):
        panel = VehicleLayoutMici()
        panel.show_event()
        for item in (panel.show_hands_free_ui, panel.lane_change_cluster):
          self.assertTrue(item.is_visible)
          self.assertEqual(item.enabled, supported)
          self.assertEqual(item.value, "" if supported else MICI_NOTE)
        self.assertTrue(panel.car_gps.is_visible)
        self.assertTrue(panel.module_read_btn in panel._scroller._items)
        self.assertEqual(panel.module_read_btn.is_visible, CP is not None)
        self.assertTrue(panel.module_read_btn.enabled)
