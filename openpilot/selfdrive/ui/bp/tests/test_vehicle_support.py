"""Car-dependent settings: the hybrid/EV gauges need a car whose fingerprint set the hybrid data flags, the BlueCruise
cluster display a CAN FD Ford that isn't a 16-byte one, holding the blinker through a lane change a 16-byte (TRON)
Ford, and Ford Radar Leads any CAN FD Ford. A setting the car can't use stays listed, grayed out, saying
why; before any car is known everything is usable. No window: fonts and textures are stubbed."""
import contextlib
from unittest import mock

import raylib_nb as rl

from opendbc.car.ford.values import FordFlags
from opendbc.car.structs import car
from opendbc.sunnypilot.car.ford.bluepilot.carstate_ext import FORD_FLAG_BP_HEV_BATTERY_DATA, FORD_FLAG_BP_HEV_CLUSTER_DATA
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.bp.lib.vehicle_support import (battery_supported, blinker_hold_supported, canfd_radar_supported,
                                                            cluster_display_supported, power_flow_supported)
from openpilot.system.ui.lib.application import gui_app

BOTH = FORD_FLAG_BP_HEV_CLUSTER_DATA | FORD_FLAG_BP_HEV_BATTERY_DATA
CANFD = int(FordFlags.CANFD)
NOTE, MICI_NOTE = "Not supported on this vehicle.", "not supported on this vehicle"
# the pin's own TRON flag where it has one; otherwise one patched in, as a pin that gains TRON would add it
TRON = int(FordFlags.TRON) if hasattr(FordFlags, "TRON") else 1 << 5


def _tron_exposed():
  return contextlib.nullcontext() if hasattr(FordFlags, "TRON") else mock.patch.object(FordFlags, "TRON", TRON, create=True)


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
    # the pin's own TRON flag where it has one; otherwise one patched in, as a pin that gains TRON would add it
    tron = int(FordFlags.TRON) if hasattr(FordFlags, "TRON") else 1 << 5
    exposed = contextlib.nullcontext() if hasattr(FordFlags, "TRON") else mock.patch.object(FordFlags, "TRON", tron, create=True)
    with exposed:
      self.assertTrue(cluster_display_supported(_cp(flags=CANFD)))
      self.assertFalse(cluster_display_supported(_cp(flags=CANFD | tron)))

  def test_blinker_hold_on_tron_fords(self):
    with _tron_exposed():
      for CP, shown in ((None, True), (_cp(flags=CANFD | TRON), True), (_cp(flags=CANFD), False), (_cp(), False),
                        (_cp("toyota", TRON), False)):
        with self.subTest(brand=None if CP is None else CP.brand, flags=None if CP is None else CP.flags):
          self.assertEqual(blinker_hold_supported(CP), shown)

  def test_canfd_radar_on_canfd_fords(self):
    with _tron_exposed():
      for CP, shown in ((None, True), (_cp(flags=CANFD), True), (_cp(flags=CANFD | TRON), True), (_cp(), False),
                        (_cp("toyota", CANFD), False)):
        with self.subTest(brand=None if CP is None else CP.brand, flags=None if CP is None else CP.flags):
          self.assertEqual(canfd_radar_supported(CP), shown)

  def test_canfd_radar_empty_opendbc_shows_it(self):
    with mock.patch.dict("sys.modules", {"opendbc.car.ford.values": None}):
      self.assertTrue(canfd_radar_supported(_cp()))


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
        header = next(h for h in layout._section_headers if layout._show_hands_free_ui in h._managed_items)
        self.assertEqual(header._title, "BlueCruise Emulation")
        self.assertNotIn(layout._show_hands_free_ui, layout._vehicle_header._managed_items)
        for item in (layout._show_hands_free_ui, layout._lane_change_cluster):
          self._assert_tici_row(header, item, supported)

  def test_tici_blinker_hold_rows(self):
    Params().put_bool("BPLaneChangeBlinkerHold", True, block=True)
    with _tron_exposed():
      for CP, supported in ((None, True), (_cp(flags=CANFD | TRON), True), (_cp(flags=CANFD), False)):
        layout = self._tici(CP)
        header = next(h for h in layout._section_headers if layout._blinker_hold in h._managed_items)
        with self.subTest(flags=None if CP is None else CP.flags):
          self.assertTrue(layout._lane_change_on_tap in header._managed_items)
          for item in (layout._blinker_hold, layout._lane_change_on_tap):
            self._assert_tici_row(header, item, supported)

  def test_tici_one_tap_needs_the_hold(self):
    Params().put_bool("BPLaneChangeBlinkerHold", False, block=True)
    with _tron_exposed():
      layout = self._tici(_cp(flags=CANFD | TRON))
    self.assertTrue(layout._blinker_hold.action_item.enabled)
    self.assertFalse(layout._lane_change_on_tap.action_item.enabled)

  def test_tici_move_over_without_blendful_and_the_gap_rows(self):
    # Move Over for Trucks' radar tracker runs without Blendful (only its shift needs it): the gap check reads it
    params = Params()
    params.put_bool("Blendful", False, block=True)
    for nudge, gap in ((False, False), (True, False), (True, True)):
      params.put_bool("BPLaneNudge", nudge, block=True)
      params.put_bool("BPLaneChangeGapCheck", gap, block=True)
      layout = self._tici(_cp(flags=CANFD))
      with self.subTest(nudge=nudge, gap=gap):
        self.assertTrue(layout._lane_nudge.action_item.enabled)
        self.assertEqual(layout._gap_check.action_item.enabled, nudge)
        self.assertEqual(layout._gap_slowdown.action_item.enabled, nudge and gap)
    layout = self._tici(_cp())  # no CAN FD front radar
    for item in (layout._lane_nudge, layout._gap_check, layout._gap_slowdown):
      self.assertFalse(item.action_item.enabled)

  def test_tici_canfd_radar_row(self):
    for CP, supported in ((None, True), (_cp(flags=CANFD), True), (_cp(), False)):
      layout = self._tici(CP)
      with self.subTest(flags=None if CP is None else CP.flags):
        self._assert_tici_row(layout._vehicle_header, layout._canfd_radar_leads, supported)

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
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.bluecruise_mici import BlueCruiseLayoutMici
    Params().put_bool("send_hands_free_cluster_msg", True, block=True)
    for CP, supported in ((None, True), (_cp(flags=CANFD), True), (_cp(), False)):
      with mock.patch.object(self.ui_state, "CP", CP), self.subTest(flags=None if CP is None else CP.flags):
        panel = BlueCruiseLayoutMici()
        panel.show_event()
        for item in (panel.show_hands_free_ui, panel.lane_change_cluster):
          self.assertTrue(item.is_visible)
          self.assertEqual(item.enabled, supported)
          self.assertEqual(item.value, "" if supported else MICI_NOTE)

  def test_mici_blinker_hold(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.bluecruise_mici import BlueCruiseLayoutMici
    Params().put_bool("BPLaneChangeBlinkerHold", True, block=True)
    with _tron_exposed():
      for CP, supported in ((None, True), (_cp(flags=CANFD | TRON), True), (_cp(flags=CANFD), False)):
        with mock.patch.object(self.ui_state, "CP", CP), self.subTest(flags=None if CP is None else CP.flags):
          panel = BlueCruiseLayoutMici()
          panel.show_event()
          for item in (panel.blinker_hold, panel.lane_change_on_tap):
            self.assertTrue(item.is_visible)
            self.assertEqual(item.enabled, supported)
            self.assertEqual(item.value, "" if supported else MICI_NOTE)

  def test_mici_move_over_without_blendful_and_the_gap_rows(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.bluecruise_mici import BlueCruiseLayoutMici
    params = Params()
    params.put_bool("Blendful", False, block=True)
    for nudge, gap in ((False, False), (True, False), (True, True)):
      params.put_bool("BPLaneNudge", nudge, block=True)
      params.put_bool("BPLaneChangeGapCheck", gap, block=True)
      with mock.patch.object(self.ui_state, "CP", _cp(flags=CANFD)), self.subTest(nudge=nudge, gap=gap):
        panel = BlueCruiseLayoutMici()
        panel.show_event()
        self.assertTrue(panel.lane_nudge.enabled)
        self.assertEqual(panel.lane_nudge.value, "no shift without Blendful")
        self.assertEqual(panel.gap_check.enabled, nudge)
        self.assertEqual(panel.gap_slowdown.enabled, nudge and gap)
    with mock.patch.object(self.ui_state, "CP", _cp()):
      panel = BlueCruiseLayoutMici()
      panel.show_event()
      for item in (panel.lane_nudge, panel.gap_check, panel.gap_slowdown):
        self.assertFalse(item.enabled)
        self.assertEqual(item.value, MICI_NOTE)

  def test_mici_vehicle_keeps_the_rest(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.vehicle_mici import VehicleLayoutMici
    with mock.patch.object(self.ui_state, "CP", None):
      panel = VehicleLayoutMici()
      panel.show_event()
    self.assertTrue(panel.car_gps.is_visible)
    self.assertFalse(hasattr(panel, "show_hands_free_ui"))

  def test_mici_canfd_radar(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.vehicle_mici import VehicleLayoutMici
    for CP, supported in ((None, True), (_cp(flags=CANFD), True), (_cp(), False)):
      with mock.patch.object(self.ui_state, "CP", CP), self.subTest(flags=None if CP is None else CP.flags):
        panel = VehicleLayoutMici()
        panel.show_event()
        self.assertTrue(panel.canfd_radar_leads.is_visible)
        self.assertEqual(panel.canfd_radar_leads.enabled, supported)
        self.assertEqual(panel.canfd_radar_leads.value, "" if supported else MICI_NOTE)
