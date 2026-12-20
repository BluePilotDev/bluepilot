"""BluePilot MICI: BlueCruise Emulation panel: the BlueCruise display on the cluster, lane changes on it, holding the
blinker through a lane change, one-tap lane changes, waiting for room ahead in the next lane and easing off to make it,
and Move Over for Trucks. Settings a car can't use are grayed with a note (vehicle_support.py). Move Over for Trucks'
shift needs Blendful running; its radar tracker, which the gap check reads, doesn't."""

from collections.abc import Callable

from openpilot.selfdrive.ui.bp.lib.blendful import blendful_running
from openpilot.selfdrive.ui.bp.lib.vehicle_support import blinker_hold_supported, canfd_radar_supported, cluster_display_supported
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigParamControlBP
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller


class BlueCruiseLayoutMici(NavScroller):
  def __init__(self, back_callback: Callable[[], None] | None = None):
    super().__init__()
    if back_callback is not None:
      self.set_back_callback(back_callback)

    self.show_hands_free_ui = BigParamControlBP("Show BlueCruise UI on Cluster", "send_hands_free_cluster_msg")
    self.lane_change_cluster = BigParamControlBP("Show Lane Changes on Cluster", "BPLaneChangeCluster")
    self.blinker_hold = BigParamControlBP("Hold Blinker Through Lane Change", "BPLaneChangeBlinkerHold")
    self.lane_change_on_tap = BigParamControlBP("Change Lanes After One Tap", "BPLaneChangeOnTap")
    self.gap_check = BigParamControlBP("Wait for Room Ahead", "BPLaneChangeGapCheck")
    self.gap_slowdown = BigParamControlBP("Ease Off to Make Room", "BPLaneChangeGapSlowdown")
    self.lane_nudge = BigParamControlBP("Move Over for Trucks", "BPLaneNudge")
    self._cluster_supported = True
    self._hold_supported = True
    self._nudge_supported = True
    self._blendful = True  # Move Over for Trucks' shift moves Blendful's target in the lane
    self.show_hands_free_ui.set_enabled(lambda: self._cluster_supported)
    self.lane_change_cluster.set_enabled(lambda: self._cluster_supported and self.show_hands_free_ui._checked)
    self.blinker_hold.set_enabled(lambda: self._hold_supported)
    self.lane_change_on_tap.set_enabled(lambda: self._hold_supported and self.blinker_hold._checked)
    self.gap_check.set_enabled(lambda: self._nudge_supported and self.lane_nudge._checked)
    self.gap_slowdown.set_enabled(lambda: self._nudge_supported and self.lane_nudge._checked and self.gap_check._checked)
    self.lane_nudge.set_enabled(lambda: self._nudge_supported)

    self._scroller.add_widgets([
      self.show_hands_free_ui,
      self.lane_change_cluster,
      self.blinker_hold,
      self.lane_change_on_tap,
      self.gap_check,
      self.gap_slowdown,
      self.lane_nudge,
    ])

    self._refresh_toggles = (
      ("send_hands_free_cluster_msg", self.show_hands_free_ui),
      ("BPLaneChangeCluster", self.lane_change_cluster),
      ("BPLaneChangeBlinkerHold", self.blinker_hold),
      ("BPLaneChangeOnTap", self.lane_change_on_tap),
      ("BPLaneChangeGapCheck", self.gap_check),
      ("BPLaneChangeGapSlowdown", self.gap_slowdown),
      ("BPLaneNudge", self.lane_nudge),
    )

    ui_state.add_offroad_transition_callback(self._update_toggles)

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._cluster_supported = cluster_display_supported(ui_state.CP)
    self._hold_supported = blinker_hold_supported(ui_state.CP)
    self._nudge_supported = canfd_radar_supported(ui_state.CP)
    self._blendful = blendful_running()
    unsupported = tr("not supported on this vehicle")
    for item in (self.show_hands_free_ui, self.lane_change_cluster):
      item.set_value("" if self._cluster_supported else unsupported)
    for item in (self.blinker_hold, self.lane_change_on_tap):
      item.set_value("" if self._hold_supported else unsupported)
    for item in (self.gap_check, self.gap_slowdown):
      item.set_value("" if self._nudge_supported else unsupported)
    self.lane_nudge.set_value(unsupported if not self._nudge_supported else "" if self._blendful else tr("no shift without Blendful"))
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
