"""BluePilot MICI: Lateral panel — steering support, Database Tuning (firmware control), tuning (factors, lane change,
offset), mode display, and sunnypilot's lane change settings (the comma 3X has them under sunnypilot's Steering
settings). The tuning is grayed out while firmware control steers the car (ford_lateral_support.tuning_grayed)."""

from collections.abc import Callable

from opendbc.sunnypilot.car.interfaces import has_bsm
from openpilot.common.bluepilot import is_private_build
from openpilot.selfdrive.ui.bp.lib.blendful import blendful_running
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigParamControlBP
from openpilot.selfdrive.ui.bp.mici.widgets.floatbutton import BigParamFloatControl, BigParamIntControl
from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller
from opendbc.bluepilot_lateral.classic.lateral_curv_ext import PrimaryLateralControl
from openpilot.bluepilot.selfdrive.car.ford_lateral_support import OFFROAD_ONLY_KEYS, SUPPORT_PARAM, restart_notice, \
  support_row, tuning_grayed
from openpilot.selfdrive.ui.bp.lib.bp_icon import bp_icon

# sunnypilot's AutoLaneChangeTimer values, named as its comma 3X lane change settings name them
AUTO_LANE_CHANGE_LABELS = {
  AutoLaneChangeMode.OFF: "off",
  AutoLaneChangeMode.NUDGE: "nudge",
  AutoLaneChangeMode.NUDGELESS: "nudgeless",
  AutoLaneChangeMode.HALF_SECOND: "0.5 s",
  AutoLaneChangeMode.ONE_SECOND: "1 s",
  AutoLaneChangeMode.TWO_SECONDS: "2 s",
  AutoLaneChangeMode.THREE_SECONDS: "3 s",
}


class AutoLaneChangeControl(BigParamIntControl):
  """AutoLaneChangeTimer: off, nudge (the driver pushes the wheel), or a change on its own after the blinker, at once
  (nudgeless) or after a delay."""
  def __init__(self):
    super().__init__("Auto Lane Change by Blinker", "AutoLaneChangeTimer",
                     min=AutoLaneChangeMode.OFF, max=AutoLaneChangeMode.THREE_SECONDS)

  def _format_value(self, value: int) -> str:
    return AUTO_LANE_CHANGE_LABELS.get(value, str(value))


def show_restart_notice(key: str):
  """A setting read only at car start (who steers, the pinion source) changed: it applies at the next start, say so."""
  notice = restart_notice(key, ui_state.started)
  if notice is not None:
    gui_app.push_widget(BigDialog(*notice))


class LateralLayoutMici(NavScroller):
  def __init__(self, back_callback: Callable[[], None] | None = None):
    super().__init__()
    if back_callback is not None:
      self.set_back_callback(back_callback)

    # How this Ford is steered; a tap shows why, the steering module's part numbers and how the car was matched
    self._support = support_row(None)
    self.support = BigButtonBP("steering support", self._support[0], bp_icon("steering_support"), icon_size=80)
    self.support.set_click_callback(lambda: gui_app.push_widget(BigDialog(self._support[0], self._support[1])))
    # Database Tuning, firmware control in the code (bluepilot_lateral FordPrefFirmwareLateral), off by default; applies
    # at the next start. Listed on a private build only (common/bluepilot.py is_private_build)
    self.firmware_lateral = BigParamControlBP("Database Tuning", "FordPrefFirmwareLateral",
                                              toggle_callback=lambda _: show_restart_notice("FordPrefFirmwareLateral"))

    # --- Angle-mode-only items ---
    self.low_speed_factor = BigParamFloatControl(
      "Low Speed Adjustment Factor", "FordLowSpeedFactor_ang", min=0.5, max=1.5, step=0.01,
    )
    self.high_speed_factor = BigParamFloatControl(
      "High Speed Adjustment Factor", "FordHighSpeedFactor_ang", min=0.5, max=1.5, step=0.01,
    )
    self.high_speed_dampening = BigParamFloatControl(
      "High Speed Low Curve Adjustment Factor", "FordHighSpeedDampening_ang", min=0.25, max=1.25, step=0.01,
    )
    self.lane_change_factor_high_ang = BigParamFloatControl(
      "Lane Change Factor High", "lane_change_factor_high_ang", min=0.85, max=1.50,
    )
    # Lane centering trim — angle mode's "advanced lane positioning" (curvature-domain trim,
    # see opendbc/sunnypilot/car/ford/lane_center_trim.py).
    self.enable_lane_positioning_ang = BigParamControlBP(
      "Enable Lane Positioning", "enable_lane_positioning_ang",
    )
    self.enable_lane_full_mode_ang = BigParamControlBP(
      "Enable Lanefull Mode", "enable_lane_full_mode_ang",
    )
    self.custom_path_offset_ang = BigParamFloatControl(
      "In-Lane Offset", "custom_path_offset_ang", min=-0.5, max=0.5, step=0.01,
    )
    self.lane_centering_strength_ang = BigParamFloatControl(
      "Lane Centering Strength", "lane_centering_strength_ang", min=0.0, max=1.0, step=0.05,
    )

    # --- Always-visible items ---
    self.disable_BP_lat = BigParamControlBP("Disable BP Lateral Control", "disable_BP_lat_UI",
                                            toggle_callback=lambda _: show_restart_notice("disable_BP_lat_UI"))
    self.disable_lane_change_under_speed = BigParamControlBP(
      "Disable Auto Lane Change Under Speed", "BlinkerPauseLaneChange",
      toggle_callback=lambda state: self.blinker_min_speed.set_enabled(state),
    )
    self.blinker_min_speed = BigParamIntControl(
      "Minimum Speed to Pause Lane Change", "BlinkerMinLateralControlSpeed", min=5, max=50, step=5,
    )
    self.show_lateral_control = BigParamControlBP("Show Lateral Control Mode", "BpShowLateralControl")
    # sunnypilot's lane change settings (lane_change_settings.py on the comma 3X): the same params, so either device
    # sets them
    self.auto_lane_change = AutoLaneChangeControl()
    self.lane_change_bsm_delay = BigParamControlBP("Auto Lane Change: Delay with Blind Spot", "AutoLaneChangeBsmDelay")
    self.lane_change_road_edge = BigParamControlBP("Block Lane Change: Road Edge Detection", "RoadEdgeLaneChangeEnabled")
    self.lane_change_blinker_hold = BigParamControlBP("Hold Blinker Through Lane Change", "BPLaneChangeBlinkerHold")

    # --- Curvature-mode-only items ---
    self.lane_change_factor_high_curv = BigParamFloatControl(
      "Lane Change Factor High", "lane_change_factor_high_curv", min=0.5, max=1.0,
    )
    self.custom_path_offset = BigParamFloatControl(
      "In-Lane Offset", "custom_path_offset_curv", min=-0.5, max=0.5,
    )
    self.enable_human_turn_detection = BigParamControlBP(
      "Enable Human Turn Detection", "enable_human_turn_detection_curv",
    )
    self.enable_lane_positioning = BigParamControlBP(
      "Enable Lane Positioning", "enable_lane_positioning_curv",
    )
    self.enable_lane_full_mode = BigParamControlBP(
      "Enable Lanefull Mode", "enable_lane_full_mode_curv",
    )
    self.custom_profile = BigParamControlBP(
      "Use Custom Tuning Profile", "custom_profile_curv",
    )
    self.pc_blend_ratio_high_C = BigParamFloatControl(
      "Predicted Curvature Blend Ratio High", "pc_blend_ratio_high_C_UI_curv", min=0.0, max=1.0, step=0.05,
    )
    self.pc_blend_ratio_low_C = BigParamFloatControl(
      "Predicted Curvature Blend Ratio Low", "pc_blend_ratio_low_C_UI_curv", min=0.0, max=1.0, step=0.05,
    )
    self.lc_pid_gain = BigParamFloatControl(
      "Centering PID Gain", "LC_PID_gain_UI_curv", min=0.0, max=50.0, step=0.5,
    )

    self._scroller.add_widgets([
      self.support,
      *([self.firmware_lateral] if is_private_build() else []),
      self.low_speed_factor,
      self.high_speed_factor,
      self.high_speed_dampening,
      self.lane_change_factor_high_ang,
      self.enable_lane_positioning_ang,
      self.enable_lane_full_mode_ang,
      self.custom_path_offset_ang,
      self.lane_centering_strength_ang,
      self.disable_lane_change_under_speed,
      self.blinker_min_speed,
      self.auto_lane_change,
      self.lane_change_blinker_hold,
      self.lane_change_bsm_delay,
      self.lane_change_road_edge,
      self.lane_change_factor_high_curv,
      self.enable_human_turn_detection,
      self.custom_path_offset,
      self.enable_lane_positioning,
      self.enable_lane_full_mode,
      self.custom_profile,
      self.pc_blend_ratio_high_C,
      self.pc_blend_ratio_low_C,
      self.lc_pid_gain,
      self.show_lateral_control,
      self.disable_BP_lat,
    ])

    self._refresh_toggles = (
      ("disable_BP_lat_UI", self.disable_BP_lat),
      ("BlinkerPauseLaneChange", self.disable_lane_change_under_speed),
      ("enable_human_turn_detection_curv", self.enable_human_turn_detection),
      ("enable_lane_positioning_curv", self.enable_lane_positioning),
      ("enable_lane_full_mode_curv", self.enable_lane_full_mode),
      ("custom_profile_curv", self.custom_profile),
      ("enable_lane_positioning_ang", self.enable_lane_positioning_ang),
      ("enable_lane_full_mode_ang", self.enable_lane_full_mode_ang),
      ("FordPrefFirmwareLateral", self.firmware_lateral),
      ("BpShowLateralControl", self.show_lateral_control),
      ("BPLaneChangeBlinkerHold", self.lane_change_blinker_hold),
      ("AutoLaneChangeBsmDelay", self.lane_change_bsm_delay),
      ("RoadEdgeLaneChangeEnabled", self.lane_change_road_edge),
    )

    ui_state.add_offroad_transition_callback(self._update_toggles)

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
    # firmware control steered this car at its last start: none of BluePilot's lateral tuning is used
    tuning = not tuning_grayed(ui_state.params)
    for item in self._tuning_items():
      item.set_enabled(tuning)
    # the settings that choose who steers are read at car start: changed offroad only, the reason as the value
    for key, item in self._refresh_toggles:
      if key in OFFROAD_ONLY_KEYS:
        item.set_enabled(ui_state.is_offroad)
        item.set_value("" if ui_state.is_offroad() else "Offroad only")
    # While Blendful runs, both Lanefull toggles show off and are locked, with the reason as the value; nothing is written
    blendful_locked = blendful_running()
    for item in (self.enable_lane_full_mode, self.enable_lane_full_mode_ang):
      if blendful_locked:
        item.set_checked(False)
      item.set_value("Off while Blendful is on" if blendful_locked else "")
    self.enable_lane_full_mode.set_enabled(tuning and not blendful_locked)
    plat_idx = PrimaryLateralControl(ui_state.params.get("FordPrefLateralControl", return_default=True) or 0)
    is_angle = (plat_idx == PrimaryLateralControl.angle)
    is_curv = not is_angle
    self.low_speed_factor.set_visible(is_angle)
    self.high_speed_factor.set_visible(is_angle)
    self.high_speed_dampening.set_visible(is_angle)
    self.lane_change_factor_high_ang.set_visible(is_angle)
    self.enable_lane_positioning_ang.set_visible(is_angle)
    lane_pos_ang = ui_state.params.get_bool("enable_lane_positioning_ang")
    self.enable_lane_full_mode_ang.set_visible(is_angle)
    self.enable_lane_full_mode_ang.set_enabled(tuning and lane_pos_ang and not blendful_locked)
    self.custom_path_offset_ang.set_visible(is_angle)
    self.custom_path_offset_ang.set_enabled(tuning and lane_pos_ang)
    self.lane_centering_strength_ang.set_visible(is_angle)
    self.lane_centering_strength_ang.set_enabled(tuning and lane_pos_ang)
    self.blinker_min_speed.set_enabled(ui_state.params.get_bool("BlinkerPauseLaneChange"))
    # as on the comma 3X: the blind spot delay needs a car with blind spot monitoring and a timed or nudgeless change
    # (sunnypilot's ui_state clears the param for a car without it)
    bsm = ui_state.CP is not None and has_bsm(ui_state.CP, ui_state.CP_SP)
    self.lane_change_bsm_delay.set_enabled(lambda: bsm and self.auto_lane_change.get_param() > AutoLaneChangeMode.NUDGE)
    for item in (
      self.lane_change_factor_high_curv,
      self.enable_human_turn_detection,
      self.enable_lane_positioning,
      self.enable_lane_full_mode,
      self.custom_profile,
      self.pc_blend_ratio_high_C,
      self.pc_blend_ratio_low_C,
      self.lc_pid_gain,
    ):
      item.set_visible(is_curv)
    self._support = support_row(ui_state.params.get(SUPPORT_PARAM))
    self.support.set_value(self._support[0])

  def _tuning_items(self) -> tuple:
    return (self.low_speed_factor, self.high_speed_factor, self.high_speed_dampening, self.lane_change_factor_high_ang,
            self.enable_lane_positioning_ang, self.enable_lane_full_mode_ang, self.custom_path_offset_ang,
            self.lane_centering_strength_ang, self.lane_change_factor_high_curv, self.enable_human_turn_detection,
            self.custom_path_offset, self.enable_lane_positioning, self.enable_lane_full_mode, self.custom_profile,
            self.pc_blend_ratio_high_C, self.pc_blend_ratio_low_C, self.lc_pid_gain)
