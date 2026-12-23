"""BluePilot MICI: Lateral panel — steering support, the Database Tuning heading (which database the car runs, then
Database Tuning (firmware control), Update Database and Report Firmware Status), tuning (factors, lane change, offset),
mode display, and sunnypilot's lane change settings (the comma 3X has them under sunnypilot's Steering settings). The
tuning is grayed out while firmware control steers the car (ford_lateral_support.tuning_grayed)."""

import threading
from collections.abc import Callable

from opendbc.sunnypilot.car.interfaces import has_bsm
from openpilot.selfdrive.ui.bp.lib.blendful import blendful_running
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigParamControlBP
from openpilot.selfdrive.ui.bp.mici.widgets.floatbutton import BigParamFloatControl, BigParamIntControl
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog, SettingDescriptionDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller
from opendbc.bluepilot_lateral.classic.lateral_curv_ext import PrimaryLateralControl
from openpilot.bluepilot.selfdrive.car.ford_lateral_support import OFFROAD_ONLY_KEYS, SUPPORT_PARAM, database_row, \
  restart_notice, support_row, tuning_grayed
from openpilot.bluepilot.system import database_update
from openpilot.bluepilot.system.fw_status import report as fw_status_report
from openpilot.selfdrive.ui.bp.lib.bp_icon import bp_icon
from openpilot.selfdrive.ui.bp.lib.setting_icons import ROW_ICON_SIZE

FW_REPORT_ICON = "icons_mici/settings/device/info.png"
# What a report holds, the comma 3X button's confirmation text; here it opens on a long press, as setting descriptions do.
FW_REPORT_DETAILS = ("Sends this car's steering module part numbers, the other modules' software numbers, the fingerprint, " +
                     "the first 12 characters of the VIN (not the serial number) and this device's dongle ID to the " +
                     "BluePilot developers, to check them against BluePilot's firmware tuning tables. The car must have " +
                     "been on since the device started.")
FW_REPORT_HINT = "hold to see what's sent"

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
    self.support = BigButtonBP("steering support", self._support[0], bp_icon("steering_support"), icon_size=ROW_ICON_SIZE)
    self.support.set_click_callback(lambda: gui_app.push_widget(BigDialog(self._support[0], self._support[1])))
    # The Database Tuning heading: which database the car ran at its last start, or that its steering module isn't in it
    # yet (ford_lateral_support.database_row); a tap says more. The three rows after it are its controls
    self._database = database_row(None)
    self.database = BigButtonBP("database tuning", self._database[0], bp_icon("database"), icon_size=ROW_ICON_SIZE)
    self.database.set_click_callback(lambda: gui_app.push_widget(BigDialog(self._database[0], self._database[1])))
    # Database Tuning, firmware control in the code (bluepilot_lateral FordPrefFirmwareLateral), off by default; applies
    # at the next start. Alpha: the name is the library's
    self.firmware_lateral = BigParamControlBP("Database Tuning (Alpha)", "FordPrefFirmwareLateral",
                                              toggle_callback=lambda _: show_restart_notice("FordPrefFirmwareLateral"))
    # Update Database: the database published for this build (bluepilot/system/database_update.py), only while the car is
    # off; after a slide to confirm it runs on its own thread and its outcome opens a dialog
    self._database_update_thread: threading.Thread | None = None
    self._database_update_result: tuple[str, str] | None = None
    self.update_database = BigButtonBP(tr("update database"), "")
    self.update_database.set_click_callback(self._update_database)
    self.update_database.set_enabled(lambda: self._database_update_thread is None and ui_state.is_offroad())
    # Report Firmware Status: the steering module's part numbers to the BluePilot developers (fw_status/report.py), the
    # comma 4 twin of the comma 3X button. Fords only; the send runs on its own thread and its outcome opens a dialog.
    self._fw_report_thread: threading.Thread | None = None
    self._fw_report_result: tuple[bool, str] | None = None
    self.fw_report_btn = BigButtonBP(tr("Report Firmware Status"), tr(FW_REPORT_HINT))
    self.fw_report_btn.set_click_callback(self._report_fw_status)
    self.fw_report_btn.set_long_press_callback(
      lambda: gui_app.push_widget(SettingDescriptionDialog(tr("Report Firmware Status"), tr(FW_REPORT_DETAILS))))
    self.fw_report_btn.set_enabled(lambda: self._fw_report_thread is None)
    self.fw_report_btn.set_visible(lambda: ui_state.CP is not None and str(ui_state.CP.brand) == "ford")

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
    self.show_steer_at_limit = BigParamControlBP("Show Steering at Limit", "BPShowSteerAtLimit")
    # sunnypilot's lane change settings (lane_change_settings.py on the comma 3X): the same params, so either device
    # sets them
    self.auto_lane_change = AutoLaneChangeControl()
    self.lane_change_bsm_delay = BigParamControlBP("Auto Lane Change: Delay with Blind Spot", "AutoLaneChangeBsmDelay")
    self.lane_change_road_edge = BigParamControlBP("Block Lane Change: Road Edge Detection", "RoadEdgeLaneChangeEnabled")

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
      self.database,
      self.firmware_lateral,
      self.update_database,
      self.fw_report_btn,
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
      self.show_steer_at_limit,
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
      ("BPShowSteerAtLimit", self.show_steer_at_limit),
      ("AutoLaneChangeBsmDelay", self.lane_change_bsm_delay),
      ("RoadEdgeLaneChangeEnabled", self.lane_change_road_edge),
    )

    ui_state.add_offroad_transition_callback(self._update_toggles)

  def show_event(self):
    super().show_event()
    self._update_toggles()
    if self._fw_report_thread is None:  # back to what it sends, after a past send's "sent" / "not sent"
      self.fw_report_btn.set_value(tr(FW_REPORT_HINT))
    if self._database_update_thread is None:  # back from a past update's outcome
      self.update_database.set_value("" if ui_state.is_offroad() else "Offroad only")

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
    record = ui_state.params.get(SUPPORT_PARAM)
    self._support = support_row(record)
    self.support.set_value(self._support[0])
    self._database = database_row(record)
    self.database.set_value(self._database[0])

  def _tuning_items(self) -> tuple:
    return (self.low_speed_factor, self.high_speed_factor, self.high_speed_dampening, self.lane_change_factor_high_ang,
            self.enable_lane_positioning_ang, self.enable_lane_full_mode_ang, self.custom_path_offset_ang,
            self.lane_centering_strength_ang, self.lane_change_factor_high_curv, self.enable_human_turn_detection,
            self.custom_path_offset, self.enable_lane_positioning, self.enable_lane_full_mode, self.custom_profile,
            self.pc_blend_ratio_high_C, self.pc_blend_ratio_low_C, self.lc_pid_gain)

  def _update_database(self):
    """Confirm, then update on a thread; _update_state opens the outcome's dialog."""
    if self._database_update_thread is not None:
      return

    def run():
      self._database_update_result = database_update.update()

    def start():
      if self._database_update_thread is None:
        self._database_update_result = None
        self.update_database.set_value(tr("updating..."))
        self._database_update_thread = threading.Thread(target=run, name="bp_database_update", daemon=True)
        self._database_update_thread.start()

    gui_app.push_widget(BigConfirmationDialog(f"{tr('slide to update')}\n{tr('database')}",
                                              gui_app.texture(bp_icon("database"), 64, 64), confirm_callback=start))

  def _check_database_update_done(self):
    """On the UI thread: when the update has finished, show what happened."""
    thread = self._database_update_thread
    if thread is None or thread.is_alive():
      return
    self._database_update_thread = None
    status, message = self._database_update_result or (database_update.FAILED, "Not updated: the update stopped unexpectedly.")
    self.update_database.set_value(tr(status))
    if status == database_update.FAILED:
      gui_app.push_widget(SettingDescriptionDialog(tr("not updated"), message))
    else:
      gui_app.push_widget(BigDialog(tr(status), message))

  def _report_fw_status(self):
    """Confirm, then send on a thread; _update_state opens the outcome's dialog."""
    if self._fw_report_thread is not None:
      return

    def run():
      self._fw_report_result = fw_status_report.report_now()

    def start():
      if self._fw_report_thread is None:
        self._fw_report_result = None
        self.fw_report_btn.set_value(tr("sending..."))
        self._fw_report_thread = threading.Thread(target=run, name="bp_fw_status_report", daemon=True)
        self._fw_report_thread.start()

    # What's sent opens on a long press (FW_REPORT_DETAILS); the slider only has room for a short phrase.
    gui_app.push_widget(BigConfirmationDialog(f"{tr('slide to send')}\n{tr('firmware status')}",
                                              gui_app.texture(FW_REPORT_ICON, 64, 64), confirm_callback=start))

  def _check_fw_report_done(self):
    """On the UI thread: when the send has finished, show what happened."""
    thread = self._fw_report_thread
    if thread is None or thread.is_alive():
      return
    self._fw_report_thread = None
    ok, message = self._fw_report_result or (False, "Not sent: the report stopped unexpectedly.")
    self.fw_report_btn.set_value(tr("sent") if ok else tr("not sent"))
    if ok:
      gui_app.push_widget(BigDialog(tr("sent"), tr("thank you!")))
    else:
      gui_app.push_widget(SettingDescriptionDialog(tr("not sent"), message))

  def _update_state(self):
    super()._update_state()
    self._check_fw_report_done()
    self._check_database_update_done()
