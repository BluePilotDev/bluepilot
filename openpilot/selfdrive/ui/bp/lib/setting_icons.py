"""The icon each BluePilot setting shows, by its param, so a setting has the same glyph on both devices.

The comma 3X's BluePilot menu (bp/layouts/settings/bluepilot.py) sets these on its rows; the comma four's toggles,
selectors and steppers (bp/mici/widgets/button_bp.py, floatbutton.py) look theirs up here. Settings with no icon
on the 3X (the lower right display, the onroad fade, the eGPU badge, the JetLink phone charge, BP view's rows) have one
picked to match.
"""

from openpilot.selfdrive.ui.bp.lib.bp_icon import bp_icon

ROW_ICON_SIZE = 64  # px on a comma four row

_BP = {
  # Vehicle
  "FordPrefSteerAngleCurvature": "yaw",
  "BPCarGps": "gps",
  "BPCabinBrightness": "brightness",
  "BPDcChargeMode": "ev_battery",
  "vbatt_pause_charging": "battery_12v",
  # BlueCruise
  "send_hands_free_cluster_msg": "cluster",
  "BPLaneChangeCluster": "lane_change",
  "BPLaneChangeBlinkerHold": "turn",
  "BPLaneChangeOnTap": "blindspot",
  "BPLaneNudge": "blindspot",  # Move Over for Trucks, as on the comma 3X
  "BPShowLaneShift": "lane_offset",
  # Audio
  "BPUseCustomSounds": "speaker",
  "BPCustSoundsSelection": "sound",
  # Visuals
  "mici_complication": "gauge",
  "BPComplicationEngagedOnly": "gauge",
  "FordPrefCanFdRadarLeads": "radar",
  "BPShowRadarTracks": "radar",
  "RainbowMode": "rainbow",
  "BPThemePack": "theme",
  "BPThemeAutoSeasonal": "seasonal",
  "mici_hide_onroad_fade": "minimal_view",
  "BPHideOnroadBorder": "border",
  "BPShowConfidenceBall": "ball",
  "BPShowMadsBeam": "beam",
  "BPHideCameraView": "minimal_view",
  "BPRainbowLines": "rainbow",
  "ShowBlindspotOverlay": "blindspot",
  "ShowBrakeStatus": "brake",
  "BPAnimateSteeringWheel": "animate_wheel",
  "BPShowWheelHand": "animate_wheel",
  "BPSteeringWheelIconStyle": "wheel_style",
  "FordPrefHybridPowerFlow": "power_flow",
  "FordPrefHybridPowerFlowAlternate": "gauge",
  "BPEgpuBadge": "big_model",
  "BPEgpuBadgeStyle": "big_model",
  "BPEgpuBadgeBar": "big_model",
  # Longitudinal
  "disable_BP_long_UI": "bypass",
  "disable_downhill_comp_UI": "downhill_off",
  "BPLongRegenBlend": "power_flow",
  # Lateral
  "FordPrefLateralControl": "control_choice",
  "FordPrefFirmwareLateral": "database",
  "FordLowSpeedFactor_ang": "speed_low",
  "FordHighSpeedFactor_ang": "speed_high",
  "FordHighSpeedDampening_ang": "gentle_curve",
  "lane_change_factor_high_ang": "lane_change",
  "enable_lane_positioning_ang": "lane_position",
  "enable_lane_full_mode_ang": "lanefull",
  "custom_path_offset_ang": "lane_offset",
  "lane_centering_strength_ang": "lane_strength",
  "disable_BP_lat_UI": "wheel_off",
  "BlinkerPauseLaneChange": "lc_pause",
  "BlinkerMinLateralControlSpeed": "lc_min_speed",
  "BpShowLateralControl": "wheel_mode",
  "BPShowSteerAtLimit": "steering_support",
  "AutoLaneChangeTimer": "lane_change",
  "AutoLaneChangeBsmDelay": "blindspot",
  "RoadEdgeLaneChangeEnabled": "road_motion",
  "lane_change_factor_high_curv": "lane_change",
  "custom_path_offset_curv": "lane_offset",
  "enable_human_turn_detection_curv": "turn",
  "enable_lane_positioning_curv": "lane_position",
  "enable_lane_full_mode_curv": "lanefull",
  "custom_profile_curv": "sliders",
  "pc_blend_ratio_high_C_UI_curv": "blend_high",
  "pc_blend_ratio_low_C_UI_curv": "blend_low",
  "LC_PID_gain_UI_curv": "pid",
  # Companion's BP view (the 3X puts these under a "BP view" header with the brightness icon)
  "BPViewKeepScreen": "companion",
  "BPViewScreenOff": "brightness",
  "BPViewHideStatus": "minimal_view",
  "BPViewMeteredWifi": "link_wifi",
  # System
  "BPUIDebugLog": "debug",
  "JetlinkChargePhone": "ev_battery",
}

# openpilot's own glyphs (selfdrive/assets/icons), as the 3X uses for the first two
_STOCK = {
  "BPShowBatteryTemp": "icons/warning.png",
  "BPShowLiveDelayIndicator": "icons/warning.png",
  "BPDMStylingChoice": "icons/monitoring.png",
  "BPViewWarningsOnly": "icons/warning.png",
}

PARAM_ICONS: dict[str, str] = {**{param: bp_icon(name) for param, name in _BP.items()}, **_STOCK}


def param_icon(param: str | None) -> str | None:
  """The icon path (for gui_app.texture) of the setting stored in this param, or None."""
  return PARAM_ICONS.get(param) if param else None
