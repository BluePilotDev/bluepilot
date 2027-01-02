"""Companion's device settings, generated from sunnylink's settings schema and the params metadata.

The categories are every panel of sunnylink's schema, in its order (the ones sunnylink keeps on the comma, such as
Models, included), plus the connected brand's vehicle settings. Each keeps sunnylink's sections, sub-panels (with
their trigger) and items. An item's control comes from its widget and its param's type in ``params_keys.h``; its
enablement is sunnylink's rules, evaluated here on the comma against the same capabilities sunnylink reads
(``generate_capabilities``).

BluePilot's Companion preferences that the schema doesn't list for this comma (BP_ITEMS) are folded into the panel
and section they belong to. A few schema items gain the dependency BluePilot's own UI applies (EXTRA_RULES).

Every other user setting the comma has goes into More settings (companion_params): the params flagged BACKUP, and
the persistent params an on-device settings panel binds to a control, that the code still reads. Their control
comes from the param type and their label from the device panel that shows them. Secrets, retired keys, caches and
development-only params (outside a development build) are left out.

A write is accepted only for an item of the catalog built at that moment, after its rules pass again and the value
fits its type, options or range. Handles are derived from the param key, so they stay the same across builds.
"""
from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from typing import Any

from bluepilot.backend.setting_help import HELP
from bluepilot.backend import companion_params
from openpilot.common.swaglog import cloudlog

REVISION = 2
THREE_X = "comma tizi"
FOUR = "comma mici"
PARKED_REASON = "Park the comma before changing this setting."
ENGAGED_REASON = "Disengage before changing this setting."
CAR_UNKNOWN_REASON = "Start the vehicle once so the comma can read what it supports."
READ_ONLY_REASON = "Change this setting on the comma."
NO_RANGE_REASON = "The comma lists no safe range for this driving value. Change it on the comma."
UNAVAILABLE = "Setting unavailable on this comma"
INT32 = 2 ** 31
HANDLE_LIMIT = 2 ** 24
NAMED_WIRE = 1 << 30
MAX_NAMED_VALUE = 128
MAX_TEXT_BYTES = 400  # what a text write carries in one Bluetooth command
MAX_SHOWN_TEXT = 4096  # longer values are shown cut, read only
MAX_SHOWN_JSON = 240

VEHICLE_PANEL = "vehicle"
VEHICLE_ORDER = 8
MORE_PANEL = "more"
MORE_ORDER = 1000
DEVICE_TYPES = {THREE_X: "tizi", FOUR: "mici"}
DEVICE_NAMES = {"mici": "comma four", "tizi": "comma 3X", "tici": "comma three"}
# Capability fields fixed for this comma and build: an item whose visibility fails on one of these isn't listed.
STATIC_FIELDS = {"device_type", "is_development", "is_sp_release", "is_release"}
# Settings that change how the car is controlled. Companion marks them.
DRIVING_PANELS = {"steering", "cruise", "models"}
DRIVING_VEHICLE_SECTIONS = {"", "Vehicle", "BlueCruise Emulation", "Lateral Tuning", "Longitudinal Tuning"}
DRIVING_KEYS = {"OpenpilotEnabledToggle", "AlphaLongitudinalEnabled", "JoystickDebugMode", "LateralManeuverMode",
                "LongitudinalManeuverMode"}
# While driving, Companion may change a display setting, or a driving setting listed in LIVE_DRIVING_KEYS: each one's
# reader takes a new value while the car drives (selfdrived's params thread, an update_params/read_params/get_params
# call in the control loop, modeld every 60 frames, or the lateral library's per-frame ParamStore; checked 2026-12-10).
# A driving setting read only when the car starts would do nothing until the next drive, so it stays parked-only.
LIVE_DRIVING_KEYS = {
  # selfdrived and the sunnypilot control helpers
  "LongitudinalPersonality", "IsLdwEnabled", "SmartCruiseControlMap", "SmartCruiseControlVision", "SpeedLimitMode",
  "SpeedLimitOffsetType", "SpeedLimitPolicy", "SpeedLimitValueOffset", "LagdToggle", "LagdToggleDelay",
  "LaneTurnDesire", "LaneTurnValue", "AutoLaneChangeBsmDelay", "AutoLaneChangeTimer", "BlinkerLateralReengageDelay",
  "BlinkerMinLateralControlSpeed", "BlinkerPauseLateralControl", "RoadEdgeLaneChangeEnabled", "GreenLightAlert",
  "LeadDepartAlert",
  # modeld
  "Blendful", "CameraOffset", "PlanplusControl",
  # BluePilot
  "BPLaneChangeBlinkerHold", "BPLaneChangeOnTap", "BlinkerPauseLaneChange", "BPCarGps", "send_hands_free_cluster_msg", "vbatt_pause_charging",
  "disable_downhill_comp_UI",
  # the lateral library's per-frame tuning (opendbc bluepilot_lateral/params/manifest.py)
  "enable_human_turn_detection_curv", "enable_lane_positioning_curv", "enable_lane_full_mode_curv",
  "enable_lane_positioning_ang", "enable_lane_full_mode_ang", "custom_profile_curv", "lane_change_factor_high_curv",
  "pc_blend_ratio_high_C_UI_curv", "pc_blend_ratio_low_C_UI_curv", "custom_path_offset_curv", "LC_PID_gain_UI_curv",
  "FordLowSpeedFactor_ang", "FordHighSpeedFactor_ang", "FordHighSpeedDampening_ang", "lane_change_factor_high_ang",
  "custom_path_offset_ang", "lane_centering_strength_ang",
}
# Never changed while driving, whatever the schema says: a switch to another controller mid-drive
# (disable_BP_long_UI, FordPrefLateralControl), driver monitoring, settings MADS reads only at start, the comma's own
# power, boot, network, service and account settings, and Force Offroad Mode.
PARKED_ONLY_KEYS = {
  "disable_BP_long_UI", "FordPrefLateralControl", "AlwaysOnDM", "DisengageOnAccelerator", "IsMetric", "OffroadMode",
  "DeviceBootMode", "MaxTimeOffroad", "OnroadUploads", "DisablePowerDown", "SshEnabled", "GithubUsername",
  "EnableCopyparty", "EnableGithubRunner", "SunnylinkEnabled", "EnableSunnylinkUploader", "BPUseKonik", "GsmApn",
  "GsmMetered", "GsmRoaming", "NetworkMetered", "WifiFavoriteSSID", "CarPlatformBundle", "ModelManager_Favs",
}
# Never changed from a remote access session (bluetooth/session.py), even where the comma's Companion page allows
# settings from afar: each lets someone else onto the comma, and its SSH port answers on the tailnet.
REMOTE_REFUSED_KEYS = {"SshEnabled", "GithubUsername", "EnableCopyparty", "EnableGithubRunner"}
# Changed while driving only after the driver confirms it in Companion (the live link's confirmed write, op 8): every
# driving setting above (steering and its tuning, cruise and speed limits, lane changes, disengagement), every setting
# the catalog marks as driving, and the display settings that decide whether the driver sees or hears an alert.
# Companion reads this from each setting's "confirm" flag; the comma refuses an unconfirmed write.
CONFIRM_KEYS = LIVE_DRIVING_KEYS | {
  "QuietMode", "OnroadScreenOffTimer", "OnroadScreenOffBrightness", "ScreenSaverEnabled", "ScreenSaverTimeout",
  "InteractivityTimeout", "BPViewScreenOff", "BPViewHideStatus", "BPViewWarningsOnly",
}
CONFIRM_REASON = "Confirm this change in Companion first: it changes how the car drives. Update Companion if it did not ask."
# Panels of developer tools and raw params: only a LIVE_DRIVING_KEYS entry in them is changed while driving.
PARKED_ONLY_PANELS = {"developer", "more"}
ONROAD_KINDS = {"toggle", "choice", "buttons", "number"}
LOCAL_CAPABILITY_LABELS = {
  "bp_battery": "battery data from this vehicle",
  "bp_power_flow": "power flow data from this vehicle",
  "bp_cluster": "the BlueCruise cluster display on this vehicle",
  "bp_blinker_hold": "a blinker hold on this vehicle",
  "bp_regen": "regen on this vehicle",
  "bp_canfd_radar": "the CAN FD front radar on this vehicle",
}

# What stops a setting from changing now, as Companion groups it: "parked" (park the comma first), "support" (this car,
# comma or build can't use it), "setting" (another setting must change first; "needs" names it) and "readOnly".
BLOCK_PARKED, BLOCK_SUPPORT, BLOCK_SETTING, BLOCK_READ_ONLY = "parked", "support", "setting", "readOnly"
# Choices whose values count time, in seconds per value: sunnylink's labels for them round or repeat ("1 m" for 70 s).
DURATION_KEYS = {"InteractivityTimeout": 1, "ScreenSaverTimeout": 1, "OnroadScreenOffTimer": 1, "MaxTimeOffroad": 60}
MAX_SHOWN_VALUE = 48  # a parked-only setting's shown value on the live link

C3X_ONLY = {"type": "not", "condition": {"type": "capability", "field": "device_type", "equals": "mici"}}
C4_ONLY = {"type": "capability", "field": "device_type", "equals": "mici"}
OFFROAD = {"type": "offroad_only"}


def _param(key, equals=True):
  return {"type": "param", "key": key, "equals": equals}


def _capability(name, equals=True):
  return {"type": "capability", "field": name, "equals": equals}


# Dependencies BluePilot's on-device settings apply that the schema item doesn't carry.
POWER_FLOW = [_capability("bp_power_flow"), _param("FordPrefHybridPowerFlow")]
EXTRA_RULES: dict[str, list[dict]] = {
  "BPShowMadsBeam": [_param("BPShowConfidenceBall")],
  "FordPrefRadarOverlayStyle": [_param("FordPrefShowRadarLeadOverlay")],
  "FordPrefHybridBatteryStatus": [_capability("bp_battery")],
  "FordPrefHybridPowerFlow": [_capability("bp_power_flow")],
  "send_hands_free_cluster_msg": [_capability("bp_cluster")],
  "BPLaneChangeCluster": [_capability("bp_cluster")],
  "BPLaneChangeBlinkerHold": [_capability("bp_blinker_hold")],
  "BPLaneChangeOnTap": [_capability("bp_blinker_hold")],
  "BPLaneNudge": [_capability("bp_canfd_radar")],
  "BPShowLaneShift": [_capability("bp_canfd_radar")],
  "BPLongRegenBlend": [_capability("bp_regen")],
  "FordPrefCanFdRadarLeads": [_capability("bp_canfd_radar")],
  "FordPrefHybridDriveGaugeSize": POWER_FLOW,
  "FordPrefGaugeStyle": POWER_FLOW,
  "FordPrefHybridPowerFlowAlternate": POWER_FLOW,
  "TrueVEgoUI": [_param("HideVEgoUI", False)],
}
# Old values the device UI still reads as another choice.
VALUE_ALIASES: dict[str, dict[Any, Any]] = {
  "BPDrivingScene": {2: 1},
  "FordPrefHybridDriveGaugeSize": {3: 2},
}


def _bp(key, widget, title, description, *, details=None, options=None, enablement=(), visibility=()):
  item: dict[str, Any] = {"key": key, "widget": widget, "title": title, "description": description}
  if details:
    item["details"] = details
  if options is not None:
    item["options"] = [{"value": value, "label": label} for value, label in options]
  if enablement:
    item["enablement"] = list(enablement)
  if visibility:
    item["visibility"] = list(visibility)
  return item


MINIMAL = _param("BPHideCameraView")
RENDERED = {"type": "param_compare", "key": "BPDrivingScene", "op": ">=", "value": 1}
WHEEL_STYLES = ((0, "Comma four"), (1, "Comma 3X"))

# BluePilot's Companion preferences, in sunnylink's item format, by the panel and section they belong to. Each is
# listed only where the generated catalog doesn't already hold its param (on a Ford most come from vehicle_settings).
BP_ITEMS: tuple[tuple[str, str, str, tuple[dict, ...]], ...] = (
  ("visuals", "bp_road", "Road display", (
    _bp("BPHideOnroadBorder", "toggle", "Hide on-road border", "Hide the status border around the driving view."),
    _bp("BPRainbowLines", "toggle", "Rainbow lane lines", "Use rainbow colors for the lane display."),
    _bp("BPLaneChangeAnimation", "toggle", "Lane-change highlight", "Animate the lane you are moving into.",
        visibility=[C3X_ONLY]),
    _bp("BPHideCameraView", "toggle", "Minimal driving view",
        "Show the rendered driving interface in place of the camera background."),
    _bp("mici_hide_onroad_fade", "toggle", "Hide on-road fade", "Turn off the fade at the edges of the driving view.",
        visibility=[C4_ONLY]),
    _bp("BPDisableLaneLineStatusColor", "toggle", "Plain lane lines", "Don't color lane-line overlays by their status.",
        visibility=[C3X_ONLY]),
  )),
  ("visuals", "bp_indicators", "On-screen indicators", (
    _bp("BPShowConfidenceBall", "toggle", "Confidence indicator", "Show the confidence ball on the driving view."),
    _bp("BPShowMadsBeam", "toggle", "Steering-only beam",
        "Draw a colored beam in the confidence indicator during steering-only assist."),
    _bp("ShowBlindspotOverlay", "toggle", "Blindspot overlay", "Show the vehicle's reported blindspot on the driving display."),
    _bp("ShowBrakeStatus", "toggle", "Brake status", "Show when the brake lights are on."),
    _bp("BPParkSensors", "toggle", "Parking sensor overlay", "Show nearby obstacles reported by the parking sensors.",
        visibility=[C3X_ONLY]),
    _bp("mici_complication", "multiple_button", "Lower-right readout",
        "Choose which driving statistic appears in the lower-right corner.",
        options=((0, "Off"), (1, "Lead car speed"), (2, "Speed"), (3, "Lead car distance"), (4, "Time to lead car"),
                 (5, "Set speed")),
        visibility=[C4_ONLY]),
    _bp("BPComplicationEngagedOnly", "toggle", "Lower-right readout only when engaged",
        "Hide the lower-right readout while openpilot is disengaged.", visibility=[C4_ONLY],
        enablement=[{"type": "not", "condition": _param("mici_complication", 0)}]),
    _bp("BpShowLateralControl", "toggle", "Steering mode readout", "Show which lateral control mode is in use."),
    _bp("BPShowSteerAtLimit", "toggle", "Steering at limit note",
        "Show a silent note when the steering module is at its limit in a curve the car still makes."),
  )),
  ("visuals", "bp_theme", "Theme", (
    _bp("BPThemeAutoSeasonal", "toggle", "Automatic seasonal theme", "Apply seasonal colors during supported holiday weeks."),
    _bp("BPThemePack", "option", "Theme", "Choose a built-in theme or a pack installed on the comma.", options=()),
    _bp("CustomModelPathColor", "option", "Model path color", "Choose a preset or set a custom road path color.", options=()),
  )),
  ("visuals", "bp_wheel", "Steering wheel icon", (
    _bp("BPAnimateSteeringWheel", "toggle", "Animate the wheel", "Rotate the icon with steering input."),
    _bp("BPSteeringWheelIconStyle", "multiple_button", "Wheel icon style", "Choose the wheel artwork used by the driving view.",
        options=WHEEL_STYLES),
    _bp("BPDMStylingChoice", "multiple_button", "Driver monitoring icon", "Choose the icon artwork.", options=WHEEL_STYLES),
  )),
  ("visuals", "bp_scene", "Rendered scene", (
    _bp("BPDrivingScene", "multiple_button", "Scene style", "Choose the plain view or rendered world.",
        options=((0, "Plain"), (1, "Rendered")), enablement=[MINIMAL], visibility=[C3X_ONLY]),
    _bp("BPSceneRoadMotion", "toggle", "Road motion", "Animate the road when moving.",
        enablement=[MINIMAL, RENDERED], visibility=[C3X_ONLY]),
    _bp("BPSceneDashedLines", "toggle", "Dashed lane lines", "Draw dashed lines beside your lane.",
        enablement=[MINIMAL, RENDERED], visibility=[C3X_ONLY]),
    _bp("BPSceneLeadVehicle", "toggle", "Lead vehicle in scene", "Draw the detected lead vehicle.",
        enablement=[MINIMAL, RENDERED], visibility=[C3X_ONLY]),
    _bp("BPSceneScenery", "toggle", "Scenery", "Add grass, hills, trees, and sky.",
        enablement=[MINIMAL, RENDERED], visibility=[C3X_ONLY]),
    _bp("BPSceneSky", "multiple_button", "Sky", "Choose the lighting for the rendered landscape.",
        options=((0, "Automatic"), (1, "Day"), (2, "Dusk"), (3, "Night")),
        enablement=[MINIMAL, RENDERED, _param("BPSceneScenery")], visibility=[C3X_ONLY]),
    _bp("BPSceneGround", "toggle", "Grass and shoulder", "Add a gravel shoulder and grass without scenery.",
        enablement=[MINIMAL, RENDERED, _param("BPSceneScenery", False)], visibility=[C3X_ONLY]),
    _bp("BPSceneMapRoads", "toggle", "Show side roads", "Draw side roads when downloaded map data is available.",
        enablement=[MINIMAL, RENDERED], visibility=[C3X_ONLY]),
  )),
  ("visuals", "bp_radar", "Radar lead", (
    _bp("BPShowRadarTracks", "toggle", "Show radar tracks",
        "Mark additional radar returns with rings on the comma. These may include roadside objects."),
    _bp("FordPrefShowRadarLeadOverlay", "toggle", "Radar lead overlay",
        "Show lead vehicle information with Ford stock cruise control.", visibility=[C3X_ONLY]),
    _bp("FordPrefRadarOverlaySize", "multiple_button", "Radar overlay size", "Set the size of the radar lead indicator.",
        options=((0, "Small"), (1, "Medium"), (2, "Large")), visibility=[C3X_ONLY]),
    _bp("FordPrefRadarOverlayStyle", "multiple_button", "Radar overlay style",
        "Show lead information in boxes or beside the lead marker.", options=((0, "Boxes"), (1, "Tag")), visibility=[C3X_ONLY]),
  )),
  ("visuals", "bp_hybrid", "Hybrid and EV", (
    _bp("FordPrefHybridBatteryStatus", "toggle", "Battery status", "Show charge level, voltage, and current.",
        visibility=[C3X_ONLY]),
    _bp("FordPrefHybridPowerFlow", "toggle", "Power flow", "Show throttle demand and regenerative braking."),
    _bp("FordPrefHybridDriveGaugeSize", "multiple_button", "Gauge size", "Choose the size of the battery and power flow gauges.",
        options=((1, "Small"), (2, "Large")), visibility=[C3X_ONLY]),
    _bp("FordPrefGaugeStyle", "multiple_button", "Gauge style", "Choose the power flow gauge artwork on the comma 3X.",
        options=((0, "Flat"), (1, "Arched")), visibility=[C3X_ONLY]),
    _bp("FordPrefHybridPowerFlowAlternate", "toggle", "Round power flow gauge",
        "Use the round power flow gauge artwork on the comma four.", visibility=[C4_ONLY]),
  )),
  ("visuals", "bp_accelerator", "Accelerator", (
    _bp("BPEgpuBadge", "multiple_button", "External GPU badge", "Choose when the accelerator badge appears.",
        options=((0, "Off"), (1, "Always"), (2, "Warnings"))),
    _bp("BPEgpuBadgeStyle", "multiple_button", "External GPU badge style",
        "The colored badge, or the eGPU icon with the GPU's power draw, load and temperature.",
        options=((0, "Badge"), (1, "Icon")), enablement=[{"type": "not", "condition": _param("BPEgpuBadge", 0)}]),
    _bp("BPEgpuBadgeBar", "toggle", "GPU heat bar", "Show thermal headroom on the external GPU badge.",
        enablement=[{"type": "not", "condition": _param("BPEgpuBadge", 0)}, _param("BPEgpuBadgeStyle", 0)]),
  )),
  ("device", "bp_audio", "Audio", (
    _bp("BPUseCustomSounds", "toggle", "Custom engage and disengage sounds",
        "Use a selected sound pack. Changes take effect after device restart."),
    _bp("BPCustSoundsSelection", "multiple_button", "Engage and disengage sound",
        "Choose the paired sound effects. Changes take effect after device restart.",
        options=((0, "Comma four"), (1, "Comma 3X"), (2, "Tesla")), enablement=[_param("BPUseCustomSounds")]),
  )),
  # The comma's own screen while BP view shows the drive on the phone (openpilot/selfdrive/ui/bp/lib/bpview_screen.py)
  ("display", "bp_view", "BP view", (
    _bp("BPViewKeepScreen", "toggle", "Keep the comma screen",
        "The comma keeps its normal onroad view while the app shows the drive, so the app is a second screen. The " +
        "comma screen settings below apply only with this off."),
    _bp("BPViewScreenOff", "toggle", "Comma screen off",
        "The screen goes dark while the app shows the drive. Alerts light it. The normal view returns when the app " +
        "is hidden, including during picture in picture.", enablement=[_param("BPViewKeepScreen", False)]),
    _bp("BPViewHideStatus", "toggle", "Hide driver monitor and status",
        "Hides the driver icon and assist status during BP View. Driver monitoring stays on.",
        details="The comma 3X hides the colored border. The comma four hides the round confidence indicator. " +
                "Driver monitoring alerts still appear on the comma.", enablement=[_param("BPViewKeepScreen", False)]),
    _bp("BPViewWarningsOnly", "toggle", "Warnings and critical alerts only",
        "The comma's screen leaves out info alerts while BP view shows the drive; BP view still shows them. Driver " +
        "monitoring alerts always show on the comma.", enablement=[_param("BPViewKeepScreen", False)]),
    # What BP view shows that the comma four's own screen never draws: on the 3X these are its screen's settings, listed
    # with them (sunnylink's StandstillTimer and DevUIInfo, BPParkSensors above), and BP view follows them there
    _bp("StandstillTimer", "toggle", "Standstill timer in BP view",
        "BP view shows how long the car has been stopped. The comma four's own screen has no standstill timer.",
        visibility=[C4_ONLY]),
    _bp("BPParkSensors", "toggle", "Parking sensors in BP view",
        "BP view shows nearby obstacles the parking sensors report, while reversing or slow. The comma four's own " +
        "screen has no parking sensor overlay.", visibility=[C4_ONLY]),
    _bp("DevUIInfo", "multiple_button", "Developer readouts in BP view",
        "BP view shows the steering controller's readouts. The comma four's own screen has no developer UI.",
        options=((0, "Off"), (1, "On")), visibility=[C4_ONLY]),
    # bluepilot/system/bluetooth/bpview_metered.py
    _bp("BPViewMeteredWifi", "toggle", "Metered Wi-Fi during BP view",
        "While a drive has BP view streaming, the comma marks the Wi-Fi it is on metered: video uploads and updates " +
        "wait, and drive logs still upload. After the drive it puts the Wi-Fi back as it was. A phone hotspot saved " +
        "from Companion is always metered."),
  )),
)


def handle_for(key: str) -> int:
  """The item's wire handle: 24 bits of the param key's SHA-256, the same on every build."""
  return int.from_bytes(hashlib.sha256(key.encode()).digest()[:3], "big")


def option_wire(value: Any) -> int:
  """An option's wire value: a bool or int as itself, anything else (a string or float) from its JSON text, so a
  pending write keeps its meaning when the comma's option list changes (a theme pack installed)."""
  if isinstance(value, bool):
    return int(value)
  if isinstance(value, int) and -NAMED_WIRE < value < NAMED_WIRE:
    return value
  text = json.dumps(value, separators=(",", ":"))
  return NAMED_WIRE | int.from_bytes(hashlib.sha256(text.encode()).digest()[:3], "big")


def _decimals(step: float) -> int:
  text = f"{step:.10f}".rstrip("0")
  return len(text.split(".")[1]) if "." in text else 0


# Rule evaluation (sunnylink's rule language: settings_ui_src/_schemas/rule.schema.json)

@dataclass
class Context:
  params: Any
  capabilities: dict
  offroad: bool
  car_seen: bool
  types: dict[str, Any] = field(default_factory=dict)
  titles: dict[str, str] = field(default_factory=dict)
  labels: dict[str, dict] = field(default_factory=dict)
  values: dict[str, Any] = field(default_factory=dict)
  listed: set[str] = field(default_factory=set)  # the keys the catalog lists, so a reason can name the one to change

  def value(self, key):
    if key not in self.values:
      self.values[key] = read_param(self.params, key, self.types)
    return self.values[key]

  def title(self, key):
    return self.titles.get(key, key)

  def label(self, key, value):
    if isinstance(value, bool) and key not in self.labels:
      return "on" if value else "off"
    return self.labels.get(key, {}).get(json.dumps(value), str(value))


def _equal(left, right):
  """sunnylink compares a param's decoded value: True equals 1 for an int param read as a toggle."""
  if isinstance(left, bool) or isinstance(right, bool):
    return isinstance(left, (bool, int, float)) and isinstance(right, (bool, int, float)) and bool(left) == bool(right)
  return left == right


def passes(rule: dict, ctx: Context) -> bool:
  kind = rule.get("type")
  if kind == "offroad_only":
    return ctx.offroad
  if kind == "not_engaged":
    # Companion writes only while parked: engagement needs the car started, so offroad is the stricter test.
    return ctx.offroad
  if kind == "capability":
    return _equal(ctx.capabilities.get(rule["field"]), rule["equals"])
  if kind == "param":
    return _equal(ctx.value(rule["key"]), rule["equals"])
  if kind == "param_compare":
    value = ctx.value(rule["key"])
    if isinstance(value, bool) or not isinstance(value, (int, float)):
      return False
    op, target = rule["op"], rule["value"]
    return {">": value > target, "<": value < target, ">=": value >= target, "<=": value <= target}.get(op, False)
  if kind == "not":
    return not passes(rule["condition"], ctx)
  if kind == "any":
    return any(passes(child, ctx) for child in rule["conditions"])
  if kind == "all":
    return all(passes(child, ctx) for child in rule["conditions"])
  return False  # an unknown rule type never passes


def _start_gated(rule: dict) -> bool:
  """A rule that holds a setting to parked (offroad_only, not_engaged), anywhere in it."""
  kind = rule.get("type")
  if kind in ("offroad_only", "not_engaged"):
    return True
  if kind == "not":
    return _start_gated(rule["condition"])
  if kind in ("any", "all"):
    return any(_start_gated(child) for child in rule["conditions"])
  return False


def is_dependency(rule: dict) -> bool:
  """True for a rule that reads only other settings: a restore may write the value while it fails."""
  kind = rule.get("type")
  if kind in ("param", "param_compare"):
    return True
  if kind == "not":
    return is_dependency(rule["condition"])
  if kind in ("any", "all"):
    return all(is_dependency(child) for child in rule["conditions"])
  return False


def _static(rule: dict) -> bool:
  kind = rule.get("type")
  if kind == "capability":
    return rule["field"] in STATIC_FIELDS
  if kind == "not":
    return _static(rule["condition"])
  if kind in ("any", "all"):
    return all(_static(child) for child in rule["conditions"])
  return False


def _capability_label(name):
  from openpilot.sunnypilot.sunnylink.capabilities import CAPABILITY_LABELS
  return LOCAL_CAPABILITY_LABELS.get(name) or CAPABILITY_LABELS.get(name, name.replace("_", " "))


def _brand(value):
  return str(value).upper() if len(str(value)) <= 3 else str(value).capitalize()


def _car_field(rule, ctx):
  from openpilot.sunnypilot.sunnylink.capabilities import CAR_CAPABILITY_FIELDS
  return not ctx.car_seen and rule["field"] in CAR_CAPABILITY_FIELDS


def _number(value):
  return f"{value:g}" if isinstance(value, float) else str(value)


def failure_reason(rule: dict, ctx: Context) -> str:
  """Why a failing rule fails, in the words Companion shows."""
  kind = rule.get("type")
  if kind == "offroad_only":
    return PARKED_REASON
  if kind == "not_engaged":
    return ENGAGED_REASON
  if kind == "capability":
    if _car_field(rule, ctx):
      return CAR_UNKNOWN_REASON
    name, equals = rule["field"], rule["equals"]
    if name == "brand":
      return f"Only for {_brand(equals)} vehicles."
    if name == "device_type":
      return f"Only on the {DEVICE_NAMES.get(equals, equals)}."
    if equals is True:
      return f"Requires {_capability_label(name)}."
    if equals is False:
      return f"Unavailable with {_capability_label(name)}."
    return f"Requires {_capability_label(name)}: {equals}."
  if kind == "param":
    key, equals = rule["key"], rule["equals"]
    if equals is True:
      return f"Turn on {ctx.title(key)} first."
    if equals is False:
      return f"Turn off {ctx.title(key)} first."
    return f"Set {ctx.title(key)} to {ctx.label(key, equals)} first."
  if kind == "param_compare":
    key, target = rule["key"], _number(rule["value"])
    phrase = {">": f"above {target}", "<": f"below {target}", ">=": f"to {target} or more", "<=": f"to {target} or less"}
    if (rule["op"], rule["value"]) == (">=", 1) and key in ctx.labels:
      return f"Set {ctx.title(key)} to {ctx.label(key, 1)} first."
    return f"Set {ctx.title(key)} {phrase.get(rule['op'], target)} first."
  if kind == "not":
    return _success_reason(rule["condition"], ctx)
  if kind == "any":
    children = rule["conditions"]
    if all(child.get("type") == "capability" and child.get("equals") is True for child in children):
      if any(_car_field(child, ctx) for child in children):
        return CAR_UNKNOWN_REASON
      return f"Requires {' or '.join(_capability_label(child['field']) for child in children)}."
    return failure_reason(children[0], ctx)
  if kind == "all":
    return next((failure_reason(child, ctx) for child in rule["conditions"] if not passes(child, ctx)), UNAVAILABLE + ".")
  return UNAVAILABLE + "."


def _success_reason(rule: dict, ctx: Context) -> str:
  """Why a rule that passes makes the setting unavailable (it sits under a not)."""
  kind = rule.get("type")
  if kind == "capability":
    if _car_field(rule, ctx):
      return CAR_UNKNOWN_REASON
    name, equals = rule["field"], rule["equals"]
    if name == "brand":
      return f"Unavailable on {_brand(equals)} vehicles."
    if name == "device_type":
      return f"Unavailable on the {DEVICE_NAMES.get(equals, equals)}."
    if equals is False:
      return f"Requires {_capability_label(name)}."
    return f"Unavailable with {_capability_label(name)}."
  if kind == "param":
    return f"Unavailable while {ctx.title(rule['key'])} is {ctx.label(rule['key'], rule['equals'])}."
  if kind == "param_compare":
    return f"Unavailable while {ctx.title(rule['key'])} is {rule['op']} {_number(rule['value'])}."
  if kind == "not":
    return failure_reason(rule["condition"], ctx)
  if kind == "any":
    return next((_success_reason(child, ctx) for child in rule["conditions"] if passes(child, ctx)), UNAVAILABLE + ".")
  if kind == "all":
    return _success_reason(rule["conditions"][0], ctx)
  if kind == "offroad_only":
    return "Unavailable while parked."
  return UNAVAILABLE + "."


def failure_block(rule: dict, ctx: Context) -> tuple[str, str | None]:
  """The kind of a failing rule (BLOCK_*) and the setting to change first, if it is another setting. Follows
  failure_reason's choice of rule, so the kind matches the reason shown."""
  kind = rule.get("type")
  if kind in ("offroad_only", "not_engaged"):
    return BLOCK_PARKED, None
  if kind in ("param", "param_compare"):
    return BLOCK_SETTING, rule["key"]
  if kind == "not":
    return _success_block(rule["condition"], ctx)
  if kind == "any":
    children = rule["conditions"]
    if all(child.get("type") == "capability" and child.get("equals") is True for child in children):
      return BLOCK_SUPPORT, None
    return failure_block(children[0], ctx)
  if kind == "all":
    return next((failure_block(child, ctx) for child in rule["conditions"] if not passes(child, ctx)), (BLOCK_SUPPORT, None))
  return BLOCK_SUPPORT, None


def _success_block(rule: dict, ctx: Context) -> tuple[str, str | None]:
  kind = rule.get("type")
  if kind in ("param", "param_compare"):
    return BLOCK_SETTING, rule["key"]
  if kind == "not":
    return failure_block(rule["condition"], ctx)
  if kind == "any":
    return next((_success_block(child, ctx) for child in rule["conditions"] if passes(child, ctx)), (BLOCK_SUPPORT, None))
  if kind == "all":
    return _success_block(rule["conditions"][0], ctx)
  return BLOCK_SUPPORT, None


# Params

def param_type(params, key, types=None):
  if types is not None and key in types:
    return types[key]
  from openpilot.common.params import UnknownKeyName
  try:
    result = params.get_type(key)
  except UnknownKeyName:
    result = None
  if types is not None:
    types[key] = result
  return result


def read_param(params, key, types=None):
  """The param's value as its declared type: its default when unset, else that type's zero (as sunnylinkd reads)."""
  from openpilot.common.params import ParamKeyType
  kind = param_type(params, key, types)
  if kind is None:
    return None
  value = params.get(key, return_default=True)
  if isinstance(value, bytes):
    value = value.decode("utf-8", "replace")
  try:
    if kind == ParamKeyType.BOOL:
      return bool(value)
    if kind == ParamKeyType.INT:
      return int(value or 0)
    if kind == ParamKeyType.FLOAT:
      return float(value or 0.0)
    if kind == ParamKeyType.STRING:
      return value if isinstance(value, str) else ""
  except (TypeError, ValueError):
    return None
  return value


# Items

@dataclass
class Option:
  wire: int
  value: Any
  label: str
  rules: list


@dataclass
class Item:
  handle: int
  key: str
  panel: str
  definition: dict
  kind: str
  ptype: Any
  rules: list
  driving: bool
  attestation: str | None = None
  options: list[Option] = field(default_factory=list)
  blocked: bool = False
  parent: int | None = None

  @property
  def onroad(self) -> bool:
    """Companion may change it while the car drives (LIVE_DRIVING_KEYS has the rule)."""
    if self.key in PARKED_ONLY_KEYS or self.kind not in ONROAD_KINDS or self.read_only:
      return False
    if self.definition.get("needs_onroad_cycle") or any(_start_gated(rule) for rule in self.rules):
      return False
    if self.key in LIVE_DRIVING_KEYS:
      return True
    return not self.driving and self.panel not in PARKED_ONLY_PANELS

  @property
  def confirm(self) -> bool:
    """A change while driving needs the driver's confirmation (CONFIRM_KEYS)."""
    return self.onroad and (self.driving or self.key in CONFIRM_KEYS)

  def value(self, ctx: Context):
    return self.normalize(ctx.value(self.key))

  def default(self, ctx: Context):
    """The param's default as Companion shows the value, or None when it has none this control can hold."""
    if self.read_only or self.kind not in ("toggle", "choice", "buttons", "number"):
      return None
    try:
      raw = ctx.params.get_default_value(self.key)
    except Exception:
      return None
    if raw is None:
      return None
    if isinstance(raw, bytes):
      raw = raw.decode("utf-8", "replace")
    value = self.normalize(raw)
    if self.kind == "toggle":
      return value if isinstance(value, bool) else None
    if self.kind == "number":
      if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
      low, high = self.definition["min"], self.definition["max"]
      return value if low <= value <= high else None
    return value if any(_equal(option.value, value) and type(option.value) is type(value) for option in self.options) else None

  def shown(self, ctx: Context) -> str:
    """The value as Companion words it, for a setting listed without its control (parked-only on the live link)."""
    value = self.value(ctx)
    if self.kind == "toggle":
      text = "On" if value else "Off"
    elif self.options:
      text = next((option.label for option in self.options if option.value == value), "Off" if value == "" else str(value))
    elif self.kind == "number":
      unit = _unit(self.definition, ctx)
      text = f"{value:g}" if isinstance(value, float) else str(value)
      text = f"{text} {unit}" if unit else text
    else:
      text = "Not set" if value in ("", None) else str(value)
    return text if len(text) <= MAX_SHOWN_VALUE else text[:MAX_SHOWN_VALUE - 1] + "…"

  def normalize(self, value):
    if self.key in VALUE_ALIASES and not isinstance(value, (dict, list)):  # a JSON value can't be a dict key
      value = VALUE_ALIASES[self.key].get(value, value)
    if self.kind == "toggle":
      return bool(value)
    if self.key == "CustomModelPathColor":
      from openpilot.selfdrive.ui.bp.lib.model_path_color_bp import normalize_model_path_color
      return normalize_model_path_color(value) if isinstance(value, str) else "Stock"
    if self.kind == "number" and isinstance(value, float):
      return round(value, _decimals(self.definition["step"]))
    if self.kind == "text":
      fmt = text_format(self.ptype)
      if fmt == "json":
        text = "" if value is None else json.dumps(value, separators=(",", ":"), sort_keys=True)
        return text if len(text) <= MAX_SHOWN_JSON else text[:MAX_SHOWN_JSON - 1] + "…"
      if fmt == "string":
        text = value if isinstance(value, str) else ""
        return text if len(text) <= MAX_SHOWN_TEXT else text[:MAX_SHOWN_TEXT - 1] + "…"
      if isinstance(value, float):
        return round(value, 6)
    return value

  def failures(self, ctx: Context, restoring=False):
    return [rule for rule in self.rules if not passes(rule, ctx) and not (restoring and is_dependency(rule))]

  @property
  def read_only(self):
    return self.blocked or (self.kind == "text" and text_format(self.ptype) == "json")

  def disabled_reason(self, ctx: Context):
    if self.read_only:
      return self.definition.get("blocked_reason", READ_ONLY_REASON)
    if not ctx.offroad and not self.onroad:
      return PARKED_REASON
    failing = self.failures(ctx)
    return failure_reason(failing[0], ctx) if failing else None

  def block(self, ctx: Context) -> tuple[str, str | None] | None:
    """What stops a change now (BLOCK_*) and the listed setting to change first, or None when nothing does."""
    if self.read_only:
      return BLOCK_READ_ONLY, None
    if not ctx.offroad and not self.onroad:
      return BLOCK_PARKED, None
    failing = self.failures(ctx)
    if not failing:
      return None
    kind, key = failure_block(failing[0], ctx)
    return kind, key if key in ctx.listed and key != self.key else None

  def block_document(self, ctx: Context) -> dict[str, Any]:
    block = self.block(ctx)
    if block is None:
      return {}
    return {"block": block[0], "needs": handle_for(block[1])} if block[1] else {"block": block[0]}

  def restorable(self, ctx: Context):
    return not self.read_only and bool(self.failures(ctx)) and not self.failures(ctx, restoring=True)

  def document(self, ctx: Context):
    definition = self.definition
    title = _title(definition, ctx)
    result: dict[str, Any] = {"handle": self.handle, "key": self.key, "label": title, "kind": self.kind,
                              "value": self.value(ctx), "disabledReason": self.disabled_reason(ctx)}
    if self.key == "InteractivityTimeout":
      result["description"] = "Closes the comma’s settings after a period of inactivity."
      result["details"] = "Touching the screen restarts the timer. Choose Default to use the comma’s usual timeout."
    elif description := (definition.get("description") or "").strip() or HELP.get(self.key):
      result["description"] = description
    if details := (definition.get("details") or "").strip():
      result["details"] = details
    result.update(self.block_document(ctx))
    if (default := self.default(ctx)) is not None:
      result["default"] = default
    if self.restorable(ctx):
      result["restorable"] = True
    if self.driving:
      result["driving"] = True
    if self.onroad:
      result["onroad"] = True
    if self.confirm:
      result["confirm"] = True
    if definition.get("needs_onroad_cycle"):
      result["restart"] = True
    if self.read_only:
      result["readOnly"] = True
    if self.attestation:
      result["attestation"] = self.attestation
    if self.parent is not None:
      result["parent"] = self.parent
    if self.options:
      options = []
      for option in self.options:
        entry = {"wire": option.wire, "value": option.value, "label": option.label}
        failing = [rule for rule in option.rules if not passes(rule, ctx)]
        if failing:
          entry["disabledReason"] = failure_reason(failing[0], ctx)
        options.append(entry)
      result["options"] = options
    if self.kind == "number":
      result.update(min=definition["min"], max=definition["max"], step=definition["step"])
    if self.kind == "text":
      result["format"] = text_format(self.ptype)
    if unit := _unit(definition, ctx):
      result["unit"] = unit
    if self.key == "CustomModelPathColor":
      from openpilot.selfdrive.ui.bp.lib.model_path_color_bp import MIN_VISIBLE_VALUE
      result["customColor"] = round(MIN_VISIBLE_VALUE * 255)
    return result

  def decode(self, wire: int):
    """The value a wire value names, or ValueError."""
    if self.kind == "toggle":
      if wire not in (0, 1):
        raise ValueError("Invalid toggle value")
      return bool(wire)
    if self.kind == "number":
      low, high, step = (self.definition[name] for name in ("min", "max", "step"))
      steps = round((high - low) / step)
      if not 0 <= wire <= steps:
        raise ValueError("Value out of range")
      value = round(low + wire * step, _decimals(step))
      return int(round(value)) if self.ptype == _int_type() else value
    option = next((option for option in self.options if option.wire == wire), None)
    if option is None:
      raise ValueError("Choice unavailable on this comma")
    return option.value


def _int_type():
  from openpilot.common.params import ParamKeyType
  return ParamKeyType.INT


def _title(definition, ctx):
  title = _strip_category(definition["title"])[1]
  suffix = definition.get("title_param_suffix")
  if isinstance(suffix, dict) and isinstance(suffix.get("values"), dict):
    value = ctx.value(suffix.get("param", ""))
    text = json.dumps(value) if isinstance(value, bool) else str(value)
    if extra := suffix["values"].get(text):
      title = f"{title} {extra}"
  return title


def _unit(definition, ctx):
  unit = definition.get("unit")
  if isinstance(unit, dict):
    return unit.get("metric" if ctx.value("IsMetric") else "imperial")
  return unit if isinstance(unit, str) else None


def _strip_category(title: str) -> tuple[str, str]:
  """'[Lateral Tuning] Name' -> ('Lateral Tuning', 'Name'): BluePilot's vehicle settings group items this way."""
  if title.startswith("[") and "]" in title:
    category, rest = title[1:].split("]", 1)
    return category.strip(), rest.strip()
  return "", title


def _kind(definition, ptype):
  from openpilot.common.params import ParamKeyType
  widget = definition.get("widget")
  if widget == "param":  # a More settings item: the param type decides
    if ptype == ParamKeyType.BOOL:
      return "toggle"
    return "text" if text_format(ptype) else None
  if widget == "toggle":
    return "toggle" if ptype in (ParamKeyType.BOOL, ParamKeyType.INT) else None
  if widget in ("option", "multiple_button"):
    if "options" in definition:
      return "buttons" if widget == "multiple_button" else "choice"
    if all(isinstance(definition.get(name), (int, float)) for name in ("min", "max", "step")) and \
       ptype in (ParamKeyType.INT, ParamKeyType.FLOAT) and definition["step"] > 0 and \
       definition["max"] > definition["min"] and (definition["max"] - definition["min"]) / definition["step"] < INT32:
      return "number"
  return None  # info, button and anything Companion can't edit


TEXT_TYPES = {"INT": "int", "FLOAT": "float", "STRING": "string", "JSON": "json"}


def text_format(ptype) -> str | None:
  """How Companion edits a param of this type as text: 'int', 'float', 'string' or 'json' (read only)."""
  return TEXT_TYPES.get(getattr(ptype, "name", ""))


def parse_text(item: Item, text: str):
  """The value a text write names for this item's param type, or ValueError."""
  fmt = text_format(item.ptype)
  if fmt == "int":
    if not (text.strip().lstrip("+-").isdigit() and len(text.strip()) <= 11):
      raise ValueError("Enter a whole number")
    value = int(text)
    if not -INT32 <= value < INT32:
      raise ValueError("Value out of range")
    return value
  if fmt == "float":
    try:
      value = float(text)
    except ValueError:
      raise ValueError("Enter a number") from None
    if not math.isfinite(value) or abs(value) >= 1e9:
      raise ValueError("Value out of range")
    return value
  if fmt == "string":
    if len(text.encode()) > MAX_TEXT_BYTES or not text.isprintable():
      raise ValueError("Enter printable text of up to 400 bytes")
    return text
  raise ValueError("This setting is read only")


def _option_value(value, ptype):
  from openpilot.common.params import ParamKeyType
  if isinstance(value, str):
    return value if ptype == ParamKeyType.STRING and len(value) <= MAX_NAMED_VALUE and value.isprintable() else None
  if isinstance(value, bool):
    return value if ptype == ParamKeyType.BOOL else None
  if isinstance(value, int):
    return value if ptype in (ParamKeyType.INT, ParamKeyType.FLOAT) else None
  if isinstance(value, float) and math.isfinite(value):
    return value if ptype == ParamKeyType.FLOAT else None
  return None


def _options(definition, ptype, key):
  options, wires = [], set()
  for entry in definition.get("options", []):
    if not isinstance(entry, dict) or "value" not in entry:
      continue
    raw = entry["value"]
    if raw == "" and ptype != _string_type():
      value: Any = ""  # a blank option of a number param: "use the default" (TorqueControlTune), written as a removal
    else:
      value = _option_value(raw, ptype)
    if value is None:
      continue
    wire = option_wire(value)
    if wire in wires:
      cloudlog.warning(f"companion settings: {key} option {value!r} shares a wire value, skipped")
      continue
    wires.add(wire)
    options.append(Option(wire, value, str(entry.get("label") or value or "Off"), list(entry.get("enablement", []))))
  if key in DURATION_KEYS:
    for option in options:
      if isinstance(option.value, int) and not isinstance(option.value, bool) and option.value > 0:
        default = " (Default)" if "(default)" in option.label.lower() else ""
        option.label = duration_label(option.value * DURATION_KEYS[key]) + default
  labels = [option.label for option in options]
  for option in options:
    if labels.count(option.label) > 1:  # two choices that read the same: tell them apart by value
      option.label = f"{option.label} · {option.value}"
  return options


def duration_label(seconds: int) -> str:
  """90 -> '1 m 30 s', 3600 -> '1 h': whole units, none dropped."""
  parts = []
  for size, unit in ((3600, "h"), (60, "m"), (1, "s")):
    if seconds >= size:
      parts.append(f"{seconds // size} {unit}")
      seconds %= size
  return " ".join(parts) or "0 s"


def _string_type():
  from openpilot.common.params import ParamKeyType
  return ParamKeyType.STRING


def _vehicle_features(params):
  value = params.get("CarParamsPersistent")
  if isinstance(value, bytes) and value:
    from capnp import KjException
    from opendbc.car.structs import car
    from openpilot.selfdrive.ui.bp.lib import vehicle_support

    try:
      with car.CarParams.from_bytes(value) as cp:
        return {"bp_battery": vehicle_support.battery_supported(cp), "bp_power_flow": vehicle_support.power_flow_supported(cp),
                "bp_cluster": vehicle_support.cluster_display_supported(cp),
                "bp_blinker_hold": vehicle_support.blinker_hold_supported(cp), "bp_regen": vehicle_support.regen_supported(cp),
                "bp_canfd_radar": vehicle_support.canfd_radar_supported(cp)}
    except (KjException, ValueError):
      pass
  return {"bp_battery": True, "bp_power_flow": True, "bp_cluster": True, "bp_blinker_hold": True, "bp_regen": True, "bp_canfd_radar": True}


def capabilities(params, model):
  """sunnylink's capabilities for this comma, with the device type Companion's model names and BluePilot's
  vehicle data fields."""
  from openpilot.sunnypilot.sunnylink.capabilities import generate_capabilities
  caps = generate_capabilities(params)
  caps["device_type"] = DEVICE_TYPES.get(model, caps.get("device_type", ""))
  caps.update(_vehicle_features(params))
  return caps


def schema():
  from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import generate_schema
  return generate_schema()


# The catalog

@dataclass
class Catalog:
  ctx: Context
  panels: list[dict]
  items: dict[int, Item]

  def index(self):
    return {"revision": REVISION, "compactWrites": True, "restoreInactive": True, "panels": [
      {"id": panel["id"], "label": panel["label"], "icon": panel["icon"], "description": panel["description"],
       "count": panel["count"]} for panel in self.panels]}

  def panel(self, number):
    panel = self.panels[number]
    sections = []
    for section in panel["sections"]:
      entry: dict[str, Any] = {"id": section["id"], "title": section["title"]}
      if section.get("description"):
        entry["description"] = section["description"]
      entry["items"] = [item.document(self.ctx) for item in section["items"]]
      subs = []
      for sub in section["sub_panels"]:
        doc = {"id": sub["id"], "label": sub["label"], "items": [item.document(self.ctx) for item in sub["items"]]}
        if sub["trigger"] is not None:
          doc["trigger"] = sub["trigger"]
          doc["reason"] = sub["reason"]
        subs.append(doc)
      if subs:
        entry["subPanels"] = subs
      sections.append(entry)
    return {"revision": REVISION, "panel": panel["id"], "sections": sections}

  def state(self):
    rows = []
    for item in self.items.values():
      row = [item.handle, item.value(self.ctx), item.disabled_reason(self.ctx)]
      if item.restorable(self.ctx):
        row.append(1)
      rows.append(row)
    return rows

  def blocks(self, onroad=False):
    """{handle: [kind] or [kind, handle to change first]} of each setting that can't change now. Sent beside the
    state rows, which older Companion apps read as exactly [handle, value, reason(, restorable)]."""
    result = {}
    for item in self.items.values():
      if onroad and not item.onroad:
        continue
      block = item.block_document(self.ctx)
      if block:
        result[str(item.handle)] = [block["block"], block["needs"]] if "needs" in block else [block["block"]]
    return result

  def onroad_document(self):
    """The settings for the live link: each one Companion may change while driving, with its panel, control and value
    (no descriptions or custom path color, to keep the transfer short), and the label and panel of every other one."""
    labels = {panel["id"]: panel["label"] for panel in self.panels}
    items, parked = [], []
    for item in self.items.values():
      group = labels.get(item.panel, item.panel)
      if not item.onroad:
        parked.append({"handle": item.handle, "label": _title(item.definition, self.ctx), "group": group,
                       "shown": item.shown(self.ctx)})
        continue
      doc = item.document(self.ctx)
      for unused in ("description", "details", "onroad", "restorable", "attestation", "parent", "customColor", "default"):
        doc.pop(unused, None)
      doc["group"] = group
      items.append(doc)
    return {"revision": 1, "items": items, "parked": parked}

  def onroad_state(self):
    """[handle, value, disabled reason] of each setting Companion may change while driving."""
    return [[item.handle, item.value(self.ctx), item.disabled_reason(self.ctx)] for item in self.items.values() if item.onroad]

  def item_state(self, handle):
    item = self.items.get(handle)
    return None if item is None else (item.value(self.ctx), item.disabled_reason(self.ctx))


class _Builder:
  def __init__(self, params, model, source, caps):
    self.params = params
    self.model = model
    self.caps = caps
    car_seen = bool(caps.get("brand")) or params.get("CarParamsPersistent") is not None
    self.ctx = Context(params, caps, params.get_bool("IsOffroad"), car_seen)
    self.source = source
    self.items: dict[int, Item] = {}
    self.keys: set[str] = self.ctx.listed
    self.schema_keys: set[str] = set()
    self._names(source)

  def _names(self, source):
    from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import _walk_all_items

    def visit(item):
      if "key" in item:
        self.schema_keys.add(item["key"])
      if "key" not in item or "title" not in item:
        return
      self.ctx.titles.setdefault(item["key"], _strip_category(item["title"])[1])
      if item.get("options"):
        self.ctx.labels.setdefault(item["key"], {json.dumps(option.get("value")): str(option.get("label"))
                                                 for option in item["options"] if isinstance(option, dict)})
    _walk_all_items(source, visit)
    for _, _, _, items in BP_ITEMS:
      for item in items:
        visit(item)

  def item(self, definition, panel, rules=(), visibility=(), driving=False, attestation=None, parent=None):
    key = definition.get("key")
    if not isinstance(key, str) or key in self.keys:
      return None
    ptype = param_type(self.params, key, self.ctx.types)
    kind = _kind(definition, ptype) if ptype is not None else None
    if kind is None:
      return None
    hidden = [rule for rule in [*visibility, *definition.get("visibility", [])] if _static(rule)]
    if any(not passes(rule, self.ctx) for rule in hidden):
      return None  # another device's setting, or one this build doesn't offer
    handle = handle_for(key)
    if handle == 0 or handle in self.items:
      cloudlog.error(f"companion settings: {key} handle collides with {self.items[handle].key if handle else 'zero'}")
      return None
    rules = [*rules, *(rule for rule in [*visibility, *definition.get("visibility", [])] if not _static(rule)),
             *definition.get("enablement", []), *EXTRA_RULES.get(key, [])]
    options = _options(definition, ptype, key) if kind in ("choice", "buttons") else []
    if key == "BPThemePack" and not options:
      from openpilot.bluepilot.system.sunnylink_settings_bp import _theme_options
      options = _options({"options": _theme_options()}, ptype, key)
    if key == "CustomModelPathColor" and not options:
      from openpilot.selfdrive.ui.bp.lib.model_path_color_bp import PRESET_COLORS
      options = _options({"options": [{"value": name, "label": name} for name in PRESET_COLORS]}, ptype, key)
    if kind in ("choice", "buttons") and not options:
      return None
    driving = driving or key in DRIVING_KEYS or key in companion_params.uses().driving
    result = Item(handle, key, panel, definition, kind, ptype, rules, driving, attestation, options,
                  bool(definition.get("blocked")), parent)
    self.items[handle] = result
    self.keys.add(key)
    return result

  def section_items(self, definitions, panel, rules, visibility, driving, attestation):
    items = []
    for definition in definitions:
      item = self.item(definition, panel, rules, visibility, driving, attestation)
      if item is None:
        continue
      items.append(item)
      for child in definition.get("sub_items", []):
        sub = self.item(child, panel, rules, visibility, driving, attestation, parent=item.handle)
        if sub is not None:
          items.append(sub)
    return items

  def panel(self, panel):
    driving = panel["id"] in DRIVING_PANELS
    sections = []
    for section in panel.get("sections", []):
      rules = list(section.get("enablement", []))
      visibility = list(section.get("visibility", []))
      attestation = section.get("description") or section.get("title") if section.get("attestation_required") else None
      items = self.section_items(section.get("items", []), panel["id"], rules, visibility, driving, attestation)
      subs = []
      for sub in section.get("sub_panels", []):
        trigger = sub.get("trigger_condition")
        sub_rules = [*rules, trigger] if isinstance(trigger, dict) else rules
        sub_items = self.section_items(sub.get("items", []), panel["id"], sub_rules, visibility, driving, attestation)
        if not sub_items:
          continue
        entry: dict[str, Any] = {"id": sub["id"], "label": sub.get("label") or sub["id"], "items": sub_items, "trigger": None}
        if isinstance(trigger, dict) and trigger.get("type") == "param" and handle_for(trigger["key"]) in self.items:
          entry["trigger"] = {"handle": handle_for(trigger["key"]), "equals": trigger["equals"]}
          entry["reason"] = failure_reason(trigger, self.ctx)
        subs.append(entry)
      if items or subs:
        sections.append({"id": section["id"], "title": section.get("title") or panel["label"],
                         "description": section.get("description", ""), "items": items, "sub_panels": subs})
    return sections

  def vehicle(self, brand, data):
    sections: dict[str, dict] = {}
    for definition in data.get("items", []):
      category, _ = _strip_category(definition.get("title", ""))
      item = self.section_items([definition], VEHICLE_PANEL, [], [], category in DRIVING_VEHICLE_SECTIONS, None)
      if not item:
        continue
      section_id = "".join(ch if ch.isalnum() else "_" for ch in category.lower()) or brand
      entry = sections.setdefault(section_id, {"id": section_id, "title": category or data.get("title") or _brand(brand),
                                               "description": "", "items": [], "sub_panels": []})
      entry["items"].extend(item)
    return list(sections.values())


  def _wifi_favorite_options(self):
    """None, then the saved Wi-Fi networks, as the comma's own preferred network picker offers them. A favorite that
    is no longer saved stays listed until the comma clears it, so Companion still shows the current value."""
    from bluepilot.backend.network.utils import saved_wifi_networks

    ssids = saved_wifi_networks()
    current = self.ctx.value("WifiFavoriteSSID")
    if isinstance(current, str) and current and current not in ssids:
      ssids.append(current)
    return [{"value": "", "label": "None"}, *({"value": ssid, "label": ssid} for ssid in ssids)]

  def more(self):
    """Every other user setting on the comma, grouped by the device panel that shows it, else by its key's prefix."""
    flags = companion_params.param_flags()
    controls = companion_params.panel_controls()
    used = companion_params.uses()
    development = bool(self.caps.get("is_development"))
    groups: dict[str, list[dict]] = {}
    for key, info in sorted(flags.items(), key=lambda entry: entry[0].lower()):
      control = controls.get(key)
      setting = info.backup or (control is not None and control.bound and info.flags == {"PERSISTENT"})
      if (not setting or key in self.keys or key in self.schema_keys or key not in used.live
          or (info.development_only and not development) or companion_params.SECRET.search(key) or "Cache" in key):
        continue
      definition = {"key": key, "widget": "param", "title": (control and control.title) or companion_params.humanize(key)}
      if control and control.description:
        definition["description"] = control.description
      if key in used.driving and info.type in ("INT", "FLOAT"):
        definition.update(blocked=True, blocked_reason=NO_RANGE_REASON)  # a typed number has no range to check
      if key == "WifiFavoriteSSID":
        definition.update(widget="option", options=self._wifi_favorite_options(), title="Preferred Wi-Fi network",
                          description="Connect to this saved network when it is in range.")
      group = control.panel if control and control.panel else companion_params.prefix(key)
      groups.setdefault(group, []).append(definition)
    other = [definition for name, definitions in groups.items() if len(definitions) == 1 for definition in definitions]
    sections = []
    for name, definitions in sorted(groups.items(), key=lambda entry: entry[0].lower()):
      if len(definitions) == 1:
        continue
      items = self.section_items(definitions, MORE_PANEL, [], [], False, None)
      if items:
        section_id = "more_" + "".join(ch if ch.isalnum() else "_" for ch in name.lower())
        sections.append({"id": section_id, "title": name, "description": "", "items": items, "sub_panels": []})
    if items := self.section_items(sorted(other, key=lambda item: item["title"].lower()), MORE_PANEL, [], [], False, None):
      sections.append({"id": "more_other", "title": "Other", "description": "", "items": items, "sub_panels": []})
    return sections


def build(params, model, *, source=None, caps=None) -> Catalog:
  """The catalog for this comma now: sunnylink's panels and the connected brand's vehicle settings, with BluePilot's
  Companion preferences the schema doesn't list folded in, and every other user setting in More settings."""
  source = schema() if source is None else source
  caps = capabilities(params, model) if caps is None else caps
  builder = _Builder(params, model, source, caps)
  panels: list[dict[str, Any]] = []
  for panel in sorted(source.get("panels", []), key=lambda p: p.get("order", 0)):
    panels.append({"id": panel["id"], "label": panel["label"], "icon": panel.get("icon", panel["id"]),
                   "description": panel.get("description", ""), "order": panel.get("order", 0),
                   "sections": builder.panel(panel)})
  brand = caps.get("brand") or ""
  vehicle = source.get("vehicle_settings", {}).get(brand)
  if isinstance(vehicle, dict):
    panels.append({"id": VEHICLE_PANEL, "label": vehicle.get("title") or f"{_brand(brand)} settings", "icon": "vehicle",
                   "description": vehicle.get("description", ""), "order": VEHICLE_ORDER,
                   "sections": builder.vehicle(brand, vehicle)})
  by_id: dict[str, dict[str, Any]] = {panel["id"]: panel for panel in panels}
  for panel_id, section_id, title, definitions in BP_ITEMS:
    target = by_id.get(panel_id)
    if target is None:
      continue
    items = builder.section_items(definitions, panel_id, [], [], panel_id in DRIVING_PANELS, None)
    if items:
      target["sections"].append({"id": section_id, "title": title, "description": "", "items": items, "sub_panels": []})
  panels.append({"id": MORE_PANEL, "label": "More settings", "icon": "more", "order": MORE_ORDER,
                 "description": "Every other setting on the comma, by the screen that shows it", "sections": builder.more()})
  panels = sorted((panel for panel in panels if panel["sections"]), key=lambda panel: panel["order"])
  for panel in panels:
    panel["count"] = sum(len(section["items"]) + sum(len(sub["items"]) for sub in section["sub_panels"])
                         for section in panel["sections"])
  return Catalog(builder.ctx, panels, builder.items)


def _put(params, item: Item, value):
  from openpilot.common.params import ParamKeyType
  if value == "" and (item.ptype != ParamKeyType.STRING or item.key == "BPThemePack"):
    params.remove(item.key)  # the "Default" choice of a number param; no theme pack
  elif item.ptype == ParamKeyType.BOOL:
    params.put_bool(item.key, bool(value), block=True)
  elif item.ptype == ParamKeyType.INT:
    params.put(item.key, int(value), block=True)
  elif item.ptype == ParamKeyType.FLOAT:
    params.put(item.key, float(value), block=True)
  else:
    params.put(item.key, value, block=True)


def _writable(catalog: Catalog, handle: int, restoring: bool, confirmed: bool = False) -> Item:
  item = catalog.items.get(handle)
  if item is None:
    raise PermissionError(UNAVAILABLE)
  if not catalog.ctx.offroad and (restoring or not item.onroad):
    raise PermissionError(PARKED_REASON)
  if not catalog.ctx.offroad and item.confirm and not confirmed:
    raise PermissionError(CONFIRM_REASON)
  if item.read_only:
    raise PermissionError(item.definition.get("blocked_reason", READ_ONLY_REASON))
  if failing := item.failures(catalog.ctx, restoring):
    raise PermissionError(failure_reason(failing[0], catalog.ctx))
  return item


def write(params, model, handle: int, wire: int, *, restoring=False, confirmed=False, catalog: Catalog | None = None) -> Catalog:
  """Write one setting after checking it again on the comma. A restore may write a value its parent setting
  holds inactive (a failing param rule), never one a vehicle, device or parked check refuses. While driving, a setting
  marked confirm is written only when the driver confirmed it (confirmed)."""
  catalog = catalog or build(params, model)
  item = _writable(catalog, handle, restoring, confirmed)
  value = item.decode(wire)
  option = next((option for option in item.options if option.wire == wire), None)
  if option is not None:
    failing = [rule for rule in option.rules if not passes(rule, catalog.ctx) and not (restoring and is_dependency(rule))]
    if failing:
      raise PermissionError(failure_reason(failing[0], catalog.ctx))
  if item.key == "BPSceneScenery" and catalog.ctx.value("BPDrivingScene") == 2:
    params.put("BPDrivingScene", 1, block=True)
  _put(params, item, value)
  return catalog


def write_custom_color(params, model, handle: int, rgb: int, *, catalog: Catalog | None = None) -> Catalog:
  from openpilot.selfdrive.ui.bp.lib.model_path_color_bp import model_path_color_is_visible

  catalog = catalog or build(params, model)
  item = _writable(catalog, handle, False)
  if item.key != "CustomModelPathColor" or not 0 <= rgb <= 0xFFFFFF:
    raise ValueError("This setting takes no custom color")
  color = f"#{rgb:06X}"
  if not model_path_color_is_visible(color):
    raise ValueError("Choose a brighter path color")
  params.put(item.key, color, block=True)
  return catalog


def write_text(params, model, handle: int, data: bytes, *, catalog: Catalog | None = None) -> Catalog:
  """Write a number or text a More settings item takes as typed text, after the same checks as any write."""
  catalog = catalog or build(params, model)
  item = _writable(catalog, handle, False)
  if item.kind != "text":
    raise ValueError("This setting takes no typed value")
  try:
    text = data.decode("utf-8")
  except UnicodeDecodeError:
    raise ValueError("Enter printable text of up to 400 bytes") from None
  _put(params, item, parse_text(item, text))
  return catalog
