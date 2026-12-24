import threading
from collections.abc import Callable

from openpilot.selfdrive.ui.bp.lib.bp_icon import bp_icon, bp_list_icon, list_icon
from openpilot.common.params import Params
from openpilot.common.params import UnknownKeyName
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.widgets import Widget, DialogResult
from openpilot.selfdrive.ui.bp.widgets.confirm_dialog_bp import ConfirmDialogBP, alert_dialog_bp
from openpilot.system.ui.widgets.list_view import toggle_item, multiple_button_item, button_item, text_item, ButtonAction, ListItem
from openpilot.system.ui.widgets.option_dialog import MultiOptionDialog
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.wifi_manager import WifiManager, Network
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.bp.widgets.float_control_item import float_control_item, int_control_item
from openpilot.selfdrive.ui.bp.widgets.section_header import CollapsibleSectionHeader, SectionScroller
from openpilot.selfdrive.ui.bp.widgets.steering_database_card import SteeringDatabaseCard
from openpilot.selfdrive.ui.bp.lib import steering_database
from openpilot.selfdrive.ui.bp.lib.steering_wheel_style import (
  ensure_steering_wheel_icon_style_initialized,
  get_steering_wheel_icon_style,
  SteeringWheelIconStyle,
)
# BluePilot: seasonal theme packs
from openpilot.selfdrive.ui.bp.lib import theme_pack
from openpilot.selfdrive.ui.bp.lib.dm_icon_style import (
  DMIconStyle,
  ensure_dm_icon_style_initialized,
  get_dm_icon_style,
)
from openpilot.selfdrive.ui.bp.lib.custom_sound import get_custom_sound_selection
from opendbc.bluepilot_lateral.classic.lateral_curv_ext import PrimaryLateralControl
from openpilot.bluepilot.selfdrive.car.ford_lateral_support import OFFROAD_ONLY_REASON, SUPPORT_PARAM, database_row, \
  restart_notice, setting_description, setting_label, support_row, tuning_grayed
from openpilot.selfdrive.ui.bp.lib.model_path_color_bp import PARAM_KEY as MODEL_PATH_COLOR_PARAM, model_path_color_label
from openpilot.selfdrive.ui.bp.widgets.model_path_color_dialog_bp import ModelPathColorDialogBP
from openpilot.selfdrive.ui.bp.lib.blendful import blendful_running
from openpilot.selfdrive.ui.bp.lib.vehicle_support import (battery_supported, blinker_hold_supported, cabin_brightness_supported, canfd_radar_supported,
                                                            cluster_display_supported, dc_charge_supported, power_flow_supported, regen_supported)
from openpilot.selfdrive.ui.bp.onroad.augmented_road_view_bp import GaugeStyle
from openpilot.selfdrive.ui.bp.onroad.rendered_world import DRIVING_SCENE_RENDERED, DRIVING_SCENES_DRAWN, migrate_scenic_scene
from openpilot.bluepilot.system.car_gps_bp import car_gps_supported
from openpilot.bluepilot.system import database_update
from openpilot.bluepilot.system.fw_status import report as fw_status_report


def _saved_choice(params, key, enum_cls):
  """A saved setting as its enum member: a number this build doesn't offer gives the declared default, else the first
  member (#565)."""
  for value in (params.get(key, return_default=True), params.get_default_value(key)):
    try:
      return enum_cls(value)
    except ValueError:
      pass
  return next(iter(enum_cls))


class BluePilotLayout(Widget):
  """BluePilot settings layout for TICI UI."""

  @staticmethod
  def _safe_get_bool(params: Params, key: str, default: bool = False) -> bool:
    """Get bool param; return default if key is unknown (e.g. dev environment with reduced params)."""
    try:
      return params.get_bool(key)
    except UnknownKeyName:
      return default

  @staticmethod
  def _safe_get(params: Params, key: str, default=None):
    """Get param; return default if key is unknown (e.g. dev environment with reduced params)."""
    try:
      val = params.get(key, return_default=True)
      return val if val not in (None, b"", "") else default
    except UnknownKeyName:
      return default

  @staticmethod
  def _pinion_yaw_sensor_supported() -> bool:
    """FORD_EDGE_MK2's pinion sensor only reports a relative angle (see
    FORD_PINION_GEOMETRY_INDEX in opendbc/sunnypilot/car/ford/values_ext.py) -- the
    safety/control layers already no-op the toggle there, so grey it out here too rather
    than leaving a live-looking control that silently does nothing."""
    return ui_state.CP is None or ui_state.CP.carFingerprint != "FORD_EDGE_MK2"

  def __init__(self):
    super().__init__()
    self._params = Params()
    migrate_scenic_scene(self._params)

    # Create WifiManager instance for preferred network selector
    self._wifi_manager = WifiManager()
    self._wifi_manager.set_active(False)  # Don't scan unless needed
    self._saved_networks: list[Network] = []
    self._preferred_network_dialog: MultiOptionDialog | None = None

    # Register callback to update saved networks list
    self._wifi_manager.add_callbacks(networks_updated=self._on_network_updated)

    self._blendful_locked = False  # Lanefull toggles shown off and locked while Blendful runs (#285)

    # Initialize items
    self._section_headers: list[CollapsibleSectionHeader] = []
    self._unsupported: set[str] = set()
    items = self._initialize_items()
    # Steering Database: always open, under the last section, while "Database Tuning" is on (_update_toggles)
    self._steering_db_card = SteeringDatabaseCard()
    self._steering_db_card.set_visible(False)
    items.append(self._steering_db_card)
    # Section cards: an open section's items grouped in one card, the whole header row tappable
    self._scroller = SectionScroller(items, line_separator=True)

    # Toggle refresh list
    self._refresh_toggles = (
      ("send_hands_free_cluster_msg", self._show_hands_free_ui),
      ("BPLaneChangeCluster", self._lane_change_cluster),
      ("BPLaneChangeBlinkerHold", self._blinker_hold),
      ("BPLaneChangeOnTap", self._lane_change_on_tap),
      ("FordPrefSteerAngleCurvature", self._steer_angle_curvature),
      ("BPCarGps", self._car_gps),
      ("BPCabinBrightness", self._cabin_brightness),
      ("FordPrefCanFdRadarLeads", self._canfd_radar_leads),
      ("BPDisableLaneLineStatusColor", self._disable_lane_line_status_color),
      ("BPHideCameraView", self._hide_camera_view),
      ("BPParkSensors", self._park_sensors),
      ("BPSceneRoadMotion", self._scene_road_motion),
      ("BPSceneDashedLines", self._scene_dashed_lines),
      ("BPSceneLeadVehicle", self._scene_lead_vehicle),
      ("BPSceneGround", self._scene_ground),
      ("BPSceneScenery", self._scene_scenery),
      ("BPSceneMapRoads", self._scene_map_roads),
      ("BPRainbowLines", self._rainbow_lane_lines),
      ("ShowBlindspotOverlay", self._show_blindspot),
      ("BPLaneChangeAnimation", self._lane_change_anim),
      ("ShowBrakeStatus", self._show_brake_status),
      ("BPHideOnroadBorder", self._hide_onroad_border),
      ("BPShowConfidenceBall", self._show_confidence_ball),
      ("BPShowBatteryTemp", self._show_battery_temp),
      ("BPShowMadsBeam", self._show_mads_beam),
      ("BPAnimateSteeringWheel", self._animate_steering_wheel),
      ("BPShowWheelHand", self._show_wheel_hand),
      ("BPUseCustomSounds", self._use_custom_sounds),
      ("BPShowRadarTracks", self._show_radar_tracks),
      ("FordPrefShowRadarLeadOverlay", self._show_ford_radar_overlay),
      ("FordPrefHybridBatteryStatus", self._show_hybrid_battery_status),
      ("FordPrefHybridPowerFlow", self._show_hybrid_power_flow),
      ("enable_human_turn_detection_curv", self._enable_human_turn_detection),
      ("BlinkerPauseLaneChange", self._disable_lane_change_under_speed),
      ("enable_lane_positioning_curv", self._enable_lane_positioning),
      ("enable_lane_full_mode_curv", self._enable_lane_full_mode),
      ("custom_profile_curv", self._custom_profile),
      ("enable_lane_positioning_ang", self._enable_lane_positioning_ang),
      ("enable_lane_full_mode_ang", self._enable_lane_full_mode_ang),
      ("FordPrefFirmwareLateral", self._firmware_lateral),
      ("disable_BP_lat_UI", self._disable_BP_lat),
      ("disable_BP_long_UI", self._disable_BP_long),
      ("disable_downhill_comp_UI", self._disable_dowhill_comp),
      ("BPLongRegenBlend", self._regen_blend),
      ("BpShowLateralControl", self._show_lateral_control),
      ("BPShowSteerAtLimit", self._show_steer_at_limit),
      ("BPUIDebugLog", self._ui_debug_log),
    )

    ui_state.add_offroad_transition_callback(self._update_toggles)

  def _initialize_items(self):
    """Initialize all BluePilot menu items."""

    # BlueCruise icon on dash toggle
    self._show_hands_free_ui = toggle_item(
      lambda: tr("Show BlueCruise UI on Cluster"),
      self._vehicle_note("cluster", lambda: tr("Display BlueCruise UI on the cluster for supported vehicles.")),
      initial_state=self._safe_get_bool(self._params, "send_hands_free_cluster_msg"),
      callback=lambda state: self._toggle_callback(state, "send_hands_free_cluster_msg"),
      icon=bp_list_icon("cluster"),
      enabled=lambda: "cluster" not in self._unsupported,
    )

    # Lane changes on the cluster's BlueCruise lane-change display
    self._lane_change_cluster = toggle_item(
      lambda: tr("Show Lane Changes on Cluster"),
      self._vehicle_note("cluster", lambda: tr("Show the BlueCruise lane-change arrows and animation on the cluster while " +
                                               "BluePilot steers. Needs Show BlueCruise UI on Cluster. CAN FD Fords. Applies " +
                                               "the next time the car starts.")),
      initial_state=self._safe_get_bool(self._params, "BPLaneChangeCluster"),
      callback=lambda state: self._toggle_callback(state, "BPLaneChangeCluster"),
      icon=bp_list_icon("lane_change"),
    )

    # The 2025-26 F-150 keeps the blinker on through openpilot's lane change, as BlueCruise does
    self._blinker_hold = toggle_item(
      lambda: tr("Hold Blinker Through Lane Change"),
      self._vehicle_note("blinker_hold", lambda: tr("One tap of the turn signal keeps the blinker on through the whole " +
                                                    "lane change, the way BlueCruise does, instead of 3 flashes. Brake, " +
                                                    "signal the other way or steer against it to cancel. 2025-26 F-150.")),
      initial_state=self._safe_get_bool(self._params, "BPLaneChangeBlinkerHold"),
      callback=lambda state: self._toggle_callback(state, "BPLaneChangeBlinkerHold"),
      icon=bp_list_icon("turn"),
      enabled=lambda: "blinker_hold" not in self._unsupported,
    )

    # One-tap lane changes: the tap authorizes the change, and it waits for the blind spot to clear
    self._lane_change_on_tap = toggle_item(
      lambda: tr("Change Lanes After One Tap"),
      self._vehicle_note("blinker_hold", lambda: tr("One tap of the turn signal is the go-ahead: if the blind spot on " +
                                                    "that side is occupied it waits, up to 30 seconds, then changes lanes " +
                                                    "on its own a second after it clears, with no nudge. Brake, signal " +
                                                    "the other way or steer against it to cancel. Only the blind spot " +
                                                    "monitor decides the lane is clear: check your mirror. Needs Hold " +
                                                    "Blinker Through Lane Change.")),
      initial_state=self._safe_get_bool(self._params, "BPLaneChangeOnTap"),
      callback=lambda state: self._toggle_callback(state, "BPLaneChangeOnTap"),
      icon=bp_list_icon("blindspot"),
    )

    # Ford steering-angle curvature measurement (bad-yaw-sensor workaround). Init-time:
    # card reads it once at car init and mirrors it into the panda safety firmware: changed offroad only, and
    # applies at the next start. The text is the lateral library's
    self._steer_angle_curvature = toggle_item(
      lambda: tr("Use Pinion Yaw Sensor"),
      lambda: self._offroad_only_description("FordPrefSteerAngleCurvature"),
      initial_state=self._safe_get_bool(self._params, "FordPrefSteerAngleCurvature"),
      callback=lambda state: self._toggle_callback(state, "FordPrefSteerAngleCurvature"),
      icon=bp_list_icon("yaw"),
      enabled=lambda: self._pinion_yaw_sensor_supported() and ui_state.is_offroad(),
    )

    # Car GPS fallback: read every few seconds by ubloxd/qcomgpsd, so it applies without a restart
    self._car_gps = toggle_item(
      lambda: tr("Use Car GPS"),
      lambda: tr("Use the car's built-in GPS when the device has no GPS fix or only a weak one, " +
                 "for example behind a windshield film that blocks GPS. CAN FD Fords only."),
      initial_state=self._safe_get_bool(self._params, "BPCarGps"),
      callback=lambda state: self._toggle_callback(state, "BPCarGps"),
      icon=bp_list_icon("gps"),
      enabled=lambda: car_gps_supported(ui_state.CP),
    )

    # At night the screen follows the dash dimmer (bp/lib/cabin_brightness.py)
    self._cabin_brightness = toggle_item(
      lambda: tr("Match Dash Brightness"),
      self._vehicle_note("cabin_brightness", lambda: tr("At night the screen follows the dash lights and the dimmer wheel. " +
                                                        "By day it uses its own light sensor. Fords only.")),
      initial_state=self._safe_get_bool(self._params, "BPCabinBrightness"),
      callback=lambda state: self._toggle_callback(state, "BPCabinBrightness"),
      icon=bp_list_icon("brightness"),
      enabled=lambda: "cabin_brightness" not in self._unsupported,
    )

    # F-150 Lightning DC charge screen (bluepilot/selfdrive/dc_charge): off, bus 0 only, or bus 0 and the OBD-II port
    self._dc_charge_screen = multiple_button_item(
      lambda: tr("DC Charge Screen"),
      self._vehicle_note("dc_charge", lambda: tr("While the truck DC fast-charges in Park, show the charge power, SOC, cell spread " +
                                                  "and pack temperatures. CAN + OBD also shows the charge-port pin temperatures, " +
                                                  "the station's limits and what limits the power; it needs the optional comma " +
                                                  "power cable, and BluePilot goes offroad for the charge while it reads the " +
                                                  "truck's charge module. F-150 Lightning only.")),
      buttons=[lambda: tr("Off"), lambda: tr("CAN"), lambda: tr("CAN + OBD")],
      button_width=225,
      callback=self._set_dc_charge_mode,
      selected_index=self._dc_charge_mode_index(self._params),
      icon=bp_list_icon("ev_battery"),
    )
    self._dc_charge_screen.action_item.set_enabled(lambda: "dc_charge" not in self._unsupported)

    # Ford Radar Leads: the CAN FD front radar's own detections as lead tracks (opendbc radar_canfd.py). Read at car
    # start, so changed offroad only
    self._canfd_radar_leads = toggle_item(
      lambda: tr("Ford Radar Leads"),
      self._vehicle_note("canfd_radar", lambda: tr(
        "Use the front radar's own detections as lead tracks instead of the camera's single object. openpilot still " +
        "matches them to the driving model's lead, as on every radar car. CAN FD Fords. Where the radar's mounting " +
        "isn't on record, the camera's object is used until a turn early in each drive confirms the radar's left and " +
        "right. Off by default and still being road-tested. Applies the next time the car starts.")),
      initial_state=self._safe_get_bool(self._params, "FordPrefCanFdRadarLeads"),
      callback=lambda state: self._toggle_callback(state, "FordPrefCanFdRadarLeads"),
      icon=bp_list_icon("radar"),
      enabled=lambda: "canfd_radar" not in self._unsupported and ui_state.is_offroad(),
    )

    # Lane line status color toggle (issue #109: option to keep lane lines grey instead of green when engaged)
    self._disable_lane_line_status_color = toggle_item(
      lambda: tr("Disable Lane Line Status Color"),
      lambda: tr("Keep lane lines grey instead of changing to green when engaged."),
      initial_state=self._safe_get_bool(self._params, "BPDisableLaneLineStatusColor"),
      callback=lambda state: self._toggle_callback(state, "BPDisableLaneLineStatusColor"),
      icon=bp_list_icon("lane_color")
    )

    # Minimal driving view toggle
    self._hide_camera_view = toggle_item(
      lambda: tr("Minimal Driving View"),
      lambda: tr("Disable camera feed & only show lane lines and model path."),
      initial_state=self._safe_get_bool(self._params, "BPHideCameraView"),
      callback=lambda state: self._toggle_callback(state, "BPHideCameraView"),
      icon=bp_list_icon("minimal_view")
    )

    # BluePilot: Minimal Driving View scene and the rendered world's parts
    self._driving_scene_btn = multiple_button_item(
      lambda: tr("Scene"),
      lambda: tr("Plain draws the lane lines and path. Rendered draws a road with distance fog, seen from behind " +
                 "your vehicle, with the lead as a car. Its parts are set below."),
      buttons=[lambda: tr("Plain"), lambda: tr("Rendered")],
      button_width=225,
      callback=self._set_driving_scene,
      selected_index=self._get_driving_scene(self._params),
      icon=bp_list_icon("scene")
    )
    self._scene_scenery = toggle_item(
      lambda: tr("Scenery"),
      lambda: tr("Rendered only: draw grass, hills, trees and a sky that follows the time of day. Draws more each " +
                 "frame than the road alone."),
      initial_state=self._safe_get_bool(self._params, "BPSceneScenery"),
      callback=self._set_scenery,
      icon=bp_list_icon("scenery")
    )
    self._scene_sky_btn = multiple_button_item(
      lambda: tr("Sky"),
      lambda: tr("With scenery. Auto follows the sun where you are: day, dusk, then night with stars and headlights."),
      buttons=[lambda: tr("Auto"), lambda: tr("Day"), lambda: tr("Dusk"), lambda: tr("Night")],
      button_width=180,
      callback=self._set_scene_sky,
      selected_index=self._get_scene_sky(self._params),
      icon=bp_list_icon("sky")
    )
    self._scene_map_roads = toggle_item(
      lambda: tr("Roads From the Map"),
      lambda: tr("Rendered only: draw the side streets, crossings and ramps ahead from the maps downloaded for " +
                 "speed limits (OSM). Needs a GPS fix and downloaded maps for where you are."),
      initial_state=self._safe_get_bool(self._params, "BPSceneMapRoads"),
      callback=lambda state: self._toggle_callback(state, "BPSceneMapRoads"),
      icon=list_icon("../../sunnypilot/selfdrive/assets/offroad/icon_map.png")
    )
    self._scene_road_motion = toggle_item(
      lambda: tr("Road Motion"),
      lambda: tr("Pavement seams and roadside posts pass at your speed."),
      initial_state=self._safe_get_bool(self._params, "BPSceneRoadMotion"),
      callback=lambda state: self._toggle_callback(state, "BPSceneRoadMotion"),
      icon=bp_list_icon("road_motion")
    )
    self._scene_dashed_lines = toggle_item(
      lambda: tr("Dashed Lane Lines"),
      lambda: tr("Draw lines with another lane beyond them as moving dashes. The model does not report paint, " +
                 "so this is a guess from the road's width."),
      initial_state=self._safe_get_bool(self._params, "BPSceneDashedLines"),
      callback=lambda state: self._toggle_callback(state, "BPSceneDashedLines"),
      icon=bp_list_icon("dashed_lines")
    )
    self._scene_lead_vehicle = toggle_item(
      lambda: tr("Lead Vehicle"),
      lambda: tr("Draw the lead as a car on a blue (radar) or yellow (vision) pad. The radar overlay shows as a tag beside it."),
      initial_state=self._safe_get_bool(self._params, "BPSceneLeadVehicle"),
      callback=lambda state: self._toggle_callback(state, "BPSceneLeadVehicle"),
      icon=list_icon("icons_mici/longitudinal/car.png")
    )
    self._scene_ground = toggle_item(
      lambda: tr("Grass Beside the Road"),
      lambda: tr("Rendered only: draw grass and a gravel shoulder beside the road, in place of the dark ground. " +
                 "Scenery always has them."),
      initial_state=self._safe_get_bool(self._params, "BPSceneGround"),
      callback=lambda state: self._toggle_callback(state, "BPSceneGround"),
      icon=bp_list_icon("grass")
    )

    # Rainbow lane lines toggle
    self._rainbow_lane_lines = toggle_item(
      lambda: tr("Rainbow Lane Lines"),
      lambda: tr("Inner lane lines become rainbow colored when longitudinal control is active."),
      initial_state=self._safe_get_bool(self._params, "BPRainbowLines"),
      callback=lambda state: self._toggle_callback(state, "BPRainbowLines"),
      icon=bp_list_icon("rainbow")
    )

    # Blindspot overlay toggle (BluePilot red edge overlay; SunnyPilot BSM is controlled by Visuals → BlindSpot)
    self._show_blindspot = toggle_item(
      lambda: tr("Show Blindspot Overlay"),
      lambda: tr("Display red overlay when vehicle is detected in blindspot."),
      initial_state=self._safe_get_bool(self._params, "ShowBlindspotOverlay"),
      callback=lambda state: self._toggle_callback(state, "ShowBlindspotOverlay"),
      icon=bp_list_icon("blindspot")
    )

    self._lane_change_anim = toggle_item(
      lambda: tr("Lane Change Animation"),
      lambda: tr("Highlight the lane you are changing into. It pulses red while the blind spot is occupied."),
      initial_state=self._safe_get_bool(self._params, "BPLaneChangeAnimation"),
      callback=lambda state: self._toggle_callback(state, "BPLaneChangeAnimation"),
      icon=bp_list_icon("lane_change")
    )

    self._park_sensors = toggle_item(
      lambda: tr("Park Sensors"),
      lambda: tr("Show the park sensor zones in the lower right while something is near. Ford turns them on below about 11 mph."),
      initial_state=self._safe_get_bool(self._params, "BPParkSensors"),
      callback=lambda state: self._toggle_callback(state, "BPParkSensors"),
      icon=bp_list_icon("park_sensors")
    )

    # Brake status toggle
    self._show_brake_status = toggle_item(
      lambda: tr("Show Brake Status"),
      lambda: tr("Display speed setpoint in red when vehicle is braking."),
      initial_state=self._safe_get_bool(self._params, "ShowBrakeStatus"),
      callback=lambda state: self._toggle_callback(state, "ShowBrakeStatus"),
      icon=bp_list_icon("brake")
    )

    # Hide onroad border toggle
    self._hide_onroad_border = toggle_item(
      lambda: tr("Hide Onroad Border"),
      lambda: tr("Hide the colored status border around the driving view."),
      initial_state=self._safe_get_bool(self._params, "BPHideOnroadBorder"),
      callback=lambda state: self._toggle_callback(state, "BPHideOnroadBorder"),
      icon=bp_list_icon("border")
    )

    # Show confidence ball toggle
    self._show_confidence_ball = toggle_item(
      lambda: tr("Show Confidence Ball"),
      lambda: tr("Display the confidence ball on the left side of the driving view."),
      initial_state=self._safe_get_bool(self._params, "BPShowConfidenceBall"),
      callback=lambda state: self._toggle_callback(state, "BPShowConfidenceBall"),
      icon=bp_list_icon("ball")
    )

    self._show_battery_temp = toggle_item(
      lambda: tr("Show Battery Temp"),
      lambda: tr("Show the HV battery temperature icon with the coolant heating or cooling arrow."),
      initial_state=self._safe_get_bool(self._params, "BPShowBatteryTemp"),
      callback=lambda state: self._toggle_callback(state, "BPShowBatteryTemp"),
      icon="warning.png"
    )

    # Show MADS beam toggle
    self._show_mads_beam = toggle_item(
      lambda: tr("Show MADS Beam"),
      lambda: tr("In MADS (steering only), draw a colored beam behind the confidence ball. Off: the ball itself takes the MADS color, as in sunnypilot."),
      initial_state=self._safe_get_bool(self._params, "BPShowMadsBeam"),
      callback=lambda state: self._toggle_callback(state, "BPShowMadsBeam"),
      icon=bp_list_icon("beam")
    )

    # Animate steering wheel toggle
    self._animate_steering_wheel = toggle_item(
      lambda: tr("Animate Steering Wheel"),
      lambda: tr("Rotate the steering wheel icon to match the current steering angle."),
      initial_state=self._safe_get_bool(self._params, "BPAnimateSteeringWheel"),
      callback=lambda state: self._toggle_callback(state, "BPAnimateSteeringWheel"),
      icon=bp_list_icon("animate_wheel")
    )

    self._show_wheel_hand = toggle_item(
      lambda: tr("Show Hand While You Steer"),
      lambda: tr("Draw a hand on the steering wheel icon while you turn the wheel yourself. Hands only resting on the wheel don't show it."),
      initial_state=self._safe_get_bool(self._params, "BPShowWheelHand"),
      callback=lambda state: self._toggle_callback(state, "BPShowWheelHand"),
      icon=bp_list_icon("animate_wheel")
    )

    # BluePilot: one theme selector for everything (8-Bit Racer + seasonal packs),
    # same entries and param as the MICI page — see theme_pack.selector_entries().
    # A dialog (not a button row) so any number of packs stays inside the item box.
    self._theme_entries = theme_pack.selector_entries()
    self._theme_dialog: MultiOptionDialog | None = None
    self._theme_action = ButtonAction(lambda: tr("SELECT"))
    self._theme_action.set_value(lambda: self._get_theme_display())
    self._theme_pack_btn = ListItem(
      lambda: tr("Theme"),
      description=lambda: tr("8-Bit Racer game view, or a seasonal theme pack (recolors the road and the wheel icon)."),
      action_item=self._theme_action,
      callback=self._select_theme,
      icon=bp_list_icon("theme"),
    )

    # Auto seasonal: date-driven pack during holiday weeks; the manual Theme
    # selection above still applies outside those windows.
    self._theme_auto_seasonal = toggle_item(
      lambda: tr("Auto Seasonal Theme"),
      lambda: tr("During a holiday week, switch to that seasonal theme pack automatically. Outside holiday weeks the Theme selection above applies."),
      initial_state=self._safe_get_bool(self._params, "BPThemeAutoSeasonal"),
      callback=lambda state: self._toggle_callback(state, "BPThemeAutoSeasonal"),
      icon=bp_list_icon("seasonal")
    )

    # BluePilot: Restore BP 6.0 presets and add a custom wheel/HEX picker.
    self._model_path_color_label = model_path_color_label(
      self._safe_get(self._params, MODEL_PATH_COLOR_PARAM, "Stock")
    )
    self._model_path_color = button_item(
      lambda: tr("Model Path Color"),
      lambda: self._model_path_color_label,
      lambda: tr("Choose a BluePilot 6.0 path color preset or create a custom color. " +
                 "Tesla Rainbow Mode and active theme packs take priority over custom colors."),
      callback=self._show_model_path_color_dialog,
    )
    self._model_path_color.set_icon(bp_list_icon("path_color"))
    # End BluePilot

    wheel_style_idx = int(ensure_steering_wheel_icon_style_initialized(self._params, SteeringWheelIconStyle.COMMA_3X))
    self._wheel_icon_style_btn = multiple_button_item(
      lambda: tr("Wheel Icon Style"),
      lambda: tr("Toggle wheel icon style between Comma 4 and Comma 3x wheel"),
      buttons=[lambda: tr("Comma 4"), lambda: tr("Comma 3x")],
      button_width=225,
      callback=self._set_wheel_icon_style,
      selected_index=wheel_style_idx,
      icon=bp_list_icon("wheel_style")
    )

    dm_style_idx = int(ensure_dm_icon_style_initialized(self._params, DMIconStyle.COMMA_3X))
    self._dm_icon_style_btn = multiple_button_item(
      lambda: tr("DM Icon Style"),
      lambda: tr("Toggle Driver Monitoring icon style between Comma 4 and Comma 3x"),
      buttons=[lambda: tr("Comma 4"), lambda: tr("Comma 3x")],
      button_width=225,
      callback=self._set_dm_icon_style,
      selected_index=dm_style_idx,
      icon="monitoring.png"
    )

    self._use_custom_sounds = toggle_item(
      lambda: tr("Use Custom Engage/Disengage Sounds"),
      lambda: tr("Replace the engage and disengage sounds with the selected sound pack."),
      initial_state=self._safe_get_bool(self._params, "BPUseCustomSounds"),
      callback=self._on_custom_sounds_toggled,
      icon=bp_list_icon("speaker")
    )

    custom_sound_idx = int(get_custom_sound_selection(self._params))
    self._custom_sound_selection_btn = multiple_button_item(
      lambda: tr("Engage/Disengage Sound"),
      lambda: tr("Choose the sound pack played when openpilot engages or disengages."),
      buttons=[lambda: tr("Comma 4"), lambda: tr("Comma 3x"), lambda: tr("Tesla")],
      button_width=225,
      callback=self._set_custom_sound_selection,
      selected_index=custom_sound_idx,
      icon=bp_list_icon("sound")
    )

    self._show_radar_tracks = toggle_item(
      lambda: tr("Show Radar Tracks"),
      lambda: tr("Mark additional radar returns with small rings. These may include roadside objects. Requires a source with multiple tracks."),
      initial_state=self._safe_get_bool(self._params, "BPShowRadarTracks"),
      callback=lambda state: self._toggle_callback(state, "BPShowRadarTracks"),
      icon=bp_list_icon("radar"),
    )

    # Ford radar lead overlay toggle
    self._show_ford_radar_overlay = toggle_item(
      lambda: tr("Show Radar Lead Overlay (Ford ACC)"),
      lambda: tr("Display chevron with lead vehicle info when using Ford stock ACC."),
      initial_state=self._safe_get_bool(self._params, "FordPrefShowRadarLeadOverlay"),
      callback=lambda state: self._toggle_callback(state, "FordPrefShowRadarLeadOverlay"),
      icon=bp_list_icon("radar")
    )

    # Ford radar overlay size selector (inline buttons like Driving Personality)
    try:
      overlay_size_idx = int(self._safe_get(self._params, "FordPrefRadarOverlaySize", 1))
    except (TypeError, ValueError):
      overlay_size_idx = 1
    self._radar_overlay_size_btn = multiple_button_item(
      lambda: tr("Radar Overlay Size"),
      lambda: tr("Set the size of the radar lead overlay chevron and info boxes."),
      buttons=[lambda: tr("Small"), lambda: tr("Medium"), lambda: tr("Large")],
      button_width=225,
      callback=self._set_overlay_size,
      selected_index=overlay_size_idx,
      icon=bp_list_icon("resize")
    )

    # Radar overlay style in the camera and plain views: the boxes, or the rendered world's tag beside the chevron
    self._radar_overlay_style_btn = multiple_button_item(
      lambda: tr("Radar Overlay Style"),
      lambda: tr("Boxes: three boxes under a large chevron. Tag: one small tag beside the lead chevron, as in the " +
                 "rendered world. The rendered world always uses the tag."),
      buttons=[lambda: tr("Boxes"), lambda: tr("Tag")],
      button_width=225,
      callback=self._set_overlay_style,
      selected_index=self._overlay_style_index(self._params),
      icon=bp_list_icon("radar")
    )

    # Hybrid battery status toggle
    self._show_hybrid_battery_status = toggle_item(
      lambda: tr("Show Hybrid/EV Battery Status"),
      self._vehicle_note("battery", lambda: tr("Display hybrid battery gauge with SOC, voltage, and amps.")),
      initial_state=self._safe_get_bool(self._params, "FordPrefHybridBatteryStatus"),
      callback=lambda state: self._toggle_callback(state, "FordPrefHybridBatteryStatus"),
      icon=bp_list_icon("ev_battery"),
      enabled=lambda: "battery" not in self._unsupported,
    )

    # Hybrid power flow toggle
    self._show_hybrid_power_flow = toggle_item(
      lambda: tr("Show Hybrid/EV Power Flow"),
      self._vehicle_note("power_flow", lambda: tr("Display power flow gauge showing throttle demand and regenerative braking.")),
      initial_state=self._safe_get_bool(self._params, "FordPrefHybridPowerFlow"),
      callback=lambda state: self._toggle_callback(state, "FordPrefHybridPowerFlow"),
      icon=bp_list_icon("power_flow"),
      enabled=lambda: "power_flow" not in self._unsupported,
    )

    # Hybrid drive gauge size selector (inline buttons: Small=1, Large=2)
    try:
      gauge_size_idx = int(self._safe_get(self._params, "FordPrefHybridDriveGaugeSize") or 1)
    except (TypeError, ValueError):
      gauge_size_idx = 1
    # Clamp old 3-tier values to new 2-tier range
    gauge_size_idx = min(gauge_size_idx, 2)
    # Ensure default is persisted so consumers read the correct value on first load
    try:
      if self._safe_get(self._params, "FordPrefHybridDriveGaugeSize") is None:
        self._params.put("FordPrefHybridDriveGaugeSize", str(gauge_size_idx))
    except UnknownKeyName:
      pass
    # Map 1/2 to button index 0/1
    self._hybrid_gauge_size_btn = multiple_button_item(
      lambda: tr("Hybrid/EV Gauge Size"),
      self._vehicle_note("power_flow", lambda: tr("Set the size of the battery and power flow gauges.")),
      buttons=[lambda: tr("Small"), lambda: tr("Large")],
      button_width=225,
      callback=self._set_hybrid_gauge_size,
      selected_index=gauge_size_idx - 1,
      icon=bp_list_icon("resize")
    )

    # Hybrid gauge style: Flat (horizontal bar + container) vs Arched (arch above torque bar)
    gauge_style_idx = _saved_choice(self._params, "FordPrefGaugeStyle", GaugeStyle)
    self._hybrid_gauge_style_btn = multiple_button_item(
      lambda: tr("Hybrid Gauge Style"),
      self._vehicle_note("power_flow", lambda: tr("Flat: horizontal bar in shared container. Arched: arch above torque bar " +
                                                  "(older style).")),
      buttons=[lambda: tr("Flat"), lambda: tr("Arched")],
      button_width=225,
      callback=self._set_hybrid_gauge_style,
      selected_index=gauge_style_idx,
      icon=bp_list_icon("gauge")
    )

    # Human turn detection toggle
    self._enable_human_turn_detection = toggle_item(
      lambda: tr("Enable Human Turn Detection"),
      lambda: tr("Enable detection of human-initiated turns."),
      initial_state=self._safe_get_bool(self._params, "enable_human_turn_detection_curv"),
      callback=lambda state: self._toggle_callback(state, "enable_human_turn_detection_curv"),
      icon=bp_list_icon("turn")
    )

    # Lane change factor high (float) — curvature-mode and angle-mode tune this independently
    self._lane_change_factor_high_curv = float_control_item(
      lambda: tr("Lane Change Factor High"),
      lambda: tr("Scales steering during a lane change (curvature control). Values <1.0 reduce it."),
      param="lane_change_factor_high_curv",
      min_value=0.5,
      max_value=1.0,
      step=0.05,
      icon=bp_list_icon("lane_change")
    )
    self._lane_change_factor_high_ang = float_control_item(
      lambda: tr("Lane Change Factor High"),
      lambda: tr("Scales steering during a lane change (angle control). Values >1.0 boost it."),
      param="lane_change_factor_high_ang",
      min_value=0.85,
      max_value=1.50,
      step=0.05,
      icon=bp_list_icon("lane_change")
    )

    self._disable_lane_change_under_speed = toggle_item(
      lambda: tr("Disable Lane Change Under Speed"),
      lambda: tr("Pause lateral control when blinker is on and below minimum speed."),
      initial_state=self._safe_get_bool(self._params, "BlinkerPauseLaneChange"),
      callback=self._on_blinker_pause_changed,
      icon=bp_list_icon("lc_pause")
    )

    self._blinker_min_speed = int_control_item(
      lambda: tr("Minimum Speed to Pause Lane Change"),
      lambda: tr("Below this speed, lateral control is paused when the blinker is active."),
      param="BlinkerMinLateralControlSpeed",
      min_value=5,
      max_value=50,
      step=1,
      icon=bp_list_icon("lc_min_speed")
    )

    # Enable lane positioning toggle
    self._enable_lane_positioning = toggle_item(
      lambda: tr("Enable Lane Positioning"),
      lambda: tr("Enable custom lane positioning controls."),
      initial_state=self._safe_get_bool(self._params, "enable_lane_positioning_curv"),
      callback=lambda state: self._toggle_callback(state, "enable_lane_positioning_curv"),
      icon=bp_list_icon("lane_position")
    )

    # Custom path offset (float, conditional on lane positioning)
    self._custom_path_offset = float_control_item(
      lambda: tr("In-Lane Offset"),
      lambda: tr("Adjust the in-lane offset (-0.5 to 0.5)."),
      param="custom_path_offset_curv",
      min_value=-0.5,
      max_value=0.5,
      step=0.05,
      enabled=lambda: self._safe_get_bool(self._params, "enable_lane_positioning_curv"),
      icon=bp_list_icon("lane_offset")
    )

    # Enable lanefull mode toggle (conditional on lane positioning)
    self._enable_lane_full_mode = toggle_item(
      lambda: tr("Enable Lanefull Mode"),
      lambda: self._lanefull_description(tr("Enable lanefull mode for lane positioning.")),
      initial_state=self._safe_get_bool(self._params, "enable_lane_full_mode_curv"),
      callback=lambda state: self._toggle_callback(state, "enable_lane_full_mode_curv"),
      enabled=lambda: self._safe_get_bool(self._params, "enable_lane_positioning_curv"),
      icon=bp_list_icon("lanefull")
    )

    # Custom profile toggle
    self._custom_profile = toggle_item(
      lambda: tr("Use Custom Tuning Profile"),
      lambda: tr("Enable custom tuning profile settings."),
      initial_state=self._safe_get_bool(self._params, "custom_profile_curv"),
      callback=lambda state: self._toggle_callback(state, "custom_profile_curv"),
      icon=bp_list_icon("sliders")
    )

    # Predicted curvature blend ratio high (float, conditional on custom profile)
    self._pc_blend_ratio_high_C = float_control_item(
      lambda: tr("Predicted Curvature Blend Ratio High"),
      lambda: tr("Adjust the high curvature blend ratio (0.0-1.0)."),
      param="pc_blend_ratio_high_C_UI_curv",
      min_value=0.0,
      max_value=1.0,
      step=0.05,
      enabled=lambda: self._safe_get_bool(self._params, "custom_profile_curv"),
      icon=bp_list_icon("blend_high")
    )

    # Predicted curvature blend ratio low (float, conditional on custom profile)
    self._pc_blend_ratio_low_C = float_control_item(
      lambda: tr("Predicted Curvature Blend Ratio Low"),
      lambda: tr("Adjust the low curvature blend ratio (0.0-1.0)."),
      param="pc_blend_ratio_low_C_UI_curv",
      min_value=0.0,
      max_value=1.0,
      step=0.05,
      enabled=lambda: self._safe_get_bool(self._params, "custom_profile_curv"),
      icon=bp_list_icon("blend_low")
    )

    # Centering PID gain — curv-mode lane positioning only (only effective when custom_profile_curv is on).
    # Angle mode's centering trim was removed; see lateral_angle_ext.py docstring.
    self._lc_pid_gain = float_control_item(
      lambda: tr("Centering PID gain"),
      lambda: tr("PID gain for the curvature-mode centering controller (only effective when 'custom profile' is enabled)."),
      param="LC_PID_gain_UI_curv",
      min_value=0.0,
      max_value=50.0,
      step=0.5,
      icon=bp_list_icon("pid")
    )

    # 12V battery limit (float)
    self._vbatt_pause_charging = float_control_item(
      lambda: tr("12V Battery Limit"),
      lambda: tr("Set the 12V battery charging pause limit (11.0-14.0V)."),
      param="vbatt_pause_charging",
      min_value=11.0,
      max_value=14.0,
      step=0.1,
      suffix="V",
      icon=bp_list_icon("battery_12v")
    )

    # UI Debug Logging toggle
    self._ui_debug_log = toggle_item(
      lambda: tr("UI Debug Logging"),
      lambda: tr("Log UI state transitions for diagnosing rendering issues on device."),
      initial_state=self._safe_get_bool(self._params, "BPUIDebugLog"),
      callback=lambda state: self._toggle_callback(state, "BPUIDebugLog"),
      icon=bp_list_icon("debug")
    )

    # Connect backend selector (Comma Connect / Konik Stable / Offline Mode)
    self._connect_backend_dialog: MultiOptionDialog | None = None
    self._connect_backend_action = ButtonAction(lambda: tr("SELECT"))
    self._connect_backend_action.set_value(lambda: self._get_connect_backend_display())
    self._connect_backend_btn = ListItem(
      lambda: tr("Connect Backend"),
      description=lambda: tr("Comma Connect uses stock servers. Konik Stable sends routes to stable.konik.ai (dongle ID switches automatically). " +
                             "Offline Mode points at unreachable hosts so uploads never succeed. Reboot to apply."),
      action_item=self._connect_backend_action,
      callback=self._select_connect_backend,
      icon=bp_list_icon("connect_backend"),
    )

    # Restore cached dongle ID — recovery for a device left unregistered by a backend
    # switch (e.g. a pre-existing Konik registration from before this menu existed).
    self._restore_dongle_action = ButtonAction(lambda: tr("RESTORE"), enabled=self._has_recoverable_dongle_id)
    self._restore_dongle_action.set_value(lambda: self._get_recoverable_dongle_id_preview())
    self._restore_dongle_btn = ListItem(
      lambda: tr("Restore Cached Dongle ID"),
      description=lambda: tr("If switching backends left this device unregistered, restore a previously registered ID found cached here. " +
                             "Only enabled when one is found."),
      action_item=self._restore_dongle_action,
      callback=self._restore_dongle_id,
      icon=bp_list_icon("restore_id"),
    )

    # Lane line feedback trim — toggle + tuning floats
    # Primary lateral actuator: curvature-primary (historical) vs angle-primary (experimental)
    primary_lat_idx = _saved_choice(self._params, "FordPrefLateralControl", PrimaryLateralControl)
    self._primary_lateral_control_btn = multiple_button_item(
      lambda: tr("Primary Control Variable"),
      lambda: tr("Curvature matches the existing strategy. Angle uses path_angle as the main actuator (in development)."),
      buttons=[lambda: tr("Curvature"), lambda: tr("Angle")],
      button_width=225,
      callback=self._set_primary_lateral_control,
      selected_index=primary_lat_idx,
      icon=bp_list_icon("control_choice")
    )
    self._low_speed_curv_factor = float_control_item(
      lambda: tr("Low Speed Adjustment Factor"),
      lambda: tr("Scales the low-speed steering response in angle mode. Adjust for personal feel. Default 1.0."),
      param="FordLowSpeedFactor_ang",
      min_value=0.5,
      max_value=1.5,
      step=0.01,
      icon=bp_list_icon("speed_low")
    )
    self._high_speed_curv_factor = float_control_item(
      lambda: tr("High Speed Adjustment Factor"),
      lambda: tr("Scales the high-speed steering response in angle mode. Adjust for personal feel. Default 1.0."),
      param="FordHighSpeedFactor_ang",
      min_value=0.5,
      max_value=1.5,
      step=0.01,
      icon=bp_list_icon("speed_high")
    )
    self._high_speed_dampening = float_control_item(
      lambda: tr("High Speed Low Curve Adjustment Factor"),
      lambda: tr("Tune adjustment factor for low curve straightaways (highways) at high speeds. If oversteering, reduce. If understeering, increase"),
      param="FordHighSpeedDampening_ang",
      min_value=0.25,
      max_value=1.25,
      step=0.01,
      icon=bp_list_icon("gentle_curve")
    )

    # Lane centering trim — angle mode's "advanced lane positioning" (curvature-domain trim,
    # see lane_center_trim.py). Mirrors the curv-mode items below, one-to-one, but scoped to
    # its own _ang params.
    self._enable_lane_positioning_ang = toggle_item(
      lambda: tr("Enable Lane Positioning"),
      lambda: tr("Nudge the vehicle toward true lane-line center (plus optional bias) while in angle-primary control."),
      initial_state=self._safe_get_bool(self._params, "enable_lane_positioning_ang"),
      callback=lambda state: self._toggle_callback(state, "enable_lane_positioning_ang"),
      icon=bp_list_icon("lane_position")
    )
    self._enable_lane_full_mode_ang = toggle_item(
      lambda: tr("Enable Lanefull Mode"),
      lambda: self._lanefull_description(
        tr("Center on the lane lines when they can be trusted. Off: lane positioning applies only the In-Lane Offset to the model's path.")),
      initial_state=self._safe_get_bool(self._params, "enable_lane_full_mode_ang"),
      callback=lambda state: self._toggle_callback(state, "enable_lane_full_mode_ang"),
      enabled=lambda: self._safe_get_bool(self._params, "enable_lane_positioning_ang"),
      icon=bp_list_icon("lanefull")
    )
    self._custom_path_offset_ang = float_control_item(
      lambda: tr("In-Lane Offset"),
      lambda: tr("Adjust the in-lane offset (-0.5 to 0.5)."),
      param="custom_path_offset_ang",
      min_value=-0.5,
      max_value=0.5,
      step=0.01,
      enabled=lambda: self._safe_get_bool(self._params, "enable_lane_positioning_ang"),
      icon=bp_list_icon("lane_offset")
    )
    self._lane_centering_strength_ang = float_control_item(
      lambda: tr("Lane Centering Strength"),
      lambda: tr("How much authority the lane centering trim has vs. the model's own path (0.0-1.0)."),
      param="lane_centering_strength_ang",
      min_value=0.0,
      max_value=1.0,
      step=0.05,
      enabled=lambda: self._safe_get_bool(self._params, "enable_lane_positioning_ang"),
      icon=bp_list_icon("lane_strength")
    )

    # How this Ford is steered: level, why, the steering module's part numbers, how the car was matched
    self._lateral_support = support_row(None)
    self._lateral_support_item = text_item(
      lambda: tr("Steering Support"),
      lambda: self._lateral_support[0],
      lambda: self._lateral_support[1],
    )
    self._lateral_support_item.set_icon(bp_list_icon("steering_support"))

    # BluePilot: Database Tuning, firmware control in the code (bluepilot_lateral params/manifest.py FordPrefFirmwareLateral);
    # its name and default are the library's. Read at car start; with it on and the module in the database, BluePilot's
    # lateral tuning below is not used (grayed out)
    self._firmware_lateral = toggle_item(
      lambda: tr(setting_label("FordPrefFirmwareLateral")),
      lambda: self._firmware_lateral_description(),
      initial_state=self._safe_get_bool(self._params, "FordPrefFirmwareLateral"),
      callback=lambda state: self._toggle_callback(state, "FordPrefFirmwareLateral"),
      icon=bp_list_icon("database"),
      enabled=ui_state.is_offroad,  # read at car start: changed offroad only
    )

    # Disable BP lateral control toggle
    self._disable_BP_lat = toggle_item(
      lambda: tr("Disable BP Lateral Control"),
      lambda: self._offroad_only_description("disable_BP_lat_UI"),
      initial_state=self._safe_get_bool(self._params, "disable_BP_lat_UI"),
      callback=lambda state: self._toggle_callback(state, "disable_BP_lat_UI"),
      icon=bp_list_icon("wheel_off"),
      enabled=ui_state.is_offroad,  # read at car start: changed offroad only
    )

    # Bypass BP longitudinal control toggle (use stock long logic)
    self._disable_BP_long = toggle_item(
      lambda: tr("Bypass BP Longitudinal Control"),
      lambda: tr("Use stock longitudinal logic instead of BluePilot TTC/coasting tuning."),
      initial_state=self._safe_get_bool(self._params, "disable_BP_long_UI"),
      callback=lambda state: self._toggle_callback(state, "disable_BP_long_UI"),
      icon=bp_list_icon("bypass")
    )

    # Disable downhill compensation toggle
    self._disable_dowhill_comp = toggle_item(
      lambda: tr("Disable Downhill Compensation"),
      lambda: tr("Disable pitch-based brake/gas compensation when going downhill."),
      initial_state=self._safe_get_bool(self._params, "disable_downhill_comp_UI"),
      callback=lambda state: self._toggle_callback(state, "disable_downhill_comp_UI"),
      icon=bp_list_icon("downhill_off")
    )

    # Regen coasting: gentle decel through regen like stock Ford ACC; read at car init
    self._regen_blend = toggle_item(
      lambda: tr("Regen Coasting (Stock-Like Decel Experimental)"),
      self._vehicle_note("regen", lambda: tr("Slow with regen like stock Ford ACC; friction brakes only for firmer braking. Applies after a restart.")),
      initial_state=self._safe_get_bool(self._params, "BPLongRegenBlend"),
      callback=lambda state: self._toggle_callback(state, "BPLongRegenBlend"),
      icon=bp_list_icon("power_flow"),
      enabled=lambda: "regen" not in self._unsupported,
    )

    # Show lateral control mode overlay toggle
    self._show_lateral_control = toggle_item(
      lambda: tr("Show Lateral Control Mode"),
      lambda: tr("Display the lateral control mode overlay on the steering wheel icon."),
      initial_state=self._safe_get_bool(self._params, "BpShowLateralControl"),
      callback=lambda state: self._toggle_callback(state, "BpShowLateralControl"),
      icon=bp_list_icon("wheel_mode")
    )

    # the quiet note at the steering module's limit (#658)
    self._show_steer_at_limit = toggle_item(
      lambda: tr("Show Steering at Limit"),
      lambda: tr("Show a small, silent \"Steering at Limit\" note when the steering module is at its torque limit in a " +
                 "curve but the car is still making the turn. Some modules reach the limit in most curves. Turn Exceeds " +
                 "Steering Limit still sounds when the car runs wide."),
      initial_state=self._safe_get_bool(self._params, "BPShowSteerAtLimit"),
      callback=lambda state: self._toggle_callback(state, "BPShowSteerAtLimit"),
      icon=bp_list_icon("steering_support")
    )

    # Preferred WiFi Network selector
    self._preferred_network_action = ButtonAction(lambda: tr("SELECT"))
    self._preferred_network_action.set_value(lambda: self._get_preferred_network_display())
    self._preferred_network_btn = ListItem(
      lambda: tr("Preferred WiFi Network"),
      description=lambda: tr("Automatically connect to this network when available"),
      action_item=self._preferred_network_action,
      callback=self._select_preferred_network,
      icon=bp_list_icon("preferred_wifi"),
    )

    # Clear model runner cache (ModelRunnerTypeCache + ModelManager_ActiveBundle) and reboot
    self._clear_model_cache_btn = button_item(
      lambda: tr("Clear Crashed Model"),
      lambda: tr("CLEAR"),
      lambda: tr("Clear crashed model runner cache and reboot. Fixes 'Communication Issue' if modeld fails to start."),
      callback=self._clear_model_cache
    )
    self._clear_model_cache_btn.set_icon(bp_list_icon("clear_model"))

    # Report Firmware Status: the steering module's part numbers to the BluePilot developers (fw_status/report.py).
    # Shown for Fords only (_update_toggles); the send runs on its own thread and its outcome opens a dialog.
    self._fw_report_thread: threading.Thread | None = None
    self._fw_report_result: tuple[bool, str] | None = None
    self._fw_report_action = ButtonAction(lambda: tr("REPORT"), enabled=lambda: self._fw_report_thread is None)
    self._fw_report_action.set_value(lambda: tr("Sending...") if self._fw_report_thread is not None else "")
    self._fw_report_btn = ListItem(
      lambda: tr("Report Firmware Status"),
      description=lambda: tr("Sends this car's steering module part numbers, the other modules' software numbers, the " +
                             "fingerprint, the first 12 characters of the VIN and this device's dongle ID to the BluePilot " +
                             "developers, to check them against BluePilot's firmware tuning tables. The car must have been " +
                             "turned on since this device started."),
      action_item=self._fw_report_action,
      callback=self._report_fw_status
    )
    # the same report under the Database Tuning heading (#807): its own row, the one call site and state above
    self._fw_report_db_action = ButtonAction(lambda: tr("REPORT"), enabled=lambda: self._fw_report_thread is None)
    self._fw_report_db_action.set_value(lambda: tr("Sending...") if self._fw_report_thread is not None else "")
    self._fw_report_db_btn = ListItem(
      lambda: tr("Report Firmware Status"),
      description=lambda: self._fw_report_btn.description,
      action_item=self._fw_report_db_action,
      callback=self._report_fw_status
    )

    # Update Database: the database published for this build (bluepilot/system/database_update.py), only while the car is
    # off; it runs on its own thread and its outcome opens a dialog. Under the Database Tuning heading
    self._database = database_row(None)
    self._database_update_thread: threading.Thread | None = None
    self._database_update_result: tuple[str, str] | None = None
    self._update_database_action = ButtonAction(
      lambda: tr("UPDATE"), enabled=lambda: self._database_update_thread is None and ui_state.is_offroad())
    self._update_database_action.set_value(lambda: tr("Updating...") if self._database_update_thread is not None else "")
    self._update_database_btn = ListItem(
      lambda: tr("Update Database"),
      description=lambda: tr("Downloads the newest Database Tuning database for this BluePilot version, only while the car " +
                             "is off. It is checked before it is kept, and applies at the next car start.") + " " + self._database[1],
      action_item=self._update_database_action,
      callback=self._update_database,
      icon=bp_list_icon("database"),
    )

    # BluePilot: reset menu layout — collapses all sections, fixing overlap glitch without reboot.
    self._reset_menu_btn = button_item(
      lambda: tr("Reset Menu Layout"),
      lambda: tr("RESET"),
      lambda: tr("Collapse all sections to fix overlapping items. Use this if the menu looks broken."),
      callback=lambda: self._scroller.show_event()
    )
    self._reset_menu_btn.set_icon(bp_list_icon("reset_layout"))
    # End BluePilot

    # BluePilot: collapsible section groups — all start collapsed when the menu opens, and one is open
    # at a time (opening one closes the others and scrolls it to the top).
    sp_icons = "../../sunnypilot/selfdrive/assets/offroad/"

    def _section(title: str, subtitle: str, icon: str, items: list) -> list:
      header = CollapsibleSectionHeader(title, subtitle=subtitle, icon=icon)
      header.set_items(items)
      header.set_toggle_callback(self._on_section_toggled)
      self._section_headers.append(header)
      return [header] + items

    # Angle Tuning: nested collapsible sub-section, angle-mode-only tuning items
    angle_items = [
      self._low_speed_curv_factor,
      self._high_speed_curv_factor,
      self._high_speed_dampening,
      self._lane_change_factor_high_ang,
      self._enable_lane_positioning_ang,
      self._enable_lane_full_mode_ang,
      self._custom_path_offset_ang,
      self._lane_centering_strength_ang,
    ]
    angle_header = CollapsibleSectionHeader(tr("Angle Tuning"), icon=bp_icon("angle"))
    angle_header.set_items(angle_items)
    self._angle_header = angle_header

    # Curvature Tuning: nested collapsible sub-section, curvature-mode-only tuning items
    curv_items = [
      self._enable_human_turn_detection,
      self._lane_change_factor_high_curv,
      self._enable_lane_positioning,
      self._custom_path_offset,
      self._enable_lane_full_mode,
      self._custom_profile,
      self._pc_blend_ratio_high_C,
      self._pc_blend_ratio_low_C,
      self._lc_pid_gain,
    ]
    curv_header = CollapsibleSectionHeader(tr("Curvature Tuning"), icon=bp_icon("curvature"))
    curv_header.set_items(curv_items)
    self._curv_header = curv_header

    # Lateral Tuning: outer section. Disable toggle and mode selector up top, then mode-agnostic
    # lane-change items, then the two nested sub-sections (always visible, grayed by mode above).
    # Database Tuning: nested collapsible sub-section, its subtitle the database the car ran at its last start
    # (ford_lateral_support.database_row, _update_toggles); the setting, Update Database and Report Firmware Status (the
    # Vehicle section keeps its own)
    database_items = [
      self._firmware_lateral,
      self._update_database_btn,
      self._fw_report_db_btn,
    ]
    database_header = CollapsibleSectionHeader(tr("Database Tuning"), subtitle=self._database[0], icon=bp_icon("database"))
    database_header.set_items(database_items)
    self._database_header = database_header

    lateral_items = [
      self._lateral_support_item,
      self._disable_BP_lat,
      self._primary_lateral_control_btn,
      self._disable_lane_change_under_speed,
      self._blinker_min_speed,
      self._show_lateral_control,
      self._show_steer_at_limit,
    ]
    lateral_header = CollapsibleSectionHeader(tr("Lateral Tuning"), subtitle=tr("Steering support, Database Tuning, lane changes"),
                                              icon=sp_icons + "icon_lateral.png")
    lateral_header.set_items(lateral_items + [database_header, angle_header, curv_header])
    lateral_header.set_nested_headers([database_header, angle_header, curv_header])
    lateral_header.set_toggle_callback(self._on_section_toggled)
    self._section_headers.append(lateral_header)
    self._lateral_header = lateral_header

    lateral_section = ([lateral_header, lateral_items[0], database_header] + database_items + lateral_items[1:] +
                       [angle_header] + angle_items + [curv_header] + curv_items)

    vehicle_section = _section(tr("Vehicle"), tr("Pinion yaw sensor, car GPS, dash brightness, DC charge screen, radar leads, 12V battery"),
                               sp_icons + "icon_vehicle.png", [
      self._steer_angle_curvature,
      self._car_gps,
      self._cabin_brightness,
      self._dc_charge_screen,
      self._canfd_radar_leads,
      self._vbatt_pause_charging,
      self._fw_report_btn,
    ])
    self._vehicle_header = vehicle_section[0]

    return (
      _section(tr("System"), tr("Wi-Fi, connect backend, model cache"), "icons/settings.png", [
        self._preferred_network_btn,
        self._clear_model_cache_btn,
        self._ui_debug_log,
        self._connect_backend_btn,
        self._restore_dongle_btn,
        self._reset_menu_btn,
      ]) +
      vehicle_section +
      _section(tr("BlueCruise Emulation"), tr("Cluster display, blinker hold, one-tap lane changes"), bp_icon("cluster"), [
        self._show_hands_free_ui,
        self._lane_change_cluster,
        self._blinker_hold,
        self._lane_change_on_tap,
      ]) +
      _section(tr("Audio"), tr("Engage and disengage sounds"), bp_icon("speaker"), [
        self._use_custom_sounds,
        self._custom_sound_selection_btn,
      ]) +
      _section(tr("Driving View"), tr("Minimal view, rendered road, lead car"), "icons/road.png", [
        self._hide_camera_view,
        self._driving_scene_btn,
        self._scene_scenery,
        self._scene_sky_btn,
        self._scene_road_motion,
        self._scene_dashed_lines,
        self._scene_lead_vehicle,
        self._scene_ground,
        self._scene_map_roads,
      ]) +
      _section(tr("Visuals"), tr("Theme, gauges, overlays"), sp_icons + "icon_visuals.png", [
        self._hide_onroad_border,
        self._disable_lane_line_status_color,
        self._park_sensors,
        self._theme_pack_btn,
        self._theme_auto_seasonal,
        self._model_path_color,
        self._rainbow_lane_lines,
        self._show_blindspot,
        self._lane_change_anim,
        self._show_brake_status,
        self._show_confidence_ball,
        self._show_mads_beam,
        self._show_battery_temp,
        self._animate_steering_wheel,
        self._show_wheel_hand,
        self._wheel_icon_style_btn,
        self._dm_icon_style_btn,
        self._show_ford_radar_overlay,
        self._radar_overlay_size_btn,
        self._radar_overlay_style_btn,
        self._show_radar_tracks,
        self._show_hybrid_battery_status,
        self._show_hybrid_power_flow,
        self._hybrid_gauge_size_btn,
        self._hybrid_gauge_style_btn,
      ]) +
      _section(tr("Longitudinal Tuning"), tr("BP long control, downhill"), "icons/speed_limit.png", [
        self._disable_BP_long,
        self._disable_dowhill_comp,
        self._regen_blend,
      ]) +
      lateral_section
    )
    # End BluePilot

  def _vehicle_note(self, kind: str, description: Callable[[], str]) -> Callable[[], str]:
    """Explain where the last fingerprinted vehicle cannot use a setting."""
    return lambda: f"{tr('Not supported on this vehicle.')} {description()}" if kind in self._unsupported else description()

  def _on_section_toggled(self, header: CollapsibleSectionHeader) -> None:
    """One section open at a time; bring the one just opened to the top of the list."""
    if not header.expanded:
      return
    for other in self._section_headers:
      if other is not header and other.expanded:
        other.collapse()
    self._scroller.scroll_to(header)

  def _get_float_param(self, param: str, default: float) -> float:
    """Get float parameter value."""
    try:
      return float(self._params.get(param, return_default=True))
    except (TypeError, ValueError):
      return default

  def _lanefull_description(self, text: str) -> str:
    return f"<b>{tr('Off while Blendful is on.')}</b><br><br>{text}" if self._blendful_locked else text

  def _toggle_callback(self, state: bool, param: str):
    """Handle toggle state changes."""
    try:
      self._params.put_bool(param, state)
    except UnknownKeyName:
      pass  # Param not available in dev environment
    self._update_toggles(just_toggled={param: state})
    # BluePilot: a setting read only at car start (who steers, the pinion source) applies at the next start: say so
    notice = restart_notice(param, ui_state.started)
    if notice is not None:
      gui_app.push_widget(ConfirmDialogBP(f"<h1>{tr(notice[0])}</h1><br><p>{tr(notice[1])}</p>", tr("OK"), cancel_text="",
                                        rich=True))
    # End BluePilot

  def _get_connect_backend_display(self) -> str:
    try:
      from bluepilot.backend_switch import backend_label, get_connect_backend
      return backend_label(get_connect_backend(self._params))
    except Exception:
      return tr("Comma Connect")

  def _select_connect_backend(self):
    from bluepilot.backend_switch import BACKEND_LABELS, BACKENDS, get_connect_backend

    options = [BACKEND_LABELS[b] for b in BACKENDS]
    current = self._get_connect_backend_display()
    try:
      prev_idx = BACKENDS.index(get_connect_backend(self._params))
    except ValueError:
      prev_idx = 0

    def handle_selection(result):
      if result == DialogResult.CONFIRM and self._connect_backend_dialog is not None:
        selection = self._connect_backend_dialog.selection
        try:
          idx = options.index(selection)
        except ValueError:
          idx = 0
        if idx != prev_idx:
          try:
            self._params.put("BPConnectBackend", idx)
          except UnknownKeyName:
            pass
          self._connect_backend_action.set_value(self._get_connect_backend_display())
          dialog = ConfirmDialogBP(tr("Server change requires a reboot to take effect. Reboot now?"),
                                 tr("Reboot"), callback=self._handle_connect_backend_reboot)
          gui_app.push_widget(dialog)
        else:
          self._connect_backend_action.set_value(self._get_connect_backend_display())
      self._connect_backend_dialog = None

    self._connect_backend_dialog = MultiOptionDialog(
      tr("Select Connect Backend"),
      options,
      current,
      callback=handle_selection
    )
    gui_app.push_widget(self._connect_backend_dialog)

  def _handle_connect_backend_reboot(self, result):
    if result == DialogResult.CONFIRM:
      self._params.put_bool("DoReboot", True)

  def _get_recoverable_dongle_id(self) -> str | None:
    try:
      from bluepilot.backend_switch import find_recoverable_dongle_id
      return find_recoverable_dongle_id(self._params)
    except Exception:
      return None

  def _has_recoverable_dongle_id(self) -> bool:
    return self._get_recoverable_dongle_id() is not None

  def _get_recoverable_dongle_id_preview(self) -> str:
    candidate = self._get_recoverable_dongle_id()
    if candidate is None:
      return ""
    return f"{candidate[:6]}…{candidate[-4:]}" if len(candidate) > 12 else candidate

  def _restore_dongle_id(self):
    candidate = self._get_recoverable_dongle_id()
    if candidate is None:
      return

    def handle_confirm(result: DialogResult):
      if result == DialogResult.CONFIRM:
        try:
          from bluepilot.backend_switch import restore_cached_dongle_id
          restore_cached_dongle_id(self._params, candidate)
        except Exception:
          cloudlog.exception("bp_dongle_id_recovery_ui failed")
          return
        dialog = ConfirmDialogBP(tr("Dongle ID restored. Reboot now to apply?"),
                               tr("Reboot"), callback=self._handle_connect_backend_reboot)
        gui_app.push_widget(dialog)

    preview = self._get_recoverable_dongle_id_preview()
    dialog = ConfirmDialogBP(tr("Restore cached dongle ID {preview}? This overwrites the current (unregistered) device ID.").format(preview=preview),
                           tr("Restore"), callback=handle_confirm)
    gui_app.push_widget(dialog)

  def _on_blinker_pause_changed(self, state: bool) -> None:
    self._toggle_callback(state, "BlinkerPauseLaneChange")
    self._blinker_min_speed.action_item.set_enabled(state)

  def _update_toggles(self, just_toggled: dict[str, bool] | None = None):
    """Update toggle states from params. just_toggled: {param: value} for params we just wrote (avoids refresh race)."""
    ui_state.update_params()
    fresh = just_toggled or {}
    # Report Firmware Status: Fords only (the car last fingerprinted)
    self._vehicle_header.set_item_visible(self._fw_report_btn, ui_state.CP is not None and str(ui_state.CP.brand) == "ford")
    self._database_header.set_item_visible(self._fw_report_db_btn, ui_state.CP is not None and str(ui_state.CP.brand) == "ford")

    self._unsupported = {kind for kind, supported in (("battery", battery_supported(ui_state.CP)),
                                                      ("regen", regen_supported(ui_state.CP)),
                                                      ("power_flow", power_flow_supported(ui_state.CP)),
                                                      ("cluster", cluster_display_supported(ui_state.CP)),
                                                      ("blinker_hold", blinker_hold_supported(ui_state.CP)),
                                                      ("cabin_brightness", cabin_brightness_supported(ui_state.CP)),
                                                      ("canfd_radar", canfd_radar_supported(ui_state.CP)),
                                                      ("dc_charge", dc_charge_supported(ui_state.CP))) if not supported}

    # Refresh toggles from params to mirror external changes (use fresh for params we just wrote)
    for key, item in self._refresh_toggles:
      state = fresh[key] if key in fresh else self._safe_get_bool(ui_state.params, key)
      item.action_item.set_state(state)
    # While Blendful runs, both Lanefull toggles show off and are locked (enabled states below); nothing is written
    self._blendful_locked = blendful_running()
    if self._blendful_locked:
      self._enable_lane_full_mode.action_item.set_state(False)
      self._enable_lane_full_mode_ang.action_item.set_state(False)

    wheel_style_idx = int(get_steering_wheel_icon_style(ui_state.params, SteeringWheelIconStyle.COMMA_3X))
    self._wheel_icon_style_btn.action_item.set_selected_button(wheel_style_idx)
    dm_style_idx = int(get_dm_icon_style(ui_state.params, DMIconStyle.COMMA_3X))
    self._dm_icon_style_btn.action_item.set_selected_button(dm_style_idx)
    custom_sound_idx = int(get_custom_sound_selection(ui_state.params))
    self._custom_sound_selection_btn.action_item.set_selected_button(custom_sound_idx)
    custom_sounds_enabled = fresh.get(
      "BPUseCustomSounds", self._safe_get_bool(ui_state.params, "BPUseCustomSounds")
    )
    self._custom_sound_selection_btn.action_item.set_enabled(
      custom_sounds_enabled
    )

    # Update button enabled states
    self._radar_overlay_size_btn.action_item.set_enabled(self._safe_get_bool(ui_state.params, "FordPrefShowRadarLeadOverlay"))
    try:
      overlay_idx = int(self._safe_get(ui_state.params, "FordPrefRadarOverlaySize", 1))
    except (TypeError, ValueError):
      overlay_idx = 1
    self._radar_overlay_size_btn.action_item.set_selected_button(overlay_idx)
    self._radar_overlay_style_btn.action_item.set_enabled(self._safe_get_bool(ui_state.params, "FordPrefShowRadarLeadOverlay"))
    self._radar_overlay_style_btn.action_item.set_selected_button(self._overlay_style_index(ui_state.params))
    # Hybrid gauge size and style: enable only when power flow gauge is enabled (NOT battery status)
    self._hybrid_gauge_size_btn.action_item.set_enabled(
      lambda: "power_flow" not in self._unsupported and self._safe_get_bool(ui_state.params, "FordPrefHybridPowerFlow")
    )
    self._hybrid_gauge_style_btn.action_item.set_enabled(
      lambda: "power_flow" not in self._unsupported and self._safe_get_bool(ui_state.params, "FordPrefHybridPowerFlow")
    )
    try:
      gauge_size = int(self._safe_get(ui_state.params, "FordPrefHybridDriveGaugeSize") or 1)
    except (TypeError, ValueError):
      gauge_size = 1
    gauge_size = min(gauge_size, 2)  # Clamp old 3-tier values
    self._hybrid_gauge_size_btn.action_item.set_selected_button(gauge_size - 1)
    style_idx = _saved_choice(ui_state.params, "FordPrefGaugeStyle", GaugeStyle)
    self._hybrid_gauge_style_btn.action_item.set_selected_button(style_idx)
    plat_idx = _saved_choice(ui_state.params, "FordPrefLateralControl", PrimaryLateralControl)
    self._primary_lateral_control_btn.action_item.set_selected_button(plat_idx)
    custom_prof = fresh["custom_profile_curv"] if "custom_profile_curv" in fresh else self._safe_get_bool(ui_state.params, "custom_profile_curv")
    lane_pos = (fresh["enable_lane_positioning_curv"] if "enable_lane_positioning_curv" in fresh
                else self._safe_get_bool(ui_state.params, "enable_lane_positioning_curv"))
    lane_pos_ang = (fresh["enable_lane_positioning_ang"] if "enable_lane_positioning_ang" in fresh
                    else self._safe_get_bool(ui_state.params, "enable_lane_positioning_ang"))
    pause_lc = fresh["BlinkerPauseLaneChange"] if "BlinkerPauseLaneChange" in fresh else self._safe_get_bool(ui_state.params, "BlinkerPauseLaneChange")
    # BluePilot: firmware control steered this car at its last start: none of BluePilot's lateral tuning is used
    tuning = not self._tuning_grayed(fresh)
    is_angle = tuning and (plat_idx == PrimaryLateralControl.angle)
    is_curv = tuning and not is_angle
    self._primary_lateral_control_btn.action_item.set_enabled(tuning)
    self._steer_angle_curvature.action_item.set_enabled(
      lambda: tuning and self._pinion_yaw_sensor_supported() and ui_state.is_offroad())
    support = self._safe_get(ui_state.params, SUPPORT_PARAM)
    self._lateral_support = support_row(support)
    self._database = database_row(support)
    self._database_header.set_subtitle(self._database[0])
    database_tuning = fresh.get("FordPrefFirmwareLateral", self._safe_get_bool(ui_state.params, "FordPrefFirmwareLateral"))
    self._steering_db_card.set_visible(database_tuning)
    if database_tuning:
      self._steering_db_card.set_view(steering_database.view(support, True), ui_state.is_metric)
    # Lane changes on the cluster need the BlueCruise UI
    hands_free = fresh.get("send_hands_free_cluster_msg", self._safe_get_bool(ui_state.params, "send_hands_free_cluster_msg"))
    self._lane_change_cluster.action_item.set_enabled(hands_free and "cluster" not in self._unsupported)
    # One-tap lane changes need the blinker held
    hold = fresh.get("BPLaneChangeBlinkerHold", self._safe_get_bool(ui_state.params, "BPLaneChangeBlinkerHold"))
    self._lane_change_on_tap.action_item.set_enabled(hold and "blinker_hold" not in self._unsupported)
    # Conditional on BlinkerPauseLaneChange
    self._blinker_min_speed.action_item.set_enabled(pause_lc)
    # Driving View: the scene picker needs the minimal view, and the rendered world's parts need the Rendered scene
    minimal = fresh["BPHideCameraView"] if "BPHideCameraView" in fresh else self._safe_get_bool(ui_state.params, "BPHideCameraView")
    scene = self._get_driving_scene(ui_state.params)
    self._driving_scene_btn.action_item.set_selected_button(scene)
    self._driving_scene_btn.action_item.set_enabled(minimal)
    for item in (self._scene_road_motion, self._scene_dashed_lines, self._scene_lead_vehicle):
      item.action_item.set_enabled(minimal and scene == DRIVING_SCENE_RENDERED)
    rendered = minimal and scene == DRIVING_SCENE_RENDERED
    scenery = fresh["BPSceneScenery"] if "BPSceneScenery" in fresh else self._safe_get_bool(ui_state.params, "BPSceneScenery")
    self._scene_scenery.action_item.set_enabled(rendered)
    self._scene_ground.action_item.set_enabled(rendered and not scenery)
    self._scene_sky_btn.action_item.set_selected_button(self._get_scene_sky(ui_state.params))
    self._scene_sky_btn.action_item.set_enabled(rendered and scenery)
    self._scene_map_roads.action_item.set_enabled(rendered)
    # Angle-mode items: always visible (Angle Tuning section), grayed out when curvature mode is active
    self._low_speed_curv_factor.action_item.set_enabled(is_angle)
    self._high_speed_curv_factor.action_item.set_enabled(is_angle)
    self._high_speed_dampening.action_item.set_enabled(is_angle)
    self._lane_change_factor_high_ang.action_item.set_enabled(is_angle)
    self._enable_lane_positioning_ang.action_item.set_enabled(is_angle)
    self._enable_lane_full_mode_ang.action_item.set_enabled(is_angle and lane_pos_ang and not self._blendful_locked)
    self._custom_path_offset_ang.action_item.set_enabled(is_angle and lane_pos_ang)
    self._lane_centering_strength_ang.action_item.set_enabled(is_angle and lane_pos_ang)
    # Curvature-mode items: always visible (Curvature Tuning section), grayed out when angle mode is active
    self._lane_change_factor_high_curv.action_item.set_enabled(is_curv)
    self._enable_human_turn_detection.action_item.set_enabled(is_curv)
    self._enable_lane_positioning.action_item.set_enabled(is_curv)
    self._custom_path_offset.action_item.set_enabled(is_curv and lane_pos)
    self._enable_lane_full_mode.action_item.set_enabled(is_curv and lane_pos and not self._blendful_locked)
    self._custom_profile.action_item.set_enabled(is_curv)
    self._pc_blend_ratio_high_C.action_item.set_enabled(is_curv and custom_prof)
    self._pc_blend_ratio_low_C.action_item.set_enabled(is_curv and custom_prof)
    self._lc_pid_gain.action_item.set_enabled(is_curv and lane_pos and custom_prof)

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    self._update_toggles()
    self._model_path_color_label = model_path_color_label(
      self._safe_get(self._params, MODEL_PATH_COLOR_PARAM, "Stock")
    )
    # Enable WiFi scanning when BluePilot menu is shown
    self._wifi_manager.set_active(True)

  def hide_event(self):
    super().hide_event()
    # Disable WiFi scanning when BluePilot menu is hidden
    self._wifi_manager.set_active(False)

  def _on_network_updated(self, networks: list[Network]):
    """Update saved networks list when WiFi networks are updated"""
    self._saved_networks = [n for n in networks if self._wifi_manager.is_connection_saved(n.ssid)]
    self._preferred_network_action.set_enabled(len(self._saved_networks) > 0)

    # Check if preferred network is still saved in NetworkManager
    try:
      favorite_value = self._params.get("WifiFavoriteSSID")
      current_favorite = ""
      if favorite_value:
        if isinstance(favorite_value, bytes):
          current_favorite = favorite_value.decode('utf-8', errors='replace').strip('\x00')
        else:
          current_favorite = str(favorite_value).strip('\x00')
      if current_favorite:
        # Check NetworkManager's saved connections directly
        saved_connections = self._wifi_manager._connections
        if current_favorite not in saved_connections:
          # Network is no longer saved, clear preferred setting
          self._params.put("WifiFavoriteSSID", "")
          cloudlog.info(f"Cleared preferred network '{current_favorite}' - network no longer saved in NetworkManager")
    except Exception as e:
      cloudlog.debug(f"Error checking preferred network: {e}")

  def _get_preferred_network_display(self) -> str:
    """Get the display text for preferred network"""
    try:
      favorite_value = self._params.get("WifiFavoriteSSID")
      if favorite_value:
        if isinstance(favorite_value, bytes):
          favorite_ssid = favorite_value.decode('utf-8', errors='replace').strip('\x00')
        else:
          favorite_ssid = str(favorite_value).strip('\x00')
        if favorite_ssid:
          # Truncate if too long
          if len(favorite_ssid) > 20:
            return favorite_ssid[:17] + "..."
          return favorite_ssid
    except Exception:
      pass
    return tr("None")

  def _select_preferred_network(self):
    """Open dialog to select preferred network from saved networks"""
    if len(self._saved_networks) == 0:
      return

    # Get current favorite
    current_favorite = ""
    try:
      favorite_value = self._params.get("WifiFavoriteSSID")
      if favorite_value:
        if isinstance(favorite_value, bytes):
          current_favorite = favorite_value.decode('utf-8', errors='replace').strip('\x00')
        else:
          current_favorite = str(favorite_value).strip('\x00')
    except Exception:
      pass

    # Build list of network names (add "None" option first)
    network_options = [tr("None")]
    network_options.extend([n.ssid for n in self._saved_networks])

    def handle_selection(result):
      """Handle selection from dialog"""
      if result == DialogResult.CONFIRM and self._preferred_network_dialog is not None:
        selection = self._preferred_network_dialog.selection
        # Convert "None" back to empty string
        if selection == tr("None"):
          selection = ""

        # Save the selection
        self._params.put("WifiFavoriteSSID", selection)
        if selection:
          cloudlog.info(f"Set preferred network: {selection}")
        else:
          cloudlog.info("Cleared preferred network")

        # Update button value display
        self._preferred_network_action.set_value(self._get_preferred_network_display())

      self._preferred_network_dialog = None

    # Create dialog with callback; MultiOptionDialog calls pop_widget and callback internally
    self._preferred_network_dialog = MultiOptionDialog(
      tr("Select Preferred Network"),
      network_options,
      current_favorite if current_favorite else tr("None"),
      callback=handle_selection
    )
    gui_app.push_widget(self._preferred_network_dialog)

  def _tuning_grayed(self, fresh: dict[str, bool]) -> bool:
    """BluePilot's lateral tuning is grayed out: "Database Tuning" on and firmware control steered this car at
    its last start (ford_lateral_support.tuning_grayed); fresh: a value just written, ahead of the params."""
    if "FordPrefFirmwareLateral" in fresh:
      return bool(fresh["FordPrefFirmwareLateral"]) and self._safe_get_bool(ui_state.params, "FordLateralFirmwareActive")
    return tuning_grayed(ui_state.params)

  def _offroad_only_description(self, key: str) -> str:
    """The lateral library's text for a setting read at car start (who steers, the pinion source); onroad, first why
    it is locked."""
    text = tr(setting_description(key))
    return text if ui_state.is_offroad() else f"<b>{tr(OFFROAD_ONLY_REASON)}</b><br><br>{text}"

  def _firmware_lateral_description(self) -> str:
    text = self._offroad_only_description("FordPrefFirmwareLateral")
    if tuning_grayed(ui_state.params):
      return f"<b>{tr('Database Tuning steered this car at its last start: the lateral tuning is not used.')}</b><br><br>{text}"
    if self._safe_get_bool(ui_state.params, "FordPrefFirmwareLateral"):
      note = tr("At the last start the module wasn't in the database: BluePilot lateral and its tuning steered.")
      return f"<b>{note}</b><br><br>{text}"
    return text

  def _clear_model_cache(self):
    """Clear ModelRunnerTypeCache and ModelManager_ActiveBundle, then reboot."""

    def handle_confirm(result: DialogResult):
      if result == DialogResult.CONFIRM:
        try:
          self._params.remove("ModelRunnerTypeCache")
        except Exception:
          pass
        try:
          self._params.remove("ModelManager_ActiveBundle")
        except Exception:
          pass
        self._params.put_bool("DoReboot", True, block=False)
        cloudlog.info("BluePilot: Cleared model cache (ModelRunnerTypeCache, ModelManager_ActiveBundle), triggered reboot")

    dialog = ConfirmDialogBP(
      tr("Clear crashed model runner cache and reboot? This fixes 'Communication Issue' when modeld fails to start."),
      tr("Clear & Reboot"),
      callback=handle_confirm
    )
    gui_app.push_widget(dialog)

  def _get_driving_scene(self, params) -> int:
    try:
      scene = int(self._safe_get(params, "BPDrivingScene") or 0)
    except (TypeError, ValueError):
      return 0
    return DRIVING_SCENE_RENDERED if scene in DRIVING_SCENES_DRAWN else 0  # 2, the old scenic road: Rendered

  def _get_scene_sky(self, params) -> int:
    try:
      sky = int(self._safe_get(params, "BPSceneSky") or 0)
    except (TypeError, ValueError):
      return 0
    return sky if 0 <= sky <= 3 else 0

  def _set_scene_sky(self, button_index: int):
    try:
      self._params.put("BPSceneSky", button_index)
    except UnknownKeyName:
      pass

  def _set_scenery(self, state: bool):
    # a backup restored since the panel was built can bring back scene 2, the old scenic road, which draws scenery
    # whatever this says: move it to the rendered world first, so the driver's choice is the one drawn
    migrate_scenic_scene(self._params)
    self._toggle_callback(state, "BPSceneScenery")

  def _set_driving_scene(self, button_index: int):
    try:
      self._params.put("BPDrivingScene", button_index)
    except UnknownKeyName:
      pass
    self._update_toggles()

  def _set_overlay_size(self, button_index: int):
    """Handle overlay size button selection."""
    self._params.put("FordPrefRadarOverlaySize", button_index)

  def _set_dc_charge_mode(self, button_index: int):
    try:
      self._params.put("BPDcChargeMode", int(button_index))
    except UnknownKeyName:
      pass

  def _dc_charge_mode_index(self, params) -> int:
    try:
      mode = int(self._safe_get(params, "BPDcChargeMode", 0) or 0)
    except (TypeError, ValueError):
      return 0
    return mode if mode in (0, 1, 2) else 0

  def _set_overlay_style(self, button_index: int):
    try:
      self._params.put("FordPrefRadarOverlayStyle", button_index)
    except UnknownKeyName:
      pass

  def _overlay_style_index(self, params) -> int:
    try:
      return 1 if int(self._safe_get(params, "FordPrefRadarOverlayStyle", 0) or 0) == 1 else 0
    except (TypeError, ValueError):
      return 0

  def _get_theme_display(self) -> str:
    """Label of the currently selected theme entry (falls back to Off)."""
    stored = self._safe_get(self._params, theme_pack.PARAM_KEY) or ""
    if isinstance(stored, bytes):
      stored = stored.decode("utf-8", errors="replace")
    return next((label for label, v in self._theme_entries if v and v.lower() == stored.lower()), tr("Off"))

  def _select_theme(self):
    """Open a scrollable option dialog; stores the selected entry's param value."""
    def handle_selection(result: DialogResult):
      if result == DialogResult.CONFIRM and self._theme_dialog is not None:
        selection = self._theme_dialog.selection
        value = next((v for label, v in self._theme_entries if label == selection), "")
        self._params.put(theme_pack.PARAM_KEY, value)
      self._theme_dialog = None

    self._theme_dialog = MultiOptionDialog(
      tr("Select Theme"),
      [label for label, _ in self._theme_entries],
      self._get_theme_display(),
      callback=handle_selection,
    )
    gui_app.push_widget(self._theme_dialog)

  def _show_model_path_color_dialog(self):
    gui_app.push_widget(ModelPathColorDialogBP(on_saved=self._on_model_path_color_saved))

  def _on_model_path_color_saved(self, value: str):
    self._model_path_color_label = model_path_color_label(value)

  def _set_wheel_icon_style(self, button_index: int):
    """Handle wheel icon style: 0 = comma 4, 1 = comma 3X."""
    self._params.put("BPSteeringWheelIconStyle", button_index)

  def _set_dm_icon_style(self, button_index: int):
    """Handle DM icon style: 0 = comma 4, 1 = comma 3X."""
    self._params.put("BPDMStylingChoice", button_index)

  def _set_custom_sound_selection(self, button_index: int):
    """Handle engagement sound selection: 0 = Comma 4, 1 = Comma 3x, 2 = Tesla."""
    previous = int(get_custom_sound_selection(self._params))
    if button_index == previous:
      return
    self._params.put("BPCustSoundsSelection", button_index)
    self._prompt_sound_reboot()

  def _on_custom_sounds_toggled(self, state: bool) -> None:
    self._toggle_callback(state, "BPUseCustomSounds")
    self._custom_sound_selection_btn.action_item.set_enabled(state)

  def _prompt_sound_reboot(self) -> None:
    dialog = ConfirmDialogBP(
      tr("For these sound changes to take effect, you will need to reboot your device.\n\nTHIS REBOOT WILL DISENGAGE OPENPILOT."),
      tr("Reboot now"),
      cancel_text=tr("Reboot later"),
      callback=self._handle_sound_reboot,
    )
    gui_app.push_widget(dialog)

  def _handle_sound_reboot(self, result):
    if result == DialogResult.CONFIRM:
      self._params.put_bool("DoReboot", True)

  def _set_hybrid_gauge_size(self, button_index: int):
    """Handle hybrid gauge size button selection. Buttons are 0/1/2, param stores 1/2/3."""
    self._params.put("FordPrefHybridDriveGaugeSize", button_index + 1)

  def _set_hybrid_gauge_style(self, button_index: int):
    """Handle hybrid gauge style: 0 = Flat, 1 = Arched."""
    try:
      self._params.put("FordPrefGaugeStyle", int(GaugeStyle(button_index)))
    except UnknownKeyName:
      pass

  def _set_primary_lateral_control(self, button_index: int):
    try:
      self._params.put("FordPrefLateralControl", int(PrimaryLateralControl(button_index)))
    except UnknownKeyName:
      pass
    self._update_toggles()

  def _report_fw_status(self):
    """Report Firmware Status: confirm, then send on a thread; _render opens the outcome's dialog."""
    if self._fw_report_thread is not None:
      return

    def run():
      self._fw_report_result = fw_status_report.report_now()

    def handle_confirm(result: DialogResult):
      if result == DialogResult.CONFIRM and self._fw_report_thread is None:
        self._fw_report_result = None
        self._fw_report_thread = threading.Thread(target=run, name="bp_fw_status_report", daemon=True)
        self._fw_report_thread.start()

    dialog = ConfirmDialogBP(
      tr("Send this car's firmware status to the BluePilot developers? It holds the steering module's part numbers, " +
         "the other modules' software numbers, the fingerprint, the first 12 characters of the VIN (not the serial " +
         "number) and this device's dongle ID."),
      tr("Send"),
      rich=True,  # the plain mode's 70 px text runs past the dialog and under the buttons with this much text
      callback=handle_confirm,
    )
    gui_app.push_widget(dialog)

  def _check_fw_report_done(self):
    """On the UI thread: when the send has finished, show what happened."""
    thread = self._fw_report_thread
    if thread is None or thread.is_alive():
      return
    self._fw_report_thread = None
    _, message = self._fw_report_result or (False, "Not sent. Press Report again later.")
    self._fw_report_result = None
    gui_app.push_widget(alert_dialog_bp(tr(message)))

  def _update_database(self):
    """Update Database, on its own thread; _render opens the outcome's dialog."""
    if self._database_update_thread is not None:
      return

    def run():
      self._database_update_result = database_update.update()

    self._database_update_result = None
    self._database_update_thread = threading.Thread(target=run, name="bp_database_update", daemon=True)
    self._database_update_thread.start()

  def _check_database_update_done(self):
    """On the UI thread: when the update has finished, show what happened."""
    thread = self._database_update_thread
    if thread is None or thread.is_alive():
      return
    self._database_update_thread = None
    _, message = self._database_update_result or (database_update.FAILED, "Not updated: the update stopped unexpectedly.")
    self._database_update_result = None
    gui_app.push_widget(alert_dialog_bp(tr(message)))

  def _render(self, rect):
    self._check_fw_report_done()
    self._check_database_update_done()
    # Process WiFi manager callbacks
    self._wifi_manager.process_callbacks()
    self._scroller.render(rect)
