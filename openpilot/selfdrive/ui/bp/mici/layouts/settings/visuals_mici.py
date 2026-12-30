"""BluePilot MICI: Visuals settings panel — display toggles, rainbow, blindspot, power flow, fade, border, steering wheel."""

from collections.abc import Callable

from openpilot.common.params import Params
from openpilot.selfdrive.ui.bp.lib.steering_wheel_style import (
  ensure_steering_wheel_icon_style_initialized,
  get_steering_wheel_icon_style,
  SteeringWheelIconStyle,
)
from openpilot.selfdrive.ui.bp.lib.dm_icon_style import (
  DMIconStyle,
  ensure_dm_icon_style_initialized,
  get_dm_icon_style,
)
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import (
  BigButtonBP,
  BigParamControlBP,
  BigMultiParamToggleBP,
  BigMultiParamToggleBoolBP,
  BigMultiParamToggleStrBP,
)
# BluePilot: seasonal theme packs (discovered on disk at panel build time)
from openpilot.selfdrive.ui.bp.lib import theme_pack
from openpilot.selfdrive.ui.bp.lib.bp_icon import bp_icon
from openpilot.selfdrive.ui.bp.lib.setting_icons import ROW_ICON_SIZE
from openpilot.selfdrive.ui.bp.lib.vehicle_support import power_flow_supported
from openpilot.selfdrive.ui.bp.lib import egpu_badge
from openpilot.selfdrive.ui.bp.lib.model_path_color_bp import PARAM_KEY as MODEL_PATH_COLOR_PARAM, model_path_color_label
from openpilot.selfdrive.ui.bp.widgets.model_path_color_dialog_bp import ModelPathColorDialogBP
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller


class VisualsLayoutMici(NavScroller):
  def __init__(self, back_callback: Callable[[], None] | None = None):
    super().__init__()
    if back_callback is not None:
      self.set_back_callback(back_callback)

    self.show_lead_vehicle = BigMultiParamToggleBP(
      "Lower Right Display", "mici_complication",
      ["off", "lead car speed", "speed", "lead car distance", "time to lead car", "set speed"],
    )
    self.complication_engaged_only = BigParamControlBP("Lower Right Only When Engaged", "BPComplicationEngagedOnly")
    self.complication_engaged_only.set_enabled(lambda: self.show_lead_vehicle.value != "off")
    self.show_radar_tracks = BigParamControlBP("Show Radar Tracks", "BPShowRadarTracks")
    self.rainbow_mode = BigParamControlBP("Rainbow Mode", "RainbowMode")
    self._model_path_color = BigButtonBP(
      "Model Path Color",
      model_path_color_label(Params().get(MODEL_PATH_COLOR_PARAM, return_default=True)),
      bp_icon("path_color"),
      value_size=24, icon_size=ROW_ICON_SIZE,
    )
    self._model_path_color.set_click_callback(self._show_model_path_color_dialog)
    # BluePilot: one theme selector for everything (8-Bit Racer + seasonal packs),
    # same entries and param as the C3X page — see theme_pack.selector_entries().
    _theme_entries = theme_pack.selector_entries(include_dashboard=True)  # Dashboard: comma four only so far
    self.theme_pack_sel = BigMultiParamToggleStrBP(
      "Theme", theme_pack.PARAM_KEY,
      [label for label, _ in _theme_entries], values=[value for _, value in _theme_entries],
      value_size=24,
    )
    # Auto seasonal: date-driven pack during holiday weeks; the manual Theme
    # selection above still applies outside those windows.
    self.theme_auto_seasonal = BigParamControlBP("Auto Seasonal Theme", theme_pack.AUTO_PARAM_KEY)
    self.hide_fade = BigParamControlBP("Hide Onroad Fade", "mici_hide_onroad_fade")
    self.hide_border = BigParamControlBP("Hide Onroad Border", "BPHideOnroadBorder")
    self.show_confidence_ball = BigParamControlBP("Show Confidence Ball", "BPShowConfidenceBall")
    self.show_mads_beam = BigParamControlBP("Show MADS Beam", "BPShowMadsBeam")
    # the beam is drawn in the ball's strip: nothing to show with the ball hidden
    self.show_mads_beam.set_enabled(lambda: self.show_confidence_ball._checked)
    self.hide_camera_view = BigParamControlBP("Minimal Driving View", "BPHideCameraView")
    self.rainbow_lane_lines = BigParamControlBP("Rainbow Lane Lines", "BPRainbowLines")
    self.show_blindspot_ui = BigParamControlBP("Show Blindspot Overlay", "ShowBlindspotOverlay")
    self.show_brake_status = BigParamControlBP("Show Brake Status", "ShowBrakeStatus")
    self.show_regen_brake_status = BigParamControlBP("Show Regen Braking Status", "ShowRegenBrakeStatus")
    self.show_regen_brake_status.set_enabled(lambda: self.show_brake_status._checked)
    self.show_battery_temp = BigParamControlBP("Show Battery Temp", "BPShowBatteryTemp")
    self.show_live_delay = BigParamControlBP("Show Steering Delay Icon", "BPShowLiveDelayIndicator")
    self.animate_steering_wheel = BigParamControlBP("Animate Steering Wheel", "BPAnimateSteeringWheel")
    self.show_wheel_hand = BigParamControlBP("Show Hand While You Steer", "BPShowWheelHand")
    ensure_steering_wheel_icon_style_initialized(Params(), SteeringWheelIconStyle.COMMA_4)
    self.wheel_icon_style = BigMultiParamToggleBP(
      "Wheel Icon Style", "BPSteeringWheelIconStyle", ["Comma 4", "Comma 3x"],
    )
    ensure_dm_icon_style_initialized(Params(), DMIconStyle.COMMA_4)
    self.dm_icon_style = BigMultiParamToggleBP(
      "DM Icon Style", "BPDMStylingChoice", ["Comma 4", "Comma 3x"],
    )
    self.show_hybrid_power_flow = BigParamControlBP("Show Hybrid Power Flow", "FordPrefHybridPowerFlow")
    self.hybrid_power_flow_style = BigMultiParamToggleBoolBP(
      "Hybrid/EV Power Flow Style", "FordPrefHybridPowerFlowAlternate", ["flat", "round"],
    )

    self._power_flow_supported = True
    self.show_hybrid_power_flow.set_enabled(lambda: self._power_flow_supported)

    self.egpu_badge = BigMultiParamToggleBP(
      "External GPU Badge", egpu_badge.MODE_PARAM, [label.lower() for label in egpu_badge.MODE_LABELS.values()],
    )
    self.egpu_badge_style = BigMultiParamToggleBP(
      "External GPU Badge Style", egpu_badge.STYLE_PARAM, [label.lower() for label in egpu_badge.STYLE_LABELS.values()],
    )
    self.egpu_badge_style.set_enabled(lambda: self.egpu_badge.value != "off")
    self.egpu_badge_bar = BigParamControlBP("External GPU Heat Bar", egpu_badge.BAR_PARAM)
    # the heat bar is the badge style's: the icon shows the temperature itself
    self.egpu_badge_bar.set_enabled(lambda: self.egpu_badge.value != "off" and self.egpu_badge_style.value == "badge")

    self._scroller.add_widgets([
      self.show_lead_vehicle,
      self.complication_engaged_only,
      self.show_radar_tracks,
      self._model_path_color,
      self.rainbow_mode,
      self.theme_pack_sel,
      self.theme_auto_seasonal,
      self.hide_fade,
      self.hide_border,
      self.show_confidence_ball,
      self.show_mads_beam,
      self.hide_camera_view,
      self.rainbow_lane_lines,
      self.show_blindspot_ui,
      self.show_brake_status,
      self.show_regen_brake_status,
      self.show_battery_temp,
      self.show_live_delay,
      self.animate_steering_wheel,
      self.show_wheel_hand,
      self.wheel_icon_style,
      self.dm_icon_style,
      self.show_hybrid_power_flow,
      self.hybrid_power_flow_style,
      self.egpu_badge,
      self.egpu_badge_style,
      self.egpu_badge_bar,
    ])

    self._refresh_toggles = (
      ("BPComplicationEngagedOnly", self.complication_engaged_only),
      ("BPShowRadarTracks", self.show_radar_tracks),
      ("RainbowMode", self.rainbow_mode),
      ("mici_hide_onroad_fade", self.hide_fade),
      ("BPHideOnroadBorder", self.hide_border),
      ("BPShowConfidenceBall", self.show_confidence_ball),
      ("BPShowMadsBeam", self.show_mads_beam),
      ("BPHideCameraView", self.hide_camera_view),
      ("BPThemeAutoSeasonal", self.theme_auto_seasonal),
      ("BPRainbowLines", self.rainbow_lane_lines),
      ("ShowBlindspotOverlay", self.show_blindspot_ui),
      ("ShowBrakeStatus", self.show_brake_status),
      ("ShowRegenBrakeStatus", self.show_regen_brake_status),
      ("BPShowBatteryTemp", self.show_battery_temp),
      ("BPShowLiveDelayIndicator", self.show_live_delay),
      ("BPAnimateSteeringWheel", self.animate_steering_wheel),
      ("BPShowWheelHand", self.show_wheel_hand),
      ("FordPrefHybridPowerFlow", self.show_hybrid_power_flow),
      (egpu_badge.BAR_PARAM, self.egpu_badge_bar),
    )

    ui_state.add_offroad_transition_callback(self._update_toggles)

  def _update_state(self):
    super()._update_state()
    self.show_lead_vehicle._load_value()
    self.hybrid_power_flow_style._load_value()
    self._update_buttons()

  def show_event(self):
    super().show_event()
    self._update_model_path_color()
    self._update_toggles()
    self._update_buttons()

  def _update_buttons(self):
    ui_state.update_params()
    power_flow_enabled = ui_state.params.get_bool("FordPrefHybridPowerFlow")
    self.hybrid_power_flow_style.set_enabled(power_flow_enabled and self._power_flow_supported)

  def _update_toggles(self):
    ui_state.update_params()
    self._power_flow_supported = power_flow_supported(ui_state.CP)
    self.show_hybrid_power_flow.set_value("" if self._power_flow_supported else tr("not supported on this vehicle"))
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
    wheel_style = get_steering_wheel_icon_style(ui_state.params, SteeringWheelIconStyle.COMMA_4)
    self.wheel_icon_style.set_value(self.wheel_icon_style._options[int(wheel_style)])
    dm_style = get_dm_icon_style(ui_state.params, DMIconStyle.COMMA_4)
    self.dm_icon_style.set_value(self.dm_icon_style._options[int(dm_style)])
    self.egpu_badge._load_value()
    self.egpu_badge_style._load_value()

  def _show_model_path_color_dialog(self):
    gui_app.push_widget(ModelPathColorDialogBP(on_saved=lambda _: self._update_model_path_color()))

  def _update_model_path_color(self):
    value = ui_state.params.get(MODEL_PATH_COLOR_PARAM, return_default=True)
    self._model_path_color.set_value(model_path_color_label(value))
