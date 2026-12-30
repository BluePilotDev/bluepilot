import time

import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.bluepilot.selfdrive.car.ford_lateral_support import tuning_grayed
from opendbc.bluepilot_lateral.classic.lateral_curv_ext import PrimaryLateralControl
from openpilot.cereal import custom, log
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import (
  FONT_SIZES, KM_TO_MILE, CRUISE_DISABLED_CHAR, SET_SPEED_PERSISTENCE,
)
# BluePilot: on sunnypilot's HUD (model-source icon, blind-spot indicators), as upstream mici picks it
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.hud_renderer import HudRendererSP
from openpilot.system.ui.lib.multilang import tr
from openpilot.selfdrive.ui.bp.mici.onroad.powerflow_gauge import MiciPowerflowGauge
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.selfdrive.ui.bp.lib.steering_wheel_style import (
  ensure_steering_wheel_icon_style_initialized,
  get_steering_wheel_icon_style,
  SteeringWheelIconStyle,
)
from openpilot.selfdrive.ui.bp.lib.ui_debug_logger import bp_ui_log
# BluePilot: seasonal theme packs (steering wheel icon override)
from openpilot.selfdrive.ui.bp.lib import theme_pack, wheel_hand
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.bp.lib.lateral_mode_badge import LateralBadge, draw_lateral_mode_badge
from openpilot.selfdrive.ui.bp.lib.brake_indicator import BrakeKind, brake_color, brake_kind_from_car_state_bp, brake_lamps_lit
from openpilot.selfdrive.ui.bp.lib.regen_battery import draw_battery_badge
# BluePilot: Override upstream Mici torque bar with BP shared state math.
from openpilot.selfdrive.ui.bp.mici.onroad.torque_bar_bp import TorqueBarBP as TorqueBar
from openpilot.system.ui.widgets import Widget

LateralMode = custom.ControllerStateBP.LateralMode
# BluePilot: the lateral mode badge on the 50 px wheel
LATERAL_BADGE_TEXT_SIZE = 22
LATERAL_BADGE_OVERHANG = 12
WHEEL_SHOWN_ALPHA = 255 * 0.9  # the wheel while openpilot is engaged; it fades to 0 when disengaged

EventName = log.OnroadEvent.EventName


class TurnIntent(Widget):
  """BluePilot: lane-change arrows around the wheel, kept from upstream before its wheel redesign removed them."""
  FADE_IN_ANGLE = 30  # degrees

  def __init__(self):
    super().__init__()
    self._pre = False
    self._turn_intent_direction: int = 0

    self._turn_intent_alpha_filter = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)
    self._turn_intent_rotation_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    self._txt_turn_intent_left: rl.Texture = gui_app.texture('../../../bluepilot/assets/icons_mici/onroad/turn_intent_left.png', 50, 20)
    self._txt_turn_intent_right: rl.Texture = gui_app.texture('../../../bluepilot/assets/icons_mici/onroad/turn_intent_left.png', 50, 20, flip_x=True)

  def _render(self, _):
    if self._turn_intent_alpha_filter.x > 1e-2:
      turn_intent_texture = self._txt_turn_intent_right if self._turn_intent_direction == 1 else self._txt_turn_intent_left
      src_rect = rl.Rectangle(0, 0, turn_intent_texture.width, turn_intent_texture.height)
      dest_rect = rl.Rectangle(self._rect.x + self._rect.width / 2, self._rect.y + self._rect.height / 2,
                               turn_intent_texture.width, turn_intent_texture.height)

      origin = rl.Vector2(turn_intent_texture.width / 2, self._rect.height / 2)
      color = rl.Color(255, 255, 255, int(255 * self._turn_intent_alpha_filter.x))
      rl.draw_texture_pro(turn_intent_texture, src_rect, dest_rect, origin, self._turn_intent_rotation_filter.x, color)

  def _update_state(self) -> None:
    sm = ui_state.sm

    left = any(e.name == EventName.preLaneChangeLeft for e in sm['onroadEvents'])
    right = any(e.name == EventName.preLaneChangeRight for e in sm['onroadEvents'])
    if left or right:
      # pre lane change
      if not self._pre:
        self._turn_intent_rotation_filter.x = self.FADE_IN_ANGLE if left else -self.FADE_IN_ANGLE

      self._pre = True
      self._turn_intent_direction = -1 if left else 1
      self._turn_intent_alpha_filter.update(1)
      self._turn_intent_rotation_filter.update(0)
    elif any(e.name == EventName.laneChange for e in sm['onroadEvents']):
      # fade out and rotate away
      self._pre = False
      self._turn_intent_alpha_filter.update(0)

      if self._turn_intent_direction == 0:
        # unknown. missed pre frame?
        self._turn_intent_rotation_filter.update(0)
      else:
        self._turn_intent_rotation_filter.update(self._turn_intent_direction * self.FADE_IN_ANGLE)
    else:
      # didn't complete lane change, just hide
      self._pre = False
      self._turn_intent_direction = 0
      self._turn_intent_alpha_filter.update(0)
      self._turn_intent_rotation_filter.update(0)


class MiciHudRendererBP(HudRendererSP):
  """BluePilot MICI HudRenderer with brake status coloring and powerflow gauge."""

  def __init__(self):
    super().__init__()
    # BluePilot: HudRenderer initializes upstream TorqueBar; replace it with ours.
    self._torque_bar = TorqueBar()
    # BluePilot: wheel pieces upstream removed with its wheel redesign (the BP wheel stays in the camera view)
    self._turn_intent = TurnIntent()
    self._txt_wheel_critical = gui_app.texture('../../../bluepilot/assets/icons_mici/onroad/wheel_critical.png', self._txt_wheel.width, self._txt_wheel.height)
    self._txt_exclamation_point = gui_app.texture('../../../bluepilot/assets/icons_mici/onroad/exclamation_point.png', 9, 44)
    self._wheel_alpha_filter = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)
    hand_size = wheel_hand.hand_size(self._txt_wheel.width)
    self._txt_wheel_hand = gui_app.texture(wheel_hand.TEXTURE, hand_size, hand_size)
    self._hand_fade_filter = FirstOrderFilter(0, 0.08, 1 / gui_app.target_fps)
    self._wheel_y_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self._bp_params = Params()
    self._show_wheel_hand = self._bp_params.get_bool(wheel_hand.PARAM)
    self._brakes_on = False
    self._regen = False
    self._regen_fade_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self._power_flow = MiciPowerflowGauge()
    self._txt_wheel_comma_3x = gui_app.texture("icons/chffr_wheel.png", self._txt_wheel.width, self._txt_wheel.height)
    self._animate_steering_wheel = self._bp_params.get_bool("BPAnimateSteeringWheel")
    self._wheel_icon_style = ensure_steering_wheel_icon_style_initialized(self._bp_params, SteeringWheelIconStyle.COMMA_4)
    self._theme_pack = theme_pack.get_active_pack(force=True)
    self._animate_wheel_param_counter = 0
    self._show_brake_status = self._bp_params.get_bool("ShowBrakeStatus")
    self._show_regen_status = self._bp_params.get_bool("ShowRegenBrakeStatus")
    self.show_lateral_control = self._bp_params.get_bool("BpShowLateralControl")
    # BluePilot: the mode and path angle from controllerStateBP (mode None: not published, e.g. non-Ford)
    self.lateral_mode = LateralBadge()
    # BluePilot: Track overlay hit-area for click-to-toggle
    self._overlay_center_x = 0
    self._overlay_center_y = 0
    self._overlay_size = 0
    # BluePilot: the road view's external GPU badge is drawn this frame; it stands in for the chestnut icon
    self.egpu_badge_shown = False

  def _update_state(self) -> None:
    super()._update_state()

    # BluePilot: Refresh the shared wheel-animation toggle periodically.
    self._animate_wheel_param_counter += 1
    if self._animate_wheel_param_counter >= 60:
      self._animate_wheel_param_counter = 0
      self._animate_steering_wheel = self._bp_params.get_bool("BPAnimateSteeringWheel")
      self._wheel_icon_style = get_steering_wheel_icon_style(self._bp_params, SteeringWheelIconStyle.COMMA_4)
      self._theme_pack = theme_pack.get_active_pack()
      self._show_wheel_hand = self._bp_params.get_bool(wheel_hand.PARAM)
      self._show_brake_status = self._bp_params.get_bool("ShowBrakeStatus")
      self._show_regen_status = self._bp_params.get_bool("ShowRegenBrakeStatus")
      self.show_lateral_control = self._bp_params.get_bool("BpShowLateralControl")

    self._brakes_on = self._regen = False
    if self._show_brake_status:
      sm = ui_state.sm
      try:
        car_state_bp = sm['carStateBP']
        self._brakes_on = brake_lamps_lit(car_state_bp)
        self._regen = self._show_regen_status and brake_kind_from_car_state_bp(car_state_bp, sm['carState']) == BrakeKind.REGEN
      except (KeyError, AttributeError):
        pass

    if self.show_lateral_control:
      sm = ui_state.sm
      self.lateral_mode.update(sm, time.monotonic())

    bp_ui_log.state("MiciHudRenderer", "brakes_on", self._brakes_on)

  def _render(self, rect: rl.Rectangle) -> None:
    # BluePilot: upstream draws its wheel from the road view's left panel now; the BP wheel stays with the HUD
    super()._render(rect)
    self._draw_steering_wheel(rect)

  def _draw_model_source(self, rect: rl.Rectangle) -> None:
    # BluePilot: the external GPU badge says more about the chestnut, so the icon stays hidden while it is drawn
    if self.egpu_badge_shown:
      return
    # BluePilot: upstream moved the icon to the bottom left, where the BP wheel is; keep it at the bottom right
    x = rect.x + rect.width - 24 - self._txt_chestnut_orange.width
    super()._draw_model_source(rl.Rectangle(x, rect.y, rect.width, rect.height))

  def _draw_steering_wheel(self, rect: rl.Rectangle) -> None:
    """Override to add brake status coloring to wheel icon, powerflow gauge, and lateral control overlay."""
    normal_wheel_txt = self._txt_wheel_comma_3x if self._wheel_icon_style == SteeringWheelIconStyle.COMMA_3X else self._txt_wheel
    # BluePilot: theme pack steering wheel icon wins over the built-in styles
    if self._theme_pack is not None:
      pack_wheel = self._theme_pack.wheel_texture(self._txt_wheel.width)
      if pack_wheel is not None:
        normal_wheel_txt = pack_wheel
    # BluePilot: Preserve the upstream critical-alert wheel regardless of the user's normal wheel style.
    wheel_txt = self._txt_wheel_critical if self._show_wheel_critical else normal_wheel_txt

    # BluePilot: upstream removed BlindSpotIndicators.detected; same test on its filters
    bsi = self.blind_spot_indicators
    bsm_detected = ui_state.blindspot and (bsi._blind_spot_left_alpha_filter.x > 0.01 or bsi._blind_spot_right_alpha_filter.x > 0.01)

    show_lateral = True

    if self._show_wheel_critical:
      self._wheel_alpha_filter.update(255)
      self._wheel_y_filter.update(0)
    else:
      if ui_state.status == UIStatus.DISENGAGED or bsm_detected:
        self._wheel_alpha_filter.update(0)
        self._wheel_y_filter.update(wheel_txt.height / 2)
        show_lateral = False
      else:
        self._wheel_alpha_filter.update(WHEEL_SHOWN_ALPHA)
        self._wheel_y_filter.update(0)

    pos_x = int(rect.x + 21 + wheel_txt.width / 2)
    pos_y = int(rect.y + rect.height - 14 - wheel_txt.height / 2 + self._wheel_y_filter.x)
    rotation = -ui_state.sm['carState'].steeringAngleDeg if self._animate_steering_wheel else 0.0

    turn_intent_margin = 25
    self._turn_intent.render(rl.Rectangle(
      pos_x - wheel_txt.width / 2 - turn_intent_margin,
      pos_y - wheel_txt.height / 2 - turn_intent_margin,
      wheel_txt.width + turn_intent_margin * 2,
      wheel_txt.height + turn_intent_margin * 2,
    ))

    src_rect = rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height)
    dest_rect = rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height)
    origin = rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2)

    # BluePilot: red while the brake lamps are lit
    r, g, b = brake_color(BrakeKind.BRAKE if self._brakes_on else BrakeKind.NONE)
    color = rl.Color(r, g, b, int(self._wheel_alpha_filter.x))
    rl.draw_texture_pro(wheel_txt, src_rect, dest_rect, origin, rotation, color)

    # BluePilot: a hand on the wheel while the driver steers, turning with the wheel in the wheel's color (red
    # while braking). Opaque, so the rim doesn't show through it; it fades out with the wheel.
    hand_on = self._show_wheel_hand and ui_state.sm['carState'].steeringPressed and not self._show_wheel_critical
    fade = self._hand_fade_filter.update(1.0 if hand_on else 0.0)
    hand = wheel_hand.hand_texture(self._theme_pack, self._txt_wheel.width, self._txt_wheel_hand)
    alpha = wheel_hand.hand_alpha(fade, self._wheel_alpha_filter.x, WHEEL_SHOWN_ALPHA)
    if hand is not None and alpha > 2:
      rl.draw_texture_pro(hand, rl.Rectangle(0, 0, hand.width, hand.height), rl.Rectangle(pos_x, pos_y, hand.width, hand.height),
                          rl.Vector2(hand.width / 2, hand.height / 2), rotation, rl.Color(r, g, b, alpha))

    # on the wheel, fading with it
    regen = self._regen_fade_filter.update(float(self._regen and not self._show_wheel_critical))
    draw_battery_badge(pos_x, pos_y, wheel_txt.width * 0.4,
                       regen * self._wheel_alpha_filter.x / WHEEL_SHOWN_ALPHA, rl.get_time())

    if self._show_wheel_critical:
      EXCLAMATION_POINT_SPACING = 10
      exclamation_pos_x = pos_x - self._txt_exclamation_point.width / 2 + wheel_txt.width / 2 + EXCLAMATION_POINT_SPACING
      exclamation_pos_y = pos_y - self._txt_exclamation_point.height / 2
      rl.draw_texture_ex(self._txt_exclamation_point, rl.Vector2(int(exclamation_pos_x), int(exclamation_pos_y)), 0.0, 1.0, rl.WHITE)

    if show_lateral:
      self._draw_lateral_control_overlay(pos_x, pos_y, wheel_txt.width)

    # BluePilot: Render powerflow gauge around steering wheel
    power_flow_radius = self._power_flow.RADIUS
    power_rect = rl.Rectangle(
      int(rect.x + 21) - power_flow_radius,
      int(rect.y + rect.height - wheel_txt.height - 14) - power_flow_radius,
      wheel_txt.width + power_flow_radius * 2,
      wheel_txt.height + power_flow_radius * 2)
    self._power_flow.set_wheel_rect(power_rect)
    self._power_flow.render(rect)

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Upstream set-speed drawing, with the theme pack Accent tinting the value text."""
    accent = self._theme_pack.rl_colors().get("Accent") if self._theme_pack is not None else None
    if accent is None:
      super()._draw_set_speed(rect)
      return

    # _set_speed_alpha: upstream's drawing_top_icons() reads it
    alpha = self._set_speed_alpha = self._set_speed_alpha_filter.update(0 < rl.get_time() - self._set_speed_changed_time < SET_SPEED_PERSISTENCE and
                                                                        self._can_draw_top_icons and self._engaged)
    if alpha < 1e-2:
      return

    x, y = rect.x, rect.y
    circle_radius = 162 // 2
    rl.draw_circle_gradient(rl.Vector2(x + circle_radius, y + circle_radius), circle_radius,
                            rl.Color(0, 0, 0, int(255 / 2 * alpha)), rl.BLANK)

    set_speed_color = rl.Color(accent.r, accent.g, accent.b, int(255 * 0.9 * alpha))
    max_color = rl.Color(255, 255, 255, int(255 * 0.9 * alpha))

    set_speed = self.set_speed
    if self.is_cruise_set and not ui_state.is_metric:
      set_speed *= KM_TO_MILE

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(set_speed))
    rl.draw_text_ex(self._font_display, set_speed_text, rl.Vector2(x + 13 + 4, y + 3 - 8 - 3 + 4),
                    FONT_SIZES.set_speed, 0, set_speed_color)
    rl.draw_text_ex(self._font_semi_bold, tr("MAX"), rl.Vector2(x + 25, y + FONT_SIZES.set_speed - 7 + 4),
                    FONT_SIZES.max_speed, 0, max_color)

  def _draw_lateral_control_overlay(self, center_x: int, center_y: int, wheel_size: int) -> None:
    """Draw the lateral-mode badge beside the wheel while keeping its center as the existing touch target."""
    if not self.show_lateral_control or self._show_wheel_critical or self._wheel_alpha_filter.x <= 0 or self.lateral_mode.mode is None:
      self._overlay_size = 0
      return
    self._overlay_center_x = center_x
    self._overlay_center_y = center_y
    self._overlay_size = int(wheel_size * 0.65)
    half = wheel_size / 2
    draw_lateral_mode_badge(self._font_bold, self.lateral_mode, center_x + half + LATERAL_BADGE_OVERHANG,
                            center_y + half + LATERAL_BADGE_OVERHANG, LATERAL_BADGE_TEXT_SIZE, self._wheel_alpha_filter.x)

  def _handle_mouse_press(self, mouse_pos):
    """Toggle FordPrefLateralControl between PrimaryLateralControl.curvature and .angle on overlay click; ignored while
    Database Tuning steers (the setting isn't used then)."""
    if self._overlay_size <= 0 or self.lateral_mode.mode not in (LateralMode.curvature, LateralMode.angle):
      return

    hit_rect = rl.Rectangle(
      self._overlay_center_x - self._overlay_size/2,
      self._overlay_center_y - self._overlay_size/2,
      self._overlay_size,
      self._overlay_size,
    )
    if rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), hit_rect):
      gui_app._mouse_events.clear()
      if tuning_grayed(self._bp_params):
        return
      current = PrimaryLateralControl(self._bp_params.get("FordPrefLateralControl") or 0)
      new_value = PrimaryLateralControl.curvature if current == PrimaryLateralControl.angle else PrimaryLateralControl.angle
      self._bp_params.put("FordPrefLateralControl", int(new_value))
