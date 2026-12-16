import time

import raylib_nb as rl
from openpilot.common.params import Params
from openpilot.cereal import custom
from openpilot.selfdrive.ui.onroad.hud_renderer import UI_CONFIG, FONT_SIZES, COLORS
from openpilot.selfdrive.ui.sunnypilot.onroad.hud_renderer import HudRendererSP
from openpilot.selfdrive.ui.bp.onroad.steering_wheel_bp import SteeringWheelBP
from openpilot.selfdrive.ui.bp.onroad.lane_shift_bp import LaneShiftIndicator
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui import DeveloperUiState
from openpilot.selfdrive.ui.bp.onroad.map_roads_bp import draw_map_status
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.selfdrive.ui.bp.lib.ui_debug_logger import bp_ui_log
from openpilot.selfdrive.ui.bp.lib.lateral_mode_badge import LateralBadge, draw_lateral_mode_badge
from openpilot.selfdrive.ui.bp.lib.brake_indicator import BrakeKind, brake_color, brake_kind_from_car_state_bp

LateralMode = custom.ControllerStateBP.LateralMode

# BluePilot: Y center for speed display (matching upstream hardcoded values)
SPEED_CENTER_Y = 180
SPEED_UNIT_CENTER_Y = 290
# BluePilot: wheel icon layout, BP7's values (upstream's UIConfig dropped these)
BORDER_SIZE = 30
BUTTON_SIZE = 192
WHEEL_ICON_SIZE = 144
# BluePilot: the lateral mode badge on the wheel button (40+ px text on the 3X's display)
LATERAL_BADGE_TEXT_SIZE = 48
LATERAL_BADGE_OVERHANG = 12


class HudRendererBP(HudRendererSP):
  """BluePilot HudRenderer with brake status display.

  Note: Torque bar is rendered by TorqueBarRendererBP in AugmentedRoadViewBP,
  not here. This keeps the torque bar above gauges in draw order and allows
  repositioning above the battery/power flow gauges.
  """

  def __init__(self):
    super().__init__()
    # BluePilot: the 3X wheel icon where upstream's removed experimental-mode button was
    self._steering_wheel = SteeringWheelBP(WHEEL_ICON_SIZE)
    self._bp_params = Params()
    # BluePilot: Move Over for Trucks' shift in the lane, under the wheel (BPShowLaneShift)
    self._lane_shift = LaneShiftIndicator(self._bp_params)
    self._brakes_on = False
    self._brake_kind = BrakeKind.NONE
    self.speed_right = 0
    self._gradient_rect = None  # BluePilot: Full-width rect for header gradient
    self.map_status: str | None = None  # BluePilot: set each frame by AugmentedRoadViewBP from ModelRendererBP

    # BluePilot: Cache params to avoid per-frame disk I/O (refresh every ~60 frames)
    self._param_counter = 0
    self._show_brake_status = self._bp_params.get_bool("ShowBrakeStatus")
    self._hide_v_ego_ui = self._bp_params.get_bool("HideVEgoUI")
    self._show_lateral_control = self._bp_params.get_bool("BpShowLateralControl")
    # BluePilot: the mode and path angle from controllerStateBP (mode None: not published, e.g. non-Ford)
    self._lateral_mode = LateralBadge()

  def set_gradient_rect(self, rect: rl.Rectangle):
    """Set full-width rect for header gradient (when HUD renders offset for confidence ball)."""
    self._gradient_rect = rect

  def get_speed_right(self) -> float:
    return self.speed_right

  def _update_state(self) -> None:
    super()._update_state()

    # BluePilot: Refresh cached params periodically (~1s at 20fps)
    self._param_counter += 1
    if self._param_counter >= 60:
      self._param_counter = 0
      self._show_brake_status = self._bp_params.get_bool("ShowBrakeStatus")
      self._hide_v_ego_ui = self._bp_params.get_bool("HideVEgoUI")
      self._show_lateral_control = self._bp_params.get_bool("BpShowLateralControl")

    if self._show_lateral_control:
      sm = ui_state.sm
      self._lateral_mode.update(sm, time.monotonic())
    self._lane_shift.update(ui_state.sm, ui_state._started_frame)

    # Check brake status if enabled
    if self._show_brake_status:
      sm = ui_state.sm
      if sm.valid['carStateBP']:
        try:
          car_state_bp = sm['carStateBP']
          self._brake_kind = brake_kind_from_car_state_bp(car_state_bp, sm['carState'])
        except (KeyError, AttributeError):
          self._brake_kind = BrakeKind.NONE
      else:
        self._brake_kind = BrakeKind.NONE
    else:
      self._brake_kind = BrakeKind.NONE
    self._brakes_on = self._brake_kind != BrakeKind.NONE

    bp_ui_log.state("HudRendererBP", "brakes_on", self._brakes_on)

  def _render(self, rect: rl.Rectangle) -> None:
    # BluePilot: Draw header gradient at full content width (not offset by confidence ball)
    gradient_rect = self._gradient_rect if self._gradient_rect else rect
    rl.draw_rectangle_gradient_v(
      int(gradient_rect.x), int(gradient_rect.y), int(gradient_rect.width),
      UI_CONFIG.header_height,
      COLORS.HEADER_GRADIENT_START, COLORS.HEADER_GRADIENT_END,
    )

    # HUD elements use the (possibly offset) rect for positioning
    if self.is_cruise_available:
      self._draw_set_speed(rect)
    self._draw_current_speed(rect)

    button_x = rect.x + rect.width - BORDER_SIZE - BUTTON_SIZE
    button_y = rect.y + BORDER_SIZE
    self._steering_wheel.render(rl.Rectangle(button_x, button_y, BUTTON_SIZE, BUTTON_SIZE))
    self._draw_lateral_control_overlay(
      button_x + BUTTON_SIZE / 2,
      button_y + BUTTON_SIZE / 2,
      BUTTON_SIZE,
    )
    self._lane_shift.render(rl.Rectangle(button_x, button_y, BUTTON_SIZE, BUTTON_SIZE), ui_state.is_metric,
                            dev_ui_right=ui_state.developer_ui in (DeveloperUiState.RIGHT, DeveloperUiState.BOTH))

    # SP additions (dev UI, road name, speed limit, SCC, turn signals, circular alerts, rocket fuel)
    self.developer_ui.render(rect)
    self.road_name_renderer.render(rect)
    if self.map_status:  # BluePilot: why the rendered world's map roads don't show, in the road name's place
      draw_map_status(rect, self.map_status,
                      below_road_name=bool(self.road_name_renderer.road_name and ui_state.road_name_toggle))
    self.speed_limit_renderer.render(rect)
    self.smart_cruise_control_renderer.render(rect)
    self.turn_signal_controller.render(rect)
    self.circular_alerts_renderer.render(rect)
    self.rocket_fuel.render(rect, ui_state.sm)

  def _draw_lateral_control_overlay(self, center_x: float, center_y: float, wheel_size: int) -> None:
    """The current lateral control mode as a level badge at the wheel button's lower right (the wheel turns)."""
    if not self._show_lateral_control or self._lateral_mode.mode is None:
      return
    half = wheel_size / 2
    draw_lateral_mode_badge(self._font_bold, self._lateral_mode, center_x + half + LATERAL_BADGE_OVERHANG,
                            center_y + half + LATERAL_BADGE_OVERHANG, LATERAL_BADGE_TEXT_SIZE)

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Override to add brake status red coloring and track speed_right."""
    # BluePilot: Respect "Speedometer: Hide from Onroad Screen" (HideVEgoUI) from Visuals.
    if self._hide_v_ego_ui:
      self.speed_right = 0
      return
    # BluePilot: sunnypilot's speed value, which follows TrueVEgoUI (the stock self.speed is always the cluster speed)
    speed_text = str(round(self.speed_renderer.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(
      rect.x + rect.width / 2 - speed_text_size.x / 2,
      SPEED_CENTER_Y - speed_text_size.y / 2
    )
    self.speed_right = speed_pos.x + speed_text_size.x

    # BluePilot: Show red when braking if brake status is enabled
    speed_color = rl.Color(*brake_color(self._brake_kind), 255) if self._brakes_on else COLORS.WHITE
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, speed_color)

    unit_text = "km/h" if ui_state.is_metric else "mph"
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, SPEED_UNIT_CENTER_Y - unit_text_size.y / 2)
    # Draw drop shadow for readability over camera feed
    shadow_offset = 2
    shadow_pos = rl.Vector2(unit_pos.x + shadow_offset, unit_pos.y + shadow_offset)
    rl.draw_text_ex(self._font_medium, unit_text, shadow_pos, FONT_SIZES.speed_unit, 0, rl.Color(0, 0, 0, 150))
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)
