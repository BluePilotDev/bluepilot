"""
BluePilot: the Dashboard theme, comma four (MICI).

An instrument panel in place of the road view (no camera, no model overlays), in three parts:

  - bottom 20%, longitudinal: a bar filled with |carState.aEgo|, blue while speeding up and red while slowing
    down. Full scale is half the larger of the Ford accel limits panda allows (+2.0 / -3.5 m/s^2,
    opendbc safety/modes/ford.h, the same numbers as CarControllerParams), so 1.75: everyday driving moves the bar,
    and anything harder pins it. A green triangle rides the bar at |carControl.actuators.accel| while openpilot
    controls the speed.
  - top 80%, right half, lateral: Ford's cluster wheel (airbag hub with the oval badge, paddle spokes at 3 and 9, a
    slotted lower spoke; bluepilot/assets/icons_mici/dashboard_wheel.png, drawn by make_dashboard_wheel.py) turned to
    carState.steeringAngleDeg, in Ford-cluster blue. Its rim is an orange steering error gauge while openpilot steers: empty at 12 o'clock when the
    wheel is where openpilot wants it, filling counterclockwise toward 6 o'clock when understeering (the wheel short of
    the requested angle) and clockwise when oversteering (past it); each half is ERROR_FULL_SCALE_DEG (8 deg), more
    pins it. The requested angle is the controller's curvature, carControl.actuators.curvature, turned into a wheel
    angle through the vehicle model with the live steer ratio, stiffness and angle offset, as controlsd does in reverse.
  - top 80%, left half, information, two by two: driver monitoring and the external GPU (chestnut / JetLink) on top,
    lead vehicle speed and lead vehicle time (distance / own speed) below. Without an external GPU, follow distance
    takes the GPU's place.

The host view (MiciAugmentedRoadViewBP) draws alerts, blind-spot edges, the border and the bookmark over it.
Selected with BPThemePack = "dashboard" (theme_pack.DASHBOARD).
"""
import math

import numpy as np
import raylib_nb as rl

from opendbc.car import structs
from opendbc.car.ford.values import CarControllerParams
from opendbc.car.structs import car
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.bp.lib.dm_icon_style import DMIconStyle
from openpilot.selfdrive.ui.bp.onroad.driver_state_bp import DriverStateRendererBP, COMMA_4_ICON_SIZE
from openpilot.selfdrive.ui.bp.onroad.egpu_badge_bp import EgpuBadgeBP
from openpilot.selfdrive.ui.bp.mici.onroad.egpu_watts_icon import REASON_FONT_SIZE, REASON_GAP, EgpuWattsIcon
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.bluepilot.selfdrive.controls.personality_bp import lead_distance_bars  # three arcs for five personalities (#572)

# the bar's full scale: half the larger of panda's two Ford accel limits (the whole range hardly moved it)
ACCEL_FULL_SCALE = max(abs(CarControllerParams.ACCEL_MAX), abs(CarControllerParams.ACCEL_MIN)) / 2
ACCEL_TICK = 0.5

LONG_FRACTION = 0.20  # the bottom 20% is the longitudinal strip

BACKGROUND = rl.Color(12, 12, 16, 255)
DIVIDER = rl.Color(255, 255, 255, 28)
TRACK = rl.Color(255, 255, 255, 30)
TICK = rl.Color(255, 255, 255, 70)
ACCEL_BLUE = rl.Color(45, 125, 255, 255)
DECEL_RED = rl.Color(235, 55, 55, 255)
TARGET_GREEN = rl.Color(40, 220, 90, 255)
# the wheel is Ford-cluster blue, a deeper blue than the accel bar's and kept moderate for night driving; dim while
# openpilot isn't steering. The error fill is orange, so blue keeps meaning "actual" on the accel bar.
WHEEL_ACTIVE = rl.Color(40, 95, 210, 255)
WHEEL_INACTIVE = rl.Color(30, 44, 82, 255)
ERROR_ORANGE = rl.Color(255, 145, 20, 255)
LEAD_GREEN = rl.Color(60, 235, 100, 255)  # the Ford cluster's lead readouts
TEXT_DIM = rl.Color(255, 255, 255, 70)
CAPTION = rl.Color(255, 255, 255, 120)

# lead speed color: green, fading to orange as the lead gets slower than us (as complication.py does from white)
COLOR_DELTA_MS = 4.5
_GREEN = np.array([LEAD_GREEN.r, LEAD_GREEN.g, LEAD_GREEN.b], dtype=float)
_SLOWER = np.array([255, 160, 0], dtype=float)

# longitudinal strip
BAR_SIDE_PAD = 30      # clear of the screen's rounded corners
BAR_HEIGHT = 16
TARGET_TRI_H = 13
TARGET_TRI_W = 9       # half width

# steering wheel: the image's rim runs from RIM_INNER of its radius to its edge (make_dashboard_wheel.py)
WHEEL_TEXTURE = "../../../bluepilot/assets/icons_mici/dashboard_wheel.png"
RIM_INNER = 0.84
WHEEL_MARGIN = 4
# the rim's error gauge: each half (12 to 6 o'clock, either way) is this much steering error
ERROR_FULL_SCALE_DEG = 8.0
# which way the requested turn goes only changes once the request is this far off center (no flicker straight ahead)
TURN_DEADBAND_DEG = 0.5

# information panel
CAPTION_SIZE = 17
VALUE_SIZE = 50
BADGE_SCALE = 0.42
EGPU_ICON_SCALE = 0.85        # with a caption (LOADING or a reason) under it
EGPU_ICON_SCALE_BARE = 1.2    # without one, so the icon takes the caption's room
PANEL_PAD = 14


def fill_triangle(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float], color: rl.Color) -> None:
  """A filled triangle with its corners in either order (raylib only fills one winding)."""
  if (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 0:
    b, c = c, b
  rl.draw_triangle_fan([rl.Vector2(*a), rl.Vector2(*b), rl.Vector2(*c)], 3, color)


def screen_angle(wheel_deg: float) -> float:
  """raylib's angle (0 = right, clockwise, so -90 = up) of a wheel's top at this steering angle (positive = left)."""
  return -90.0 - wheel_deg


def bar_fraction(accel: float) -> float:
  return min(abs(accel) / ACCEL_FULL_SCALE, 1.0)


def turn_sign(desired_deg: float, last: float) -> float:
  """+1 for a left turn requested, -1 for right; near center, whichever it was."""
  if desired_deg > TURN_DEADBAND_DEG:
    return 1.0
  if desired_deg < -TURN_DEADBAND_DEG:
    return -1.0
  return last


def steer_error(desired_deg: float, actual_deg: float, sign: float) -> float:
  """Understeer (+) or oversteer (-) as a fraction of full scale, -1..1: how far the wheel is short of (+) or past (-)
  the requested angle, measured in the requested turn's direction."""
  return float(np.clip(sign * (desired_deg - actual_deg) / ERROR_FULL_SCALE_DEG, -1.0, 1.0))


def error_fill(error: float) -> tuple[float, float]:
  """The rim's arc as raylib start and end angles (clockwise positive): from 12 o'clock, counterclockwise for understeer,
  clockwise for oversteer, half the rim at full scale. Fixed to the screen, not the turning wheel."""
  top = screen_angle(0.0)
  return top, top - 180.0 * error


class TargetWheelAngle:
  """The steering wheel angle openpilot asks for, in degrees (positive left), or None while it isn't steering."""

  def __init__(self):
    self._cp = None
    self._vm: VehicleModel | None = None

  def update(self) -> float | None:
    sm = ui_state.sm
    cp = ui_state.CP
    if cp is None or not sm.valid['carControl'] or not sm['carControl'].latActive:
      return None
    actuators = sm['carControl'].actuators
    if cp.steerControlType == car.CarParams.SteerControlType.angle:
      return float(actuators.steeringAngleDeg)

    # the vehicle model divides by these; without them (no car fingerprinted) there is no angle to show
    if min(cp.wheelbase, cp.tireStiffnessFrontPerMass, cp.tireStiffnessRearPerMass) <= 0:
      return None
    if self._vm is None or self._cp is not cp:
      self._cp, self._vm = cp, VehicleModel(cp)
    lp = sm['vehicleParameters']
    # before the estimator has run, the car's own numbers
    steer_ratio = lp.steerRatio if lp.steerRatio > 0.1 else cp.steerRatio
    stiffness = lp.stiffnessFactor if lp.stiffnessFactor > 0.1 else 1.0
    self._vm.update_params(stiffness, steer_ratio)
    # controlsd: curvature = -VM.calc_curvature(radians(angle - offset), vEgo, roll); this is its inverse
    v_ego = max(sm['carState'].vEgo, 0.0)
    return math.degrees(self._vm.get_steer_from_curvature(-actuators.curvature, v_ego, lp.roll)) + lp.angleOffsetDeg


class _EgpuIconCell(EgpuWattsIcon):
  """The eGPU icon centered in the information panel's cell, in the place of its road view corner. One instance
  draws the states with a caption under them, another (bigger) the states without."""

  def __init__(self, captioned: bool):
    super().__init__(EGPU_ICON_SCALE if captioned else EGPU_ICON_SCALE_BARE)
    self._captioned = captioned
    self._icon_opacity = 1.0  # on the panel's black, not over the road: see-through only dims the power draw

  def _anchor(self, rect: rl.Rectangle) -> tuple[float, float]:
    caption = (REASON_FONT_SIZE + REASON_GAP) * self._s if self._captioned else 0
    return rect.x + rect.width / 2, rect.y + (rect.height - self._icon_h - caption) / 2

  def _render(self, rect: rl.Rectangle) -> None:
    if (self._mode()[0] in ("loading", "failed")) != self._captioned:
      self._alpha_filter.x = 0.0
      return
    super()._render(rect)


class DashboardMici(Widget):
  def __init__(self):
    super().__init__()
    self._font_bold = gui_app.font(FontWeight.BOLD)
    self._font_semi = gui_app.font(FontWeight.SEMI_BOLD)
    self._target_angle = TargetWheelAngle()
    self._driver_state = DriverStateRendererBP(DMIconStyle.COMMA_4)
    # the external GPU in the style BPEgpuBadgeStyle picks: each draws only in its own
    self._egpu_badge = EgpuBadgeBP(BADGE_SCALE)
    self._egpu_icons = (_EgpuIconCell(True), _EgpuIconCell(False))
    self._turn_sign = 1.0
    self._wheel_size = 0
    self._wheel_txt: rl.Texture | None = None
    self._car_txt = self._long_texture('car', 35, 27)
    self._distance_txt = [self._long_texture('distance_1', 32, 7), self._long_texture('distance_2', 40, 9),
                          self._long_texture('distance_3', 48, 11)]

  @staticmethod
  def _long_texture(name: str, width: int, height: int) -> rl.Texture:
    return gui_app.texture(f'icons_mici/longitudinal/{name}.png', width, height, keep_aspect_ratio=False)

  def _render(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rec(rect, BACKGROUND)

    top_h = rect.height * (1.0 - LONG_FRACTION)
    half_w = rect.width / 2
    info_rect = rl.Rectangle(rect.x, rect.y, half_w, top_h)
    lat_rect = rl.Rectangle(rect.x + half_w, rect.y, rect.width - half_w, top_h)
    long_rect = rl.Rectangle(rect.x, rect.y + top_h, rect.width, rect.height - top_h)

    rl.draw_line_ex(rl.Vector2(rect.x + BAR_SIDE_PAD, long_rect.y), rl.Vector2(rect.x + rect.width - BAR_SIDE_PAD, long_rect.y),
                    1, DIVIDER)
    rl.draw_line_ex(rl.Vector2(lat_rect.x, rect.y + PANEL_PAD * 2), rl.Vector2(lat_rect.x, long_rect.y - PANEL_PAD), 1, DIVIDER)

    self._draw_info(info_rect)
    self._draw_wheel(lat_rect)
    self._draw_long(long_rect)

  # ---------------- longitudinal
  def _draw_long(self, rect: rl.Rectangle) -> None:
    sm = ui_state.sm
    a_ego = sm['carState'].aEgo
    cc = sm['carControl']
    target = cc.actuators.accel if sm.valid['carControl'] and cc.longActive else None

    x0 = rect.x + BAR_SIDE_PAD
    width = rect.width - 2 * BAR_SIDE_PAD
    # triangle above the bar, bar in the strip's lower part
    bar_y = rect.y + (rect.height + TARGET_TRI_H - BAR_HEIGHT) / 2
    track = rl.Rectangle(x0, bar_y, width, BAR_HEIGHT)
    rl.draw_rectangle_rounded(track, 0.5, 8, TRACK)

    fill_w = width * bar_fraction(a_ego)
    if fill_w >= 1:
      rl.draw_rectangle_rounded(rl.Rectangle(x0, bar_y, fill_w, BAR_HEIGHT), 0.5, 8, ACCEL_BLUE if a_ego >= 0 else DECEL_RED)

    # a tick every ACCEL_TICK m/s^2
    for i in range(1, int(ACCEL_FULL_SCALE / ACCEL_TICK) + 1):
      x = x0 + width * i * ACCEL_TICK / ACCEL_FULL_SCALE
      if x < x0 + width - 1:
        rl.draw_line_ex(rl.Vector2(x, bar_y - 2), rl.Vector2(x, bar_y + BAR_HEIGHT + 2), 1, TICK)

    if target is not None:
      tx = x0 + width * bar_fraction(target)
      fill_triangle((tx, bar_y - 1), (tx - TARGET_TRI_W, bar_y - 1 - TARGET_TRI_H), (tx + TARGET_TRI_W, bar_y - 1 - TARGET_TRI_H),
                    TARGET_GREEN)

  # ---------------- lateral
  def _draw_wheel(self, rect: rl.Rectangle) -> None:
    sm = ui_state.sm
    radius = int(min(rect.width, rect.height) / 2 - WHEEL_MARGIN)
    size = radius * 2
    if size != self._wheel_size:
      self._wheel_size = size
      self._wheel_txt = gui_app.texture(WHEEL_TEXTURE, size, size)
    wheel = self._wheel_txt
    assert wheel is not None  # loaded just above
    cx = rect.x + rect.width / 2
    cy = rect.y + rect.height / 2
    center = rl.Vector2(cx, cy)

    angle = sm['carState'].steeringAngleDeg
    lat_active = sm.valid['carControl'] and sm['carControl'].latActive
    rl.draw_texture_pro(wheel, rl.Rectangle(0, 0, wheel.width, wheel.height), rl.Rectangle(cx, cy, size, size),
                        rl.Vector2(size / 2, size / 2), -angle, WHEEL_ACTIVE if lat_active else WHEEL_INACTIVE)

    # the rim shows the steering error while openpilot steers
    target = self._target_angle.update()
    if target is None:
      return
    self._turn_sign = turn_sign(target, self._turn_sign)
    start, end = error_fill(steer_error(target, angle, self._turn_sign))
    if abs(end - start) >= 0.5:
      rl.draw_ring(center, radius * RIM_INNER, radius, min(start, end), max(start, end), max(4, int(abs(end - start) / 4)),
                   ERROR_ORANGE)

  # ---------------- information
  def _draw_info(self, rect: rl.Rectangle) -> None:
    inner = rl.Rectangle(rect.x + PANEL_PAD, rect.y + PANEL_PAD, rect.width - 2 * PANEL_PAD, rect.height - 2 * PANEL_PAD)
    row_h = inner.height / 2
    half = inner.width / 2
    self._draw_driver(rl.Rectangle(inner.x, inner.y, half, row_h))
    gpu_cell = rl.Rectangle(inner.x + half, inner.y, half, row_h)
    badge = self._egpu_badge.update() is not None
    if badge:
      self._draw_egpu(gpu_cell)
    for icon in self._egpu_icons:
      icon.render(gpu_cell)
    if not badge and not any(icon.shown for icon in self._egpu_icons):
      self._draw_follow(gpu_cell)  # the stock cluster shows the gap too, so only when the GPU's place is free
    self._draw_lead_speed(rl.Rectangle(inner.x, inner.y + row_h, half, row_h))
    self._draw_lead_time(rl.Rectangle(inner.x + half, inner.y + row_h, half, row_h))

  def _caption(self, cell: rl.Rectangle, text: str) -> float:
    """Draw the cell's caption along its bottom; returns the caption's top."""
    size = measure_text_cached(self._font_semi, text, CAPTION_SIZE)
    y = cell.y + cell.height - size.y
    rl.draw_text_ex(self._font_semi, text, rl.Vector2(cell.x + (cell.width - size.x) / 2, y), CAPTION_SIZE, 0, CAPTION)
    return y

  def _value(self, cell: rl.Rectangle, text: str, bottom: float, color: rl.Color) -> None:
    size = measure_text_cached(self._font_bold, text, VALUE_SIZE)
    y = cell.y + (bottom - cell.y - size.y) / 2
    rl.draw_text_ex(self._font_bold, text, rl.Vector2(cell.x + (cell.width - size.x) / 2, y), VALUE_SIZE, 0, color)

  def _draw_driver(self, cell: rl.Rectangle) -> None:
    bottom = self._caption(cell, "DRIVER")
    icon = COMMA_4_ICON_SIZE
    self._driver_state.set_should_draw(ui_state.is_onroad())
    self._driver_state.render(rl.Rectangle(cell.x + (cell.width - icon) / 2, cell.y + (bottom - cell.y - icon) / 2, icon, icon))

  def _draw_egpu(self, cell: rl.Rectangle) -> None:
    w, h = self._egpu_badge.size()
    self._egpu_badge.draw(cell.x + (cell.width + w) / 2, cell.y + (cell.height + h) / 2)

  def _draw_follow(self, cell: rl.Rectangle) -> None:
    sm = ui_state.sm
    bottom = self._caption(cell, "FOLLOW")
    long_on = ui_state.has_longitudinal_control
    has_lead = sm.alive['longitudinalPlan'] and sm['longitudinalPlan'].hasLead
    count = lead_distance_bars(sm['selfdriveState'].personality.raw, five_bars=False) if long_on else 0  # YOLO and Texas show one (#572)

    stack_h = self._car_txt.height + 6 + sum(t.height + 5 for t in self._distance_txt)
    y = cell.y + (bottom - cell.y - stack_h) / 2
    cx = cell.x + cell.width / 2
    car_alpha = 0.9 if long_on and has_lead else 0.3
    rl.draw_texture_v(self._car_txt, rl.Vector2(cx - self._car_txt.width / 2, y), rl.Color(255, 255, 255, int(255 * car_alpha)))
    y += self._car_txt.height + 6
    for i, txt in enumerate(self._distance_txt):
      alpha = 0.9 if i < count else 0.25
      rl.draw_texture_v(txt, rl.Vector2(cx - txt.width / 2, y), rl.Color(255, 255, 255, int(255 * alpha)))
      y += txt.height + 5

  def _lead(self):
    """radarState's first lead while driving forward, else None."""
    sm = ui_state.sm
    if not sm.valid['radarState']:
      return None
    gear = sm['carState'].gearShifter
    if gear in (structs.CarState.GearShifter.park, structs.CarState.GearShifter.reverse):
      return None
    lead = sm['radarState'].leadOne
    return lead if lead.present else None

  def _draw_lead_speed(self, cell: rl.Rectangle) -> None:
    metric = ui_state.is_metric
    bottom = self._caption(cell, "LEAD KM/H" if metric else "LEAD MPH")
    lead = self._lead()
    if lead is None:
      self._value(cell, "--", bottom, TEXT_DIM)
      return
    conv = CV.MS_TO_KPH if metric else CV.MS_TO_MPH
    speed = max(0.0, ui_state.sm['carState'].vEgoCluster + lead.vRel) * conv
    t = float(np.clip(lead.vRel, -COLOR_DELTA_MS, 0.0)) / -COLOR_DELTA_MS  # 0 same speed or faster, 1 much slower
    rgb = (1 - t) * _GREEN + t * _SLOWER
    self._value(cell, str(round(speed)), bottom, rl.Color(int(rgb[0]), int(rgb[1]), int(rgb[2]), 255))

  def _draw_lead_time(self, cell: rl.Rectangle) -> None:
    bottom = self._caption(cell, "LEAD SEC")
    lead = self._lead()
    v_ego = ui_state.sm['carState'].vEgo
    if lead is None or v_ego < 1.0:
      self._value(cell, "--", bottom, TEXT_DIM)
      return
    self._value(cell, f"{min(lead.dRel / v_ego, 9.9):.1f}", bottom, LEAD_GREEN)
