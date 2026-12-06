"""
BluePilot: the Dashboard theme, comma four (MICI).

An instrument panel in place of the road view (no camera, no model overlays), in three parts:

  - bottom 20%, longitudinal: a bar filled with |carState.aEgo|, blue while speeding up and red while slowing
    down. Full scale is the larger of the Ford accel limits panda allows (+2.0 / -3.5 m/s^2,
    opendbc safety/modes/ford.h, the same numbers as CarControllerParams). A green triangle rides the bar at
    |carControl.actuators.accel| while openpilot controls the speed.
  - top 80%, right half, lateral: Ford's cluster wheel (airbag hub with the oval badge, paddle spokes at 3 and 9, a
    slotted lower spoke; bluepilot/assets/icons_mici/dashboard_wheel.png, drawn by make_dashboard_wheel.py) turned to
    carState.steeringAngleDeg. Its rim fills blue from the top (straight ahead) round to where the wheel's top now is,
    like the accel bar on a circle, so the fill grows as the wheel turns away from center and shrinks as it comes back.
    A green triangle outside the rim marks the wheel angle openpilot asks for while it steers (the controller's
    curvature, carControl.actuators.curvature, turned into a wheel angle through the vehicle model with the live steer
    ratio, stiffness and angle offset, as controlsd does in reverse).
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
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# the bar's full scale: the larger of panda's two Ford accel limits
ACCEL_FULL_SCALE = max(abs(CarControllerParams.ACCEL_MAX), abs(CarControllerParams.ACCEL_MIN))

LONG_FRACTION = 0.20  # the bottom 20% is the longitudinal strip

BACKGROUND = rl.Color(12, 12, 16, 255)
DIVIDER = rl.Color(255, 255, 255, 28)
TRACK = rl.Color(255, 255, 255, 30)
TICK = rl.Color(255, 255, 255, 70)
ACCEL_BLUE = rl.Color(45, 125, 255, 255)
DECEL_RED = rl.Color(235, 55, 55, 255)
TARGET_GREEN = rl.Color(40, 220, 90, 255)
RIM_BLUE = rl.Color(45, 125, 255, 255)
# medium grey, easy on the eyes at night; dimmer while openpilot isn't steering
WHEEL_ACTIVE = rl.Color(128, 128, 134, 255)
WHEEL_INACTIVE = rl.Color(62, 62, 66, 255)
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
WHEEL_TRI_H = 14
WHEEL_TRI_W = 9        # half width
WHEEL_TRI_GAP = 3      # rim to triangle tip

# information panel
CAPTION_SIZE = 17
VALUE_SIZE = 50
BADGE_SCALE = 0.42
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


def rim_fill(wheel_deg: float) -> tuple[float, float]:
  """The blue arc on the rim, as raylib start and end angles: from the top round to the wheel's top, a full ring at most."""
  top = screen_angle(0.0)
  return top, top - float(np.clip(wheel_deg, -360.0, 360.0))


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


class DashboardMici(Widget):
  def __init__(self):
    super().__init__()
    self._font_bold = gui_app.font(FontWeight.BOLD)
    self._font_semi = gui_app.font(FontWeight.SEMI_BOLD)
    self._target_angle = TargetWheelAngle()
    self._driver_state = DriverStateRendererBP(DMIconStyle.COMMA_4)
    self._egpu_badge = EgpuBadgeBP(BADGE_SCALE)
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

    # a tick at each whole m/s^2
    for i in range(1, int(ACCEL_FULL_SCALE) + 1):
      x = x0 + width * i / ACCEL_FULL_SCALE
      if x < x0 + width - 1:
        rl.draw_line_ex(rl.Vector2(x, bar_y - 2), rl.Vector2(x, bar_y + BAR_HEIGHT + 2), 1, TICK)

    if target is not None:
      tx = x0 + width * bar_fraction(target)
      fill_triangle((tx, bar_y - 1), (tx - TARGET_TRI_W, bar_y - 1 - TARGET_TRI_H), (tx + TARGET_TRI_W, bar_y - 1 - TARGET_TRI_H),
                    TARGET_GREEN)

  # ---------------- lateral
  def _draw_wheel(self, rect: rl.Rectangle) -> None:
    sm = ui_state.sm
    radius = int(min(rect.width, rect.height) / 2 - WHEEL_TRI_GAP - WHEEL_TRI_H - 4)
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

    # the rim fills blue from straight ahead round to the wheel's top
    rim_in = radius * RIM_INNER
    start, end = rim_fill(angle)
    if abs(end - start) >= 0.5:
      rl.draw_ring(center, rim_in, radius, min(start, end), max(start, end), max(4, int(abs(end - start) / 4)), RIM_BLUE)

    target = self._target_angle.update()
    if target is not None:
      t = math.radians(screen_angle(target))
      ux, uy = math.cos(t), math.sin(t)
      tip_r = radius + WHEEL_TRI_GAP
      base_r = tip_r + WHEEL_TRI_H
      fill_triangle((cx + ux * tip_r, cy + uy * tip_r),
                    (cx + ux * base_r - uy * WHEEL_TRI_W, cy + uy * base_r + ux * WHEEL_TRI_W),
                    (cx + ux * base_r + uy * WHEEL_TRI_W, cy + uy * base_r - ux * WHEEL_TRI_W),
                    TARGET_GREEN)

  # ---------------- information
  def _draw_info(self, rect: rl.Rectangle) -> None:
    inner = rl.Rectangle(rect.x + PANEL_PAD, rect.y + PANEL_PAD, rect.width - 2 * PANEL_PAD, rect.height - 2 * PANEL_PAD)
    row_h = inner.height / 2
    half = inner.width / 2
    self._draw_driver(rl.Rectangle(inner.x, inner.y, half, row_h))
    gpu_cell = rl.Rectangle(inner.x + half, inner.y, half, row_h)
    if self._egpu_badge.update() is not None:
      self._draw_egpu(gpu_cell)
    else:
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
    count = sm['selfdriveState'].personality.raw + 1 if long_on else 0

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
