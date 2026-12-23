"""
BluePilot: Move Over for Trucks' shift in the lane, on the comma 3X onroad view.

Move Over for Trucks (bluepilot/selfdrive/controls/radar/lane_nudge.py) moves the car toward the clear side of its lane
while it passes a truck, or a car close to the line, in the next lane; radard_bp publishes it as laneNudgeBP. BlueCruise
shows the same move on the cluster. BluePilot's cluster display can't on the 16-byte CAN FD Fords (the 2025-26 F-150), so
this screen and the phone's BP view are where the driver sees it.

Two parts, both amber: the lane change animation is blue, and this is not a lane change.

The ribbon, on the road: an amber strip over the driving path, a little wider than it, where the car really is (the
path already carries the move). While the car moves over, a light crosses it toward the side the car is moving to, again
and again; once the car holds its place it is steady. A bright edge marks the side the car moved to. ModelRendererBP
draws it over the camera view's path, RenderedWorld over the rendered road's.

The panel, under the wheel icon, in the park sensors' style (park_sensors_bp.py): your lane's two lines, your car moved
toward the side it is moving to, and the vehicle it is moving away from in the next lane, drawn as a semi truck or a car
(laneNudgeBP.largeLeft / largeRight). Under it, an arrow the way the car moved and how far (cm, or inches). The drawn
move is larger than the real one, which is at most NUDGE_MAX (40 cm), so it reads at a glance.

- Nudging, or holding the move once the blind-spot monitor has the vehicle: amber arrow and outline.
- Boxed in (a vehicle on each side): both vehicles, your car gray, "Boxed in"; it does not move, so no ribbon.
- Moving back to the center after the vehicle has gone: your car alone, coming back; the ribbon's light runs back.

Shown while laneNudgeBP is fresh and enabled (Move Over for Trucks on, with Blendful) and BPShowLaneShift is on.
HudRendererBP draws the panel in the camera view, the minimal view and the rendered world.
"""
import time
from dataclasses import dataclass

import numpy as np
import raylib_nb as rl

from openpilot.selfdrive.ui.bp.onroad.lane_change_bp import Ribbon, draw_ribbons
from openpilot.selfdrive.ui.bp.onroad.park_sensors_bp import PANEL, TRUCK_H, TRUCK_W, draw_truck
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

PARAM = "BPShowLaneShift"
SERVICE = "laneNudgeBP"

# laneNudgeBP.threatSide and .state (lane_nudge.py Side, State)
SIDE_NONE, SIDE_LEFT, SIDE_RIGHT = 0, 1, 2
STATE_IDLE, STATE_NUDGE, STATE_HOLD, STATE_BLOCKED = 0, 1, 2, 3
NUDGE_MAX = 0.40     # m, the most Move Over for Trucks asks for (lane_nudge.NUDGE_MAX)
MIN_SHOWN_M = 0.005  # m: a smaller move is no move
MOVING_M = 0.01      # m between the move and its target: the car is still moving

AMBER = (255, 172, 48)          # not the lane change animation's blue (lane_change_bp.LANE_CHANGE_BLUE)
IDLE_OUTLINE = (200, 205, 212)  # park_sensors_bp.TRUCK_LINE
LINE_COLOR = (235, 238, 242, 150)
OTHER_FILL = (118, 124, 134)
OTHER_LINE = (225, 228, 234)
OTHER_GLASS = (44, 48, 58)
TEXT_COLOR = (255, 255, 255)
MUTED_TEXT = (180, 186, 196)

# Layout at scale 1.0 (comma 3X px)
PANEL_W = 236.0
PAD = 14.0
DIAG_H = 212.0          # the road
TEXT_GAP = 8.0
TEXT_SIZE = 48
LANE_W = 96.0           # your lane in the drawing; the next lanes show up to the panel's edges
LINE_W = 5.0
DASH, DASH_GAP = 22.0, 14.0
CAR_S = 0.365           # your car: park_sensors_bp's truck at this scale (38 x 106)
LINE_CLEAR = 6.0        # px between your car and a lane line at the largest move
CAR_OUTLINE_W = 3.0
SEMI_W, CAB_H, HITCH, TRAILER_H = 42.0, 46.0, 4.0, 146.0
SMALL_W, SMALL_H = 36.0, 80.0
OTHER_AHEAD = 14.0      # px the other vehicle's middle is ahead of yours
ARROW_W, ARROW_GAP = 26.0, 12.0  # the arrow is an equilateral triangle, 30 px tall
BOXED_IN = "Boxed in"

GAP_BELOW_WHEEL = 40.0  # px under the wheel button, below the lateral mode badge
DEV_UI_RIGHT_W = 230.0  # the developer UI's right column (park_sensors_bp.DEV_UI_RIGHT_W)

# The ribbon, in the model frame (m)
RIBBON_PAD = 0.15       # past the path's edges, so its color shows beside the path
RIBBON_NEAR_X = 1.0     # where it starts; the view cuts what it can't show
RIBBON_FAR_X = 40.0     # where it ends, faded out
RIBBON_LEAD_GAP = 3.0   # short of the lead car
RIBBON_SAMPLES = 24
FILL_ALPHA = 0.30
EDGE_W = 0.14           # the bright edge on the side the car moved to
EDGE_ALPHA = 0.9
SWEEP_S = 1.1           # s for the light to cross the ribbon once
SWEEP_BANDS = 10
SWEEP_W = 0.35          # the light's half width, as a fraction of the ribbon's width
SWEEP_ALPHA = 0.6

HOLD_S = 1.0            # s it stays after the move ends: the state flickers at a trigger's edge
FADE_IN_S, FADE_OUT_S = 0.15, 0.4
PARAM_REFRESH_S = 1.0


@dataclass(frozen=True)
class LaneShift:
  """What the panel draws, from one laneNudgeBP."""
  offset: float = 0.0    # m, left-positive
  target: float = 0.0    # m, left-positive: where the move is heading
  side: int = SIDE_NONE  # where the vehicle is: the car moves the other way
  state: int = STATE_IDLE
  large_left: bool = False
  large_right: bool = False

  @property
  def active(self) -> bool:
    """Moving over, holding the move, boxed in, or not yet back in the middle."""
    return self.state in (STATE_NUDGE, STATE_HOLD, STATE_BLOCKED) or abs(self.offset) >= MIN_SHOWN_M

  @property
  def boxed_in(self) -> bool:
    return self.state == STATE_BLOCKED

  @property
  def motion(self) -> int:
    """The way the car is moving now on the screen: -1 left, +1 right, 0 still (the offset is left-positive)."""
    gap = self.target - self.offset
    if abs(gap) < MOVING_M:
      return 0
    return -1 if gap > 0 else 1

  @property
  def toward(self) -> int:
    """The side the car is moving to, or has moved to: -1 left, +1 right, 0 still in the middle."""
    if self.motion:
      return self.motion
    if abs(self.offset) >= MIN_SHOWN_M:
      return -1 if self.offset > 0 else 1
    return 0

  def vehicles(self) -> list[tuple[int, bool]]:
    """(side, is a truck) of each vehicle to draw: the one moved away from, or both while boxed in."""
    if self.boxed_in:
      return [(SIDE_LEFT, self.large_left), (SIDE_RIGHT, self.large_right)]
    if self.state in (STATE_NUDGE, STATE_HOLD) and self.side in (SIDE_LEFT, SIDE_RIGHT):
      return [(self.side, self.large_left if self.side == SIDE_LEFT else self.large_right)]
    return []


def shift_from_msg(msg) -> LaneShift:
  """A laneNudgeBP as the panel's state; nothing while it is not enabled (a shadow computation, nothing moves)."""
  if not msg.enabled:
    return LaneShift()
  return LaneShift(float(msg.offset), float(msg.target), int(msg.threatSide), int(msg.state), bool(msg.largeLeft),
                   bool(msg.largeRight))


def shift_px(offset: float, scale: float = 1.0) -> float:
  """Screen px right of the lane's middle the car is drawn at: the most room it has in the drawing at NUDGE_MAX."""
  room = ((LANE_W - TRUCK_W * CAR_S) / 2 - LINE_CLEAR) * scale
  return -max(-1.0, min(1.0, offset / NUDGE_MAX)) * room


def amount_text(offset: float, metric: bool) -> str:
  """How far the car moved, in whole cm or inches."""
  m = abs(offset)
  return f"{round(m * 100)} cm" if metric else f"{round(m * 39.37)} in"


def panel_size(scale: float = 1.0) -> tuple[float, float]:
  return PANEL_W * scale, (2 * PAD + DIAG_H + TEXT_GAP + TEXT_SIZE) * scale


def panel_rect(wheel: rl.Rectangle, dev_ui_right: bool, scale: float = 1.0) -> rl.Rectangle:
  """Under the wheel button, lined up with its right edge; left of the developer UI's right column when that shows."""
  w, h = panel_size(scale)
  right = wheel.x + wheel.width - (DEV_UI_RIGHT_W if dev_ui_right else 0.0)
  return rl.Rectangle(right - w, wheel.y + wheel.height + GAP_BELOW_WHEEL * scale, w, h)


def _fresh(sm, started_frame: int) -> bool:
  """A laneNudgeBP from this drive that is still arriving and valid (radard_bp sends an invalid one after a failure)."""
  return (SERVICE in sm.data and sm.recv_frame.get(SERVICE, 0) > started_frame and bool(sm.alive.get(SERVICE))
          and bool(sm.valid.get(SERVICE)))


def _dashed_line(x: float, top: float, bottom: float, s: float, color: rl.Color) -> None:
  y = top
  while y < bottom:
    rl.draw_rectangle_rec(rl.Rectangle(x - LINE_W * s / 2, y, LINE_W * s, min(DASH * s, bottom - y)), color)
    y += (DASH + DASH_GAP) * s


def _draw_semi(cx: float, cy: float, s: float, a: float) -> None:
  """A semi truck from above, front up: the cab, then the trailer."""
  w, total = SEMI_W * s, (CAB_H + HITCH + TRAILER_H) * s
  top = cy - total / 2
  fill, line, glass = rl.Color(*OTHER_FILL, int(255 * a)), rl.Color(*OTHER_LINE, int(230 * a)), rl.Color(*OTHER_GLASS, int(255 * a))
  cab = rl.Rectangle(cx - w / 2 + 2 * s, top, w - 4 * s, CAB_H * s)
  rl.draw_rectangle_rounded(cab, 0.35, 8, fill)
  rl.draw_rectangle_rounded_lines_ex(cab, 0.35, 8, 2.5 * s, line)
  rl.draw_rectangle_rounded(rl.Rectangle(cab.x + 5 * s, cab.y + 8 * s, cab.width - 10 * s, 10 * s), 0.4, 6, glass)
  trailer = rl.Rectangle(cx - w / 2, top + (CAB_H + HITCH) * s, w, TRAILER_H * s)
  rl.draw_rectangle_rounded(trailer, 0.08, 6, fill)
  rl.draw_rectangle_rounded_lines_ex(trailer, 0.08, 6, 2.5 * s, line)


def _draw_small(cx: float, cy: float, s: float, a: float) -> None:
  """A car from above, front up."""
  body = rl.Rectangle(cx - SMALL_W * s / 2, cy - SMALL_H * s / 2, SMALL_W * s, SMALL_H * s)
  rl.draw_rectangle_rounded(body, 0.45, 10, rl.Color(*OTHER_FILL, int(255 * a)))
  rl.draw_rectangle_rounded_lines_ex(body, 0.45, 10, 2.5 * s, rl.Color(*OTHER_LINE, int(230 * a)))
  glass = rl.Color(*OTHER_GLASS, int(255 * a))
  inset = 5 * s
  rl.draw_rectangle_rounded(rl.Rectangle(body.x + inset, body.y + 0.2 * body.height, body.width - 2 * inset, 0.16 * body.height),
                            0.4, 6, glass)
  rl.draw_rectangle_rounded(rl.Rectangle(body.x + inset, body.y + 0.72 * body.height, body.width - 2 * inset, 0.1 * body.height),
                            0.4, 6, glass)


def _draw_arrow(cx: float, cy: float, direction: int, s: float, color: rl.Color) -> None:
  """A solid triangle pointing left (direction -1) or right (+1), ARROW_W across, centered on (cx, cy). Its corners go
  counter-clockwise on the screen, as raylib's triangle fan needs."""
  half_w, half_h = ARROW_W * s / 2, ARROW_W * s / 3 ** 0.5  # equilateral: as tall as 2 / sqrt(3) of its width
  tip, back = cx + direction * half_w, cx - direction * half_w
  corners = [rl.Vector2(back, cy - half_h), rl.Vector2(back, cy + half_h)]
  if direction < 0:
    corners.reverse()
  pts = [rl.Vector2(tip, cy)] + corners
  rl.draw_triangle_fan(pts, len(pts), color)


def draw_lane_shift(panel: rl.Rectangle, shift: LaneShift, metric: bool, font: rl.Font, alpha: float = 1.0,
                    scale: float = 1.0) -> None:
  a = max(0.0, min(1.0, alpha))
  if a <= 0.0:
    return
  s = scale
  rl.draw_rectangle_rounded(panel, 0.12, 12, rl.Color(*PANEL[:3], int(PANEL[3] * a)))
  cx = panel.x + panel.width / 2
  top, bottom = panel.y + PAD * s, panel.y + (PAD + DIAG_H) * s
  line = rl.Color(*LINE_COLOR[:3], int(LINE_COLOR[3] * a))
  for x in (cx - LANE_W * s / 2, cx + LANE_W * s / 2):
    _dashed_line(x, top, bottom, s, line)

  mid = (top + bottom) / 2
  for side, truck in shift.vehicles():
    vx = cx + (-1 if side == SIDE_LEFT else 1) * LANE_W * s
    (_draw_semi if truck else _draw_small)(vx, mid - OTHER_AHEAD * s, s, a)

  moving = not shift.boxed_in and abs(shift.offset) >= MIN_SHOWN_M
  car_w, car_h = TRUCK_W * CAR_S * s, TRUCK_H * CAR_S * s
  car_x = cx + shift_px(shift.offset, s)
  draw_truck(rl.Rectangle(car_x - car_w / 2, mid - car_h / 2, car_w, car_h), CAR_S * s, a,
             outline=AMBER if moving else IDLE_OUTLINE, outline_w=CAR_OUTLINE_W * s)

  # the arrow the way the car moved and how far, or why it doesn't move
  text_y = bottom + TEXT_GAP * s
  if moving:
    text = amount_text(shift.offset, metric)
    size = measure_text_cached(font, text, int(TEXT_SIZE * s))
    width = ARROW_W * s + ARROW_GAP * s + size.x
    left = cx - width / 2
    direction = -1 if shift.offset > 0 else 1  # the offset is left-positive
    _draw_arrow(left + ARROW_W * s / 2, text_y + size.y / 2, direction, s, rl.Color(*AMBER, int(255 * a)))
    rl.draw_text_ex(font, text, rl.Vector2(left + (ARROW_W + ARROW_GAP) * s, text_y), TEXT_SIZE * s, 0,
                    rl.Color(*TEXT_COLOR, int(255 * a)))
  elif shift.boxed_in:
    size = measure_text_cached(font, BOXED_IN, int(TEXT_SIZE * s))
    rl.draw_text_ex(font, BOXED_IN, rl.Vector2(cx - size.x / 2, text_y), TEXT_SIZE * s, 0, rl.Color(*MUTED_TEXT, int(255 * a)))


def shift_ribbons(shift: LaneShift, alpha: float, clock: float, path: np.ndarray, half_w: float,
                  near_x: float = RIBBON_NEAR_X, lead_d: float | None = None) -> list[Ribbon]:
  """The ribbon's shapes over the driving path, (N,3) points x forward, y right, z down, in the order they are drawn:
  the strip, the light crossing it while the car moves, the edge on the side it moved to. half_w: the drawn path's half
  width. lead_d: m to the lead car, where it ends short of. None of it while the car is in the middle and still."""
  a = max(0.0, min(1.0, alpha))
  d = shift.toward
  if a <= 0.0 or d == 0 or path.shape[0] < 2:
    return []
  far = min(RIBBON_FAR_X, float(path[-1, 0]))
  if lead_d is not None:
    far = min(far, lead_d - RIBBON_LEAD_GAP)
  if far <= near_x + 1.0:
    return []
  u = np.linspace(0.0, 1.0, RIBBON_SAMPLES)
  xs = (near_x + (far - near_x) * u * u).astype(np.float32)  # closer together near the car, where it is large
  ys = np.interp(xs, path[:, 0], path[:, 1]).astype(np.float32)
  zs = (np.interp(xs, path[:, 0], path[:, 2]) if path.shape[1] > 2 else np.zeros_like(xs)).astype(np.float32)
  hw = half_w + RIBBON_PAD

  def strip(lo: float, hi: float, strength: float) -> Ribbon:
    """lo..hi m right of the path's middle."""
    return Ribbon(np.stack([xs, ys + lo, zs], axis=-1), np.stack([xs, ys + hi, zs], axis=-1),
                  (*AMBER, int(255 * strength * a)), over_path=True)

  out = [strip(-hw, hw, FILL_ALPHA)]
  if shift.motion:
    # the light: from beyond the side the car leaves to beyond the side it moves to, then again
    head = -SWEEP_W + ((clock / SWEEP_S) % 1.0) * (1.0 + 2.0 * SWEEP_W)
    for i in range(SWEEP_BANDS):
      lo_f, hi_f = i / SWEEP_BANDS, (i + 1) / SWEEP_BANDS  # 0 at the side it leaves, 1 at the side it moves to
      strength = SWEEP_ALPHA * max(0.0, 1.0 - abs((lo_f + hi_f) / 2 - head) / SWEEP_W)
      if strength <= 0.01:
        continue
      y0, y1 = d * (2.0 * lo_f - 1.0) * hw, d * (2.0 * hi_f - 1.0) * hw
      out.append(strip(min(y0, y1), max(y0, y1), strength))
  out.append(strip(hw - EDGE_W, hw, EDGE_ALPHA) if d > 0 else strip(-hw, -hw + EDGE_W, EDGE_ALPHA))
  return out


def draw_shift_ribbons(rect: rl.Rectangle, ribbons: list[Ribbon], project) -> None:
  """Draw the ribbon with a view's projection (lane_change_bp.draw_ribbons)."""
  draw_ribbons(rect, ribbons, project)


class LaneShiftIndicator:
  """The setting, laneNudgeBP and the fade. update() once per frame, then render() with the wheel button's rect for
  the panel, or ribbons() with the driving path for the ribbon."""

  def __init__(self, params=None, scale: float = 1.0):
    self._params = params
    self._scale = scale
    self._enabled = False
    self._param_checked = -1e9
    self._shown = LaneShift()  # what is drawn: the last active state, held through the fade
    self._last_active = -1e9
    self._alpha = 0.0
    self._t: float | None = None
    self._clock = 0.0  # s, the ribbon's light

  def _refresh_param(self, now: float) -> None:
    if now - self._param_checked < PARAM_REFRESH_S:
      return
    self._param_checked = now
    if self._params is None:
      from openpilot.common.params import Params
      self._params = Params()
    try:
      self._enabled = bool(self._params.get(PARAM, return_default=True))
    except Exception:
      self._enabled = False

  def update(self, sm, started_frame: int, now: float | None = None) -> None:
    now = time.monotonic() if now is None else now
    dt = 0.0 if self._t is None else max(0.0, min(0.1, now - self._t))
    self._t = now
    self._clock += dt
    self._refresh_param(now)

    shift = shift_from_msg(sm[SERVICE]) if self._enabled and _fresh(sm, started_frame) else LaneShift()
    if shift.active:
      self._last_active = now
      self._shown = shift

    target = 1.0 if self._enabled and now - self._last_active < HOLD_S else 0.0
    step = dt / (FADE_IN_S if target > self._alpha else FADE_OUT_S)
    self._alpha = min(target, self._alpha + step) if target > self._alpha else max(target, self._alpha - step)

  @property
  def visible(self) -> bool:
    return self._alpha > 0.0

  @property
  def shown(self) -> LaneShift:
    return self._shown

  def ribbons(self, path: np.ndarray, half_w: float, near_x: float = RIBBON_NEAR_X,
              lead_d: float | None = None) -> list[Ribbon]:
    """The ribbon's shapes this frame (shift_ribbons); nothing while hidden."""
    if not self.visible:
      return []
    return shift_ribbons(self._shown, self._alpha, self._clock, path, half_w, near_x, lead_d)

  def draw_ribbons(self, rect: rl.Rectangle, path: np.ndarray, half_w: float, project, near_x: float = RIBBON_NEAR_X,
                   lead_d: float | None = None) -> None:
    """Draw the ribbon over a view's path; project: (N,3) model-frame points to (N,2) screen points."""
    if shapes := self.ribbons(path, half_w, near_x, lead_d):
      draw_shift_ribbons(rect, shapes, project)

  def render(self, wheel: rl.Rectangle, metric: bool, dev_ui_right: bool = False) -> None:
    if not self.visible:
      return
    draw_lane_shift(panel_rect(wheel, dev_ui_right, self._scale), self._shown, metric, gui_app.font(FontWeight.BOLD),
                    self._alpha, self._scale)
