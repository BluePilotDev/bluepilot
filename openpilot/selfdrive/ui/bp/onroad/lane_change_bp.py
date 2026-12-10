"""
BluePilot: the lane change animation, for the comma 3X camera view and the rendered world.

A thin blue line curves from your car into the center of the lane you are moving to, then runs on along that lane.
While openpilot waits to change lanes (preLaneChange) it pulses, red while the blind spot on that side is occupied,
and shows the move ahead of you. Once the change starts, the curve's end is where openpilot's plan reaches the new
lane's center, so the line is the way the car is about to go: it starts at the car every frame, and as the car
moves over the curve straightens under it. A light runs along it toward the new lane. Once you cross the line, it
fades out. The new lane is tinted faintly under it.

The lane is held by its two lines: the one you cross and the next one out. The model numbers its lane lines from
your lane, so once you are over the line it renumbers them: your old lane's line becomes the new lane's, and the
lane you moved into becomes lines 1 and 2. That moment is found from your lane's center jumping toward the side you
moved to, or from your lane's lines coming back (their confidence drops near zero while you straddle the line).
The held lines then follow the new numbers, steadied, so the curve stays on the same lane.

This module keeps the state and builds the shapes in the model frame (x forward, y right, z down, in m). Each view
projects and draws them: ModelRendererBP through the road camera, RenderedWorld through its chase camera. Ribbons
with over_path set are drawn over the driving path, the rest under it. BPLaneChangeAnimation turns it on.
"""
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.selfdrive.ui.bp.lib.gradients import vertical_gradient
from openpilot.system.ui.lib.polygon import draw_polygon

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_BLUE = (40, 150, 255)    # the lane you are moving into
LANE_CHANGE_BLOCKED = (255, 70, 50)  # ... while the blind spot on that side is occupied
LANE_FILL_ALPHA = 0.12               # the new lane's tint, under the curve
CURVE_ALPHA = 0.95
GLOW_ALPHA = 0.28
RUNNER_ALPHA = 1.0

PULSE_HZ = 1.4         # while waiting to start, about a turn signal's rate
RUN_S = 1.0            # s for the light to run the curve once
RUN_LEN = 0.22         # the light's length, as a fraction of the curve up to the new lane
LEVEL_TAU = 0.12       # s: fade in and out
LINE_TAU = 0.2         # s: how slowly the held lines follow the model
MODEL_DT = 0.05        # s between model frames
CROSSED_FADE_S = 1.2   # s: the highlight fades out over this after you cross
CENTER_JUMP_FRAC = 0.3  # a jump of your lane's center by this fraction of a lane, toward the side: you crossed
JUMP_WINDOW = 10        # model frames (0.5 s) the jump may take
LOST_PROB, BACK_PROB = 0.2, 0.4  # your lane's lines are lost while you straddle the line, and back once over it
MIN_LANE_M = 1.5       # m: narrower than this is not a lane
DEFAULT_LANE_M = 3.6   # m: the lane's width when the next line out is not seen
LANE_NEAR_X, LANE_FAR_X = 0.0, 60.0
REF_X = 10.0           # m ahead: where lines are matched from frame to frame
LINE_INSET = 0.12      # m: keep the fill off the painted lines

CURVE_HALF_W = 0.3     # m: the line's half width (bold, but narrow enough to read as a line, not a lane)
GLOW_HALF_W = 0.75     # m: the soft glow around it
RUNNER_HALF_W = 0.34   # m: the light that runs along it: the line, brighter
RUNNER_LIGHTEN = 0.4   # how far toward white the light is
CURVE_SAMPLES = 40
MERGE_S = 3.0          # s of driving the curve takes to reach the new lane's center before the change starts
MERGE_MIN_X, MERGE_MAX_X = 12.0, 70.0  # m ahead the curve reaches the new lane's center
MERGE_TAU = 0.3        # s: how slowly the curve's end follows the plan
MERGE_TOL = 0.35       # m: the plan is in the new lane once it is this close to the lane's center
TAIL_X = 25.0          # m the line runs on along the new lane past where it reaches it


@dataclass
class Ribbon:
  """A strip between two edges, (N,3) each, near to far, in the model frame."""
  left: np.ndarray
  right: np.ndarray
  color: tuple[int, int, int, int]
  fade: bool = True        # the far end fades out
  over_path: bool = False  # drawn over the driving path


class HeldLine:
  """One lane line held by position: the model line nearest to where it was, steadied."""

  def __init__(self, line: np.ndarray):
    self.raw = line
    self.ref = _y(line, REF_X)

  def follow(self, line: np.ndarray, dt: float) -> None:
    self.raw = line
    self.ref += (dt / (LINE_TAU + dt)) * (_y(line, REF_X) - self.ref)

  def points(self, xs: np.ndarray) -> np.ndarray:
    """(N,2): y and z at xs, the model's shape moved to the steadied position."""
    yz = _at(self.raw, xs)
    yz[:, 0] += self.ref - _y(self.raw, REF_X)
    return yz


def smootherstep(t: np.ndarray) -> np.ndarray:
  """0 to 1 with no slope and no curvature at either end: the curve leaves your lane and meets the new one
  straight."""
  t = np.clip(t, 0.0, 1.0)
  return t * t * t * (t * (6.0 * t - 15.0) + 10.0)


def merge_preview(v_ego: float) -> float:
  """m ahead the curve reaches the new lane before the change starts: MERGE_S of driving."""
  return float(np.clip(max(v_ego, 0.0) * MERGE_S, MERGE_MIN_X, MERGE_MAX_X))


class LaneChangeOverlay:
  """Follows openpilot's lane change and builds the animation's shapes."""

  def __init__(self):
    self.direction = 0      # -1 left, +1 right, 0 none
    self.waiting = False    # preLaneChange: the lane change waits to start
    self.changing = False   # laneChangeStarting
    self.blocked = False    # the blind spot on the lane change side is occupied
    self.crossed = False    # you are over the line, in the new lane
    self.level = 0.0        # 0..1: how visible the whole animation is
    self.merge_x = merge_preview(0.0)  # m ahead: where the curve reaches the new lane's center
    self._t = 0.0           # animation clock (s)
    self._since_cross = 0.0
    self._cross: HeldLine | None = None  # the line you cross
    self._outer: HeldLine | None = None  # the next line out: the new lane's far side
    self._width = DEFAULT_LANE_M
    self._centers: list[float] = []      # your lane's center at REF_X, recent model frames
    self._lines_lost = False
    self._plan_merge: float | None = None  # m ahead the plan reaches the new lane's center, from the last model frame

  @property
  def visible(self) -> bool:
    return self.level > 0.01 and self.direction != 0 and self._cross is not None

  def update(self, state, direction, blindspot_left: bool, blindspot_right: bool, lines: list[np.ndarray] | None,
             probs, dt: float, path: np.ndarray | None = None, v_ego: float = 0.0) -> None:
    """state, direction: modelV2.meta.laneChangeState and laneChangeDirection. lines, probs: the four lane lines,
    (N,3) points with x increasing, and their confidence, from a new model frame; None when no new frame arrived.
    path: the model's plan from that frame, (N,>=2) in the same frame as the lines. v_ego: m/s."""
    active = state in (LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting)
    side = -1 if direction == LaneChangeDirection.left else 1 if direction == LaneChangeDirection.right else 0
    ok = lines is not None and len(lines) == 4 and all(ln.shape[0] >= 2 for ln in lines)
    if active and side != 0:
      if side != self.direction or not (self.waiting or self.changing):
        self._start(side, lines if ok else None, v_ego)
      self.waiting = state == LaneChangeState.preLaneChange
      self.changing = state == LaneChangeState.laneChangeStarting
      self.blocked = blindspot_left if side < 0 else blindspot_right
    else:
      self.waiting = self.changing = False

    if ok and self.direction != 0:
      assert lines is not None
      if self._cross is None:
        self._start(self.direction, lines, v_ego)
      else:
        self._follow(lines, probs, MODEL_DT)
      self._plan_merge = self._find_plan_merge(path)

    self._update_merge(v_ego, dt)
    self._t += dt
    if self.crossed:
      self._since_cross += dt
    target = 0.0
    if self.waiting or self.changing:
      target = max(0.0, 1.0 - self._since_cross / CROSSED_FADE_S) if self.crossed else 1.0
    self.level += (dt / (LEVEL_TAU + dt)) * (target - self.level)
    if self.level <= 0.01 and not (self.waiting or self.changing):
      self.direction = 0
      self._cross = self._outer = None

  def _start(self, side: int, lines: list[np.ndarray] | None, v_ego: float = 0.0) -> None:
    self.direction = side
    self.crossed = False
    self._since_cross = 0.0
    self._t = 0.0
    self._cross = self._outer = None
    self._centers = []
    self._lines_lost = False
    self._plan_merge = None
    self.merge_x = merge_preview(v_ego)
    if lines is None:
      return
    a, b = (1, 0) if side < 0 else (2, 3)  # your lane's line on that side, and the next one out
    self._cross, self._outer = HeldLine(lines[a]), HeldLine(lines[b])
    width = side * (self._outer.ref - self._cross.ref)
    self._width = width if width > MIN_LANE_M else DEFAULT_LANE_M

  def _follow(self, lines: list[np.ndarray], probs, dt: float) -> None:
    assert self._cross is not None
    s = self.direction
    center = (_y(lines[1], REF_X) + _y(lines[2], REF_X)) / 2
    if self.changing and not self.crossed:
      jumped = any(s * (center - c) > CENTER_JUMP_FRAC * self._width for c in self._centers)
      p = min(float(probs[1]), float(probs[2])) if probs is not None and len(probs) >= 3 else 1.0
      self._lines_lost = self._lines_lost or p < LOST_PROB
      if jumped or (self._lines_lost and p > BACK_PROB):
        self.crossed = True
        self._since_cross = 0.0
    self._centers = (self._centers + [center])[-JUMP_WINDOW:]
    if self.crossed:  # the lane you moved into is yours now: lines 1 and 2
      a, b = (2, 1) if s < 0 else (1, 2)
    else:
      a, b = (1, 0) if s < 0 else (2, 3)
    self._cross.follow(lines[a], dt)
    if self._outer is None:
      self._outer = HeldLine(lines[b])
    else:
      self._outer.follow(lines[b], dt)

  def _center(self, xs: np.ndarray) -> np.ndarray:
    """(N,2): the new lane's center, y and z, at xs."""
    assert self._cross is not None
    cross = self._cross.points(xs)
    if self._outer is not None:
      return (cross + self._outer.points(xs)) / 2
    out = cross.copy()
    out[:, 0] += self.direction * self._width / 2
    return out

  def _find_plan_merge(self, path: np.ndarray | None) -> float | None:
    """m ahead where the plan first comes within MERGE_TOL of the new lane's center; None when it does not within
    MERGE_MAX_X (the plan has not turned yet) or there is no plan."""
    if path is None or self._cross is None or path.shape[0] < 2 or not self.changing or self.crossed:
      return None
    keep = (path[:, 0] >= MERGE_MIN_X) & (path[:, 0] <= MERGE_MAX_X)
    if not np.any(keep):
      return None
    px = path[keep, 0]
    near = np.abs(path[keep, 1] - self._center(px)[:, 0]) < MERGE_TOL
    return float(px[int(np.argmax(near))]) if np.any(near) else None

  def _update_merge(self, v_ego: float, dt: float) -> None:
    """Move the curve's end: ahead by MERGE_S of driving while waiting; where the plan reaches the new lane once the
    change starts, or, until the plan turns, nearer by what you drive; near you once you are over."""
    if self.waiting:
      goal = merge_preview(v_ego)
    elif self.changing and not self.crossed:
      if self._plan_merge is None:  # a spot on the road: it comes nearer by what you drive, at once
        self.merge_x = max(MERGE_MIN_X, self.merge_x - max(v_ego, 0.0) * dt)
        return
      goal = self._plan_merge
    else:
      goal = MERGE_MIN_X
    goal = float(np.clip(goal, MERGE_MIN_X, MERGE_MAX_X))
    self.merge_x += (dt / (MERGE_TAU + dt)) * (goal - self.merge_x)

  def shapes(self, near_x: float = LANE_NEAR_X, far_x: float = LANE_FAR_X, start_y: float = 0.0) -> list[Ribbon]:
    """The animation's shapes for this frame, in the order they are drawn: the lane's tint, then the curve's glow,
    the curve and the light running along it. start_y: m right where your car is at near_x (the path's start)."""
    if not self.visible:
      return []
    assert self._cross is not None
    far = min(far_x, float(self._cross.raw[-1, 0]))
    if far <= near_x + 1.0:
      return []
    rgb = LANE_CHANGE_BLOCKED if self.blocked and not self.crossed else LANE_CHANGE_BLUE
    pulse = self._pulse() if self.waiting else 1.0
    out = []

    xs = np.linspace(near_x, far, 16, dtype=np.float32)
    cross = self._cross.points(xs)
    if self._outer is not None:
      outer = self._outer.points(xs)
    else:
      outer = cross.copy()
      outer[:, 0] += self.direction * self._width
    left, right = np.minimum(cross[:, 0], outer[:, 0]), np.maximum(cross[:, 0], outer[:, 0])
    if not np.all(right - left > MIN_LANE_M):
      return []
    z = (cross[:, 1] + outer[:, 1]) / 2
    fill_a = int(255 * LANE_FILL_ALPHA * self.level * pulse)
    if fill_a > 0:
      out.append(Ribbon(_pts(xs, left + LINE_INSET, z), _pts(xs, right - LINE_INSET, z), (*rgb, fill_a)))

    curve = self._curve(near_x, far, start_y)
    if curve is None:
      return out
    pts, merge_i = curve
    glow_a = int(255 * GLOW_ALPHA * self.level * pulse)
    line_a = int(255 * CURVE_ALPHA * self.level * pulse)
    if glow_a > 0:
      out.append(Ribbon(*_widen(pts, GLOW_HALF_W), (*rgb, glow_a), over_path=True))
    if line_a > 0:
      out.append(Ribbon(*_widen(pts, CURVE_HALF_W), (*rgb, line_a), over_path=True))
    if self.changing and not self.crossed and merge_i >= 3:
      out += self._runner(pts[:merge_i + 1], rgb)
    return out

  def _curve(self, near_x: float, far_x: float, start_y: float) -> tuple[np.ndarray, int] | None:
    """The curve's points, (N,3) near to far, and the index where it reaches the new lane's center. It follows the
    new lane's center, offset at the start to where you are, the offset dying away to nothing at merge_x."""
    end = min(far_x, self.merge_x + TAIL_X)
    if end <= near_x + 1.0:
      return None
    merge = float(np.clip(self.merge_x, near_x + 1.0, end))
    # half the samples up to the merge, where it bends; the rest along the lane after it
    n0 = CURVE_SAMPLES // 2 + 1
    xs = np.concatenate([np.linspace(near_x, merge, n0), np.linspace(merge, end, CURVE_SAMPLES - n0 + 2)[1:]])
    xs = xs.astype(np.float32)
    center = self._center(xs)
    offset = start_y - float(center[0, 0])
    ys = center[:, 0] + (1.0 - smootherstep((xs - near_x) / max(merge - near_x, 1e-3))) * offset
    return _pts(xs, ys, center[:, 1]), n0 - 1

  def _runner(self, pts: np.ndarray, rgb) -> list[Ribbon]:
    """A brighter stretch of the line that runs along it from your car to the new lane, every RUN_S: its back half
    dimmer than its head, so it reads as light moving along the line rather than a block on the road."""
    seg = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(s[-1])
    if total <= 1.0:
      return []
    head = ((self._t / RUN_S) % 1.0) * (1.0 + RUN_LEN) * total
    r, g, b = (int(c + (255 - c) * RUNNER_LIGHTEN) for c in rgb)
    out = []
    for length, alpha in ((RUN_LEN, 0.45), (RUN_LEN / 2, 1.0)):
      lo, hi = max(0.0, head - length * total), min(total, head)
      if hi - lo < 0.3:
        continue
      ss = np.linspace(lo, hi, 6)
      part = np.stack([np.interp(ss, s, pts[:, i]) for i in range(3)], axis=-1).astype(np.float32)
      out.append(Ribbon(*_widen(part, RUNNER_HALF_W), (r, g, b, int(255 * RUNNER_ALPHA * alpha * self.level)),
                        fade=False, over_path=True))
    return out

  def _pulse(self) -> float:
    return 0.35 + 0.65 * float(np.sin(np.pi * PULSE_HZ * self._t)) ** 2


Projector = Callable[[np.ndarray], np.ndarray]  # (N,3) model-frame points to (N,2) screen points, NaN where hidden


def draw_ribbons(rect: rl.Rectangle, ribbons: list[Ribbon], project: Projector) -> None:
  """Draw the animation's shapes with a view's projection. Depths one side cannot show are dropped."""
  for rb in ribbons:
    left, right = project(rb.left), project(rb.right)
    keep = np.all(np.isfinite(left), axis=1) & np.all(np.isfinite(right), axis=1)
    if int(np.sum(keep)) < 2:
      continue
    left, right = left[keep], right[keep]
    points = np.vstack([left, right[::-1]]).astype(np.float32)
    color = rl.Color(*rb.color)
    if not rb.fade or rect.height <= 0:
      draw_polygon(rect, points, color)
      continue
    near = float((left[0, 1] + right[0, 1]) / 2 - rect.y) / rect.height
    far = float((left[-1, 1] + right[-1, 1]) / 2 - rect.y) / rect.height
    if abs(near - far) < 1e-3:
      draw_polygon(rect, points, color)
      continue
    faded = rl.Color(rb.color[0], rb.color[1], rb.color[2], int(rb.color[3] * 0.15))
    draw_polygon(rect, points, gradient=vertical_gradient(rect, far, near, [faded, color], [0.0, 1.0]))


def _widen(pts: np.ndarray, half_w: float) -> tuple[np.ndarray, np.ndarray]:
  """The two edges of a strip half_w either side of a center line, (N,3) near to far, across the ground: offset
  along its normal rather than straight across the road, so it keeps its width where it bends."""
  d = np.gradient(pts[:, :2], axis=0)
  n = np.stack([-d[:, 1], d[:, 0]], axis=-1) / np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)[:, None]  # to the right
  left, right = pts.copy(), pts.copy()
  left[:, :2] -= n * half_w
  right[:, :2] += n * half_w
  return left, right


def _y(line: np.ndarray, x: float) -> float:
  return float(np.interp(x, line[:, 0], line[:, 1]))


def _at(line: np.ndarray, xs: np.ndarray) -> np.ndarray:
  """A lane line's y (and z when it has one) at xs: (N,2) of y, z."""
  y = np.interp(xs, line[:, 0], line[:, 1])
  z = np.interp(xs, line[:, 0], line[:, 2]) if line.shape[1] > 2 else np.zeros_like(xs)
  return np.stack([y, z], axis=-1).astype(np.float32)


def _pts(xs: np.ndarray, ys: np.ndarray, zs: np.ndarray) -> np.ndarray:
  return np.stack([xs, ys, zs], axis=-1).astype(np.float32)
