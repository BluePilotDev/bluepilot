"""
BluePilot: the rendered world, a drawn road scene for the comma 3X Minimal Driving View.

The model's road edges, lane lines and path are drawn from a camera above and just behind you, not through the
road camera's calibration, over a dark sky and ground with distance fog. Pavement seams and roadside posts pass at
your speed, and the lead is a car on the road. Your own vehicle is not drawn: the path starts at the bottom of the
view, where you are.

BPDrivingScene picks it (0 plain, 1 rendered) while BPHideCameraView is on; the BPScene* params turn its parts on
and off. ModelRendererBP owns the model data and the lead smoothing and calls draw() once per frame.

Model frame throughout: x forward from the device (m), y right (m), heights above the road (m). The road is drawn
flat: model heights are ignored.
"""
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np
import raylib_nb as rl

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.bp.onroad.scenic_sky import Palette
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.polygon import draw_polygon, Gradient

DRIVING_SCENE_RENDERED = 1  # BPDrivingScene value that picks the rendered world (0 is the plain view)
DRIVING_SCENE_SCENIC = 2    # the old scenic road: the rendered world with scenery, until migrate_scenic_scene runs
DRIVING_SCENES_DRAWN = (DRIVING_SCENE_RENDERED, DRIVING_SCENE_SCENIC)


def migrate_scenic_scene(params) -> None:
  """The scenic road (scene 2) became the rendered world's scenery setting: a device left on it moves to the rendered
  world with scenery on, so it looks as it did."""
  try:
    if int(params.get("BPDrivingScene", return_default=True) or 0) != DRIVING_SCENE_SCENIC:
      return
    params.put_bool("BPSceneScenery", True, block=True)  # written before it returns: the settings read it next
    params.put("BPDrivingScene", DRIVING_SCENE_RENDERED, block=True)
  except Exception:  # never stop the UI over a setting: scene 2 still reads as the rendered world with scenery
    cloudlog.exception("rendered world: migrating the scenic road")

# Chase camera, in the model frame
CAM_X = -8.0              # m behind the device
CAM_HEIGHT = 7.0          # m above the road: puts a lead under 100 ft below the lead overlay, which then sits
                          # at the top center of the view (ChevronMetricsBP's inverted mode)
FOCAL = 600.0 / 540.0     # focal length, as a fraction of the view height
HORIZON = 0.28            # horizon, as a fraction of the view height from its top
NEAR_X = 2.0              # m: just past the bottom edge of the view

# Depth samples the road, lines and path are drawn at (denser near, where they are large on screen)
XS = np.array([NEAR_X, 4.0, 6.0, 9.0, 12.0, 16.0, 20.0, 25.0, 31.0, 38.0, 46.0, 55.0, 66.0, 79.0,
               94.0, 111.0, 130.0, 152.0, 176.0, 200.0], dtype=np.float32)

CENTER_FROM_PROB, CENTER_FULL_PROB = 0.3, 0.6  # your lane's lines start to set the lane center, then set it alone
REF_IDX = int(np.searchsorted(XS, 10.0))  # the depth sample a lane-center jump is judged at

FOG_START, FOG_END, FOG_MAX = 30.0, 260.0, 0.85

SEAM_SPACING, SEAM_DEPTH, SEAM_MAX_X = 15.0, 0.2, 150.0
POST_SPACING, POST_OFFSET, POST_MAX_X = 40.0, 0.7, 180.0
DASH_PERIOD, DASH_LEN = 12.0, 3.0
STRIPE_SPACING, STRIPE_LEN, STRIPE_MAX_X = 16.0, 8.0, 140.0  # mowing stripes across the grass
GROUND_HALF_W = 120.0     # m each side of you the grass stripes reach (past the view's edges)
SHOULDER_W = 1.2          # m of gravel shoulder beyond each road edge
LANE_BEYOND_M = 2.5       # m of road beyond a line that makes it a line between lanes (drawn dashed when asked)
LINE_HALF_W = 0.075
PATH_HALF_W = 0.9
PATH_END_ROUND = 0.45     # the path's far corners are rounded with this fraction of its half-width there (on screen)
PATH_END_STEPS = 5        # points along each rounded corner
PATH_MAX_HEADING = np.radians(75.0)  # a sharp turn: past this heading the path is no longer drawn by distance ahead
LANE_LINE_MIN_PROB = 0.4   # a line this sure is drawn in full and holds the road wide enough for it
LANE_LINE_FADE_FROM = 0.1   # below this a line is not drawn; between the two it fades
EDGE_TAU = 0.8            # s: how slowly the road's width follows the model's road edges
CENTER_TAU = 0.15         # s: how slowly your lane's center follows the model (short: moving across shows at once)
LINE_TAU = 0.3            # s: how slowly a lane line's distance from your lane's center follows the model
PROB_TAU = 0.5            # s: how slowly a lane line fades in and out
CENTER_JUMP_M = 1.2       # m: a lane-center move this big in one frame is a lane change or a lost line: start over


SKY_TOP = (0, 0, 0)       # near black, as the plain Minimal Driving View is
SKY_BOTTOM = (18, 20, 24)
FOG = (18, 20, 24)
GROUND = (6, 7, 9)
ROAD = (44, 48, 54)
LINE = (228, 232, 238)
SEAM = (255, 255, 255)
POST = (150, 156, 164)
REFLECTOR_LEFT = (255, 196, 40)
REFLECTOR_RIGHT = (240, 240, 240)
CAR = (128, 136, 148)
GLASS = (22, 26, 32)
TIRE = (12, 12, 14)
TAIL = (215, 34, 42)
LEAD_PAD_RADAR = (0, 134, 233)
LEAD_PAD_VISION = (218, 202, 37)


GRASS = (30, 52, 30)      # muted, so the road, lines and path keep their contrast
GRASS_STRIPE = (38, 64, 36)
SHOULDER = (58, 56, 50)

# The rendered world's own colors, as a palette; the scenic road's come from scenic_sky
RENDERED = Palette(
  sky_top=SKY_TOP, sky_bottom=SKY_BOTTOM, fog=FOG, fog_start=FOG_START, fog_end=FOG_END, fog_max=FOG_MAX,
  ground=GROUND, grass=GRASS, grass_stripe=GRASS_STRIPE, shoulder=SHOULDER, road=ROAD, line=LINE, seam=SEAM,
  seam_alpha=0.05, post=POST, car=CAR, glass=GLASS, hills=GROUND, trunk=GROUND, tree=GROUND, stars=0.0, night=0.0,
)

# Scenic: trees beside the road, hills on the horizon, stars, headlights
TREE_SPACING = 12.0       # m between tree slots along the road (one each side; some stay empty)
TREE_SLOTS = int(1200.0 / TREE_SPACING)  # slots before the layout repeats (the travel phase wraps at 1200 m)
TREE_DENSITY = 0.55       # share of slots with a tree
TREE_MAX_X = 190.0
TREE_GAP = (3.0, 19.0)    # m from the shoulder's outer edge to a trunk: nearest, plus up to
TREE_HEIGHT = (5.0, 10.0)
TREE_CROWN_R = (1.6, 3.0)
HILL_STEP_PX = 16.0
# (height, swing, waves per turn, second wave per turn, phase, haze): px at 1080 tall; waves are whole numbers, so
# the skyline closes on itself all the way around
HILLS = ((52.0, 30.0, 9, 24, 1.3, 0.55), (26.0, 18.0, 17, 46, 4.1, 0.25))
STAR_COUNT = 220
HEADLIGHT_X = 60.0        # m your headlights light at night
HEADLIGHT_GLOW = (255, 240, 210)
HEADLIGHT_LAYERS = ((1.0, 9), (0.72, 9), (0.45, 10))  # (width, alpha near you): wide and faint to narrow
TAIL_GLOW = (255, 50, 50)


def fog_t(x, pal: Palette = RENDERED) -> np.ndarray:
  """How far toward the fog color a point x meters ahead is drawn (0 near, the palette's fog_max far)."""
  return np.clip((np.asarray(x, dtype=np.float32) - pal.fog_start) / (pal.fog_end - pal.fog_start), 0.0, 1.0) * pal.fog_max


def fogged(color: tuple, x: float, alpha: int = 255, pal: Palette = RENDERED) -> rl.Color:
  t, fog = float(fog_t(x, pal)), pal.fog
  return rl.Color(int(color[0] + (fog[0] - color[0]) * t), int(color[1] + (fog[1] - color[1]) * t),
                  int(color[2] + (fog[2] - color[2]) * t), int(alpha))


_UNIT_CIRCLE = np.stack([np.cos(_t := np.linspace(0.0, 2.0 * np.pi, 32, endpoint=False)), np.sin(_t)], axis=1)


def draw_ellipse(cx: float, cy: float, rx: float, ry: float, color: rl.Color) -> None:
  """A filled ellipse (raylib_nb has no draw_ellipse)."""
  rl.cpu.target_raylib()
  rl.cpu.polygon(np.ascontiguousarray(_UNIT_CIRCLE * (rx, ry) + (cx, cy), dtype=np.float32), _packed(color))


def mix(a: tuple, b: tuple, t: float) -> tuple:
  return tuple(int(a[i] + (b[i] - a[i]) * t) for i in range(3))


def _packed(color: rl.Color) -> np.ndarray:
  return np.array([color.r | color.g << 8 | color.b << 16 | color.a << 24], np.uint32)


def draw_strip(points, color: rl.Color) -> None:
  """A triangle strip drawn whichever way its triangles wind. raylib_nb's draw_triangle_strip skips the clockwise
  ones, and the scene's quads and ridgelines come out either way round depending on where they are in view."""
  pts = np.ascontiguousarray(points, dtype=np.float32).reshape(-1, 2)
  if len(pts) < 3:
    return
  rl.cpu.target_raylib()
  rl.cpu.triangles(pts, _packed(color), rl.cpu.TRIANGLE_STRIP)


_UNIT_CIRCLE = np.stack([np.cos(_t := np.linspace(0.0, 2.0 * np.pi, 32, endpoint=False)), np.sin(_t)], axis=1)


@dataclass(frozen=True)
class ChaseCamera:
  """Projects model-frame points into a view rectangle from behind and above your vehicle."""
  x: float
  y: float
  width: float
  height: float

  @property
  def focal(self) -> float:
    return FOCAL * self.height

  @property
  def horizon_y(self) -> float:
    return self.y + HORIZON * self.height

  @property
  def center_x(self) -> float:
    return self.x + self.width / 2

  def project(self, xf, yr, h=0.0) -> np.ndarray:
    """(N, 2) screen points for forward distances xf, right offsets yr and heights h (scalars broadcast)."""
    xf, yr, h = np.broadcast_arrays(np.asarray(xf, dtype=np.float32), np.asarray(yr, dtype=np.float32),
                                    np.asarray(h, dtype=np.float32))
    d = np.maximum(xf - CAM_X, 0.5)
    return np.stack([self.center_x + self.focal * yr / d, self.horizon_y + self.focal * (CAM_HEIGHT - h) / d], axis=-1)

  def y_fraction(self, xf: float) -> float:
    """Screen height of the road x meters ahead, as a fraction of the view from its top."""
    return float((self.project(xf, 0.0)[1] - self.y) / self.height)


@dataclass
class SceneModel:
  """The model output the scene draws: each line as (x, y) samples, plus how far ahead to draw."""
  lane_lines: list = field(default_factory=list)      # 4 arrays (N, >=2): x forward, y right
  lane_line_probs: np.ndarray = field(default_factory=lambda: np.zeros(4, dtype=np.float32))
  road_edges: list = field(default_factory=list)      # 2 arrays: left, right
  path: np.ndarray = field(default_factory=lambda: np.empty((0, 3), dtype=np.float32))
  max_x: float = 150.0        # m of road drawn ahead
  path_max_x: float = 100.0   # m of path drawn ahead (the plan's length)


@dataclass
class SceneLead:
  d_rel: float      # m ahead
  y_right: float    # m right of the device
  is_radar: bool


@dataclass
class SceneOptions:
  road_motion: bool = True
  dashed_lines: bool = False
  lead_vehicle: bool = True
  ground: bool = False
  scenery: bool = False


def line_y(line: np.ndarray, xs: np.ndarray) -> np.ndarray:
  """A model line's lateral offset at xs; held flat behind its first point and past its last."""
  return np.interp(xs, line[:, 0], line[:, 1]).astype(np.float32)


def forward_path(path: np.ndarray) -> np.ndarray:
  """The path up to where it stops heading forward.

  The road and path are drawn by distance ahead (one sideways offset per distance). In a sharp turn the path swings
  past 90 degrees and comes back toward you, and read that way it zigzags. So it ends where its heading first passes
  PATH_MAX_HEADING or its distance ahead stops growing. Its first two points are always kept (stopped, they can
  share one distance).
  """
  if path.shape[0] < 3:
    return path
  dx, dy = np.diff(path[:, 0]), np.diff(path[:, 1])
  turned = np.nonzero((dx <= 0) | (np.abs(np.arctan2(dy, dx)) > PATH_MAX_HEADING))[0]
  return path if len(turned) == 0 else path[:max(2, int(turned[0]) + 1)]


Edges = tuple[np.ndarray, np.ndarray]
PathPainter = Callable[[np.ndarray, np.ndarray], None]


def has_road_edges(model: SceneModel) -> bool:
  return len(model.road_edges) >= 2 and all(e.shape[0] >= 2 for e in model.road_edges[:2])


def road_bounds(model: SceneModel, xs: np.ndarray) -> Edges | None:
  """Left and right edge of the drawn road at xs: the road edges, widened to hold every drawn lane line."""
  if not has_road_edges(model):
    return None
  left, right = line_y(model.road_edges[0], xs), line_y(model.road_edges[1], xs)
  for i, ln in enumerate(model.lane_lines):
    if ln.shape[0] >= 2 and model.lane_line_probs[i] >= LANE_LINE_MIN_PROB:
      ys = line_y(ln, xs)
      left, right = np.minimum(left, ys - 0.3), np.maximum(right, ys + 0.3)
  if not np.all(right - left > 1.0):
    return None
  return left, right


def edge_bounds(model: SceneModel, xs: np.ndarray) -> Edges | None:
  """The road's edges at xs as they are, for a model SceneSmoother has already widened and steadied."""
  if not has_road_edges(model):
    return None
  left, right = line_y(model.road_edges[0], xs), line_y(model.road_edges[1], xs)
  return (left, right) if np.all(right - left > 1.0) else None


def dashed_lines(model: SceneModel, at_x: float = 20.0) -> list[bool]:
  """Which lane lines have another lane's width of road beyond them (lines between lanes).

  The model does not say whether a line is painted dashed; this is the guess the dashed option draws from. The
  outermost line on each side, with the road edge close beyond it, stays solid.
  """
  out = [False] * len(model.lane_lines)
  if not has_road_edges(model):
    return out
  xs = np.array([at_x], dtype=np.float32)
  edge_left, edge_right = float(line_y(model.road_edges[0], xs)[0]), float(line_y(model.road_edges[1], xs)[0])
  for i, ln in enumerate(model.lane_lines):
    if ln.shape[0] < 2:
      continue
    y = float(line_y(ln, xs)[0])
    beyond = (y - edge_left) if i < 2 else (edge_right - y)
    out[i] = beyond > LANE_BEYOND_M
  return out


def lane_center(lines: list, probs: np.ndarray, path: np.ndarray, xs: np.ndarray,
                bounds: Edges | None = None) -> np.ndarray:
  """Your lane's center at xs: midway between your lane's lines (sampled at xs) when both are seen; when they are
  not, midway across the road (bounds) or, with no road edges either, your path; a blend in between, so a line
  going unsure moves the center smoothly.

  Midway across the road rather than the path: the road is drawn as distances from this center, steadied, and in a
  turn the path changes shape faster than those distances follow, so the road would take the path's bends.
  """
  if bounds is not None:
    fallback = (bounds[0] + bounds[1]) / 2
  else:
    path = forward_path(path)
    fallback = line_y(path, xs) if path.shape[0] >= 2 else np.zeros_like(xs)
  if len(lines) < 3 or lines[1] is None or lines[2] is None:
    return fallback
  w = float(np.clip((min(probs[1], probs[2]) - CENTER_FROM_PROB) / (CENTER_FULL_PROB - CENTER_FROM_PROB), 0.0, 1.0))
  return w * (lines[1] + lines[2]) / 2 + (1.0 - w) * fallback


class SceneSmoother:
  """Steadies the model's lines and edges from frame to frame, without making the road lag when you move.

  Every line and both road edges are kept as their distance from your lane's center, and those distances are
  filtered: lane lines over LINE_TAU, the road's edges over EDGE_TAU. A width change eases in; a move across the
  road shows almost at once, because the center itself is filtered only over the short CENTER_TAU. The road is widened to hold the lane
  lines before it is filtered, so an outer line coming and going does not snap it wider and narrower. Each line's
  confidence is filtered too, so lines fade in and out instead of popping. The path is
  steadied the same way as the lane lines. A sudden jump of the lane center (the
  model handing your lane over in a lane change) starts everything over from the new frame.
  """

  def __init__(self, line_tau: float = LINE_TAU, edge_tau: float = EDGE_TAU, prob_tau: float = PROB_TAU):
    self.line_tau, self.edge_tau, self.prob_tau = line_tau, edge_tau, prob_tau
    self._lines: list = []                # per lane line: its distance from the lane center at XS, or None
    self._edges: Edges | None = None      # the road's edges as distances from the lane center at XS
    self._probs: np.ndarray | None = None
    self._path: np.ndarray | None = None  # the path's distance from the lane center, at the path's own points
    self._center: np.ndarray | None = None  # your lane's center at XS, filtered
    self._center_ref = 0.0

  def smooth(self, model: SceneModel, dt: float) -> SceneModel:
    xs = XS
    n = len(model.lane_lines)
    probs = np.zeros(n, dtype=np.float32)
    probs[:min(n, len(model.lane_line_probs))] = np.asarray(model.lane_line_probs, dtype=np.float32)[:n]
    lines = [line_y(ln, xs) if ln.shape[0] >= 2 else None for ln in model.lane_lines]
    filtered_probs = probs if self._probs is None or self._probs.shape != probs.shape else self._probs
    bounds = road_bounds(model, xs)  # widened by this frame's lines, then filtered with the edges
    center = lane_center(lines, filtered_probs, model.path, xs, bounds)
    center_ref = float(center[REF_IDX])

    has_path = model.path.shape[0] > 0
    path_off = model.path[:, 1] - np.interp(model.path[:, 0], xs, center) if has_path else np.empty(0, dtype=np.float32)

    restart = (self._probs is None or self._center is None or self._probs.shape != probs.shape or len(self._lines) != n or
               abs(center_ref - self._center_ref) > CENTER_JUMP_M)
    self._center_ref = center_ref
    if restart:
      self._center = center
      self._probs = probs
      self._lines = [None if y is None else y - center for y in lines]
      self._edges = None if bounds is None else (bounds[0] - center, bounds[1] - center)
      self._path = path_off
    else:
      assert self._center is not None and self._probs is not None
      self._center = _ema(self._center, center, dt, CENTER_TAU)
      self._probs = _ema(self._probs, probs, dt, self.prob_tau)
      for i, y in enumerate(lines):
        prev = self._lines[i]
        self._lines[i] = None if y is None else (y - center if prev is None else _ema(prev, y - center, dt, self.line_tau))
      if bounds is None:
        self._edges = None
      elif self._edges is None:
        self._edges = (bounds[0] - center, bounds[1] - center)
      else:
        self._edges = (_ema(self._edges[0], bounds[0] - center, dt, self.edge_tau),
                       _ema(self._edges[1], bounds[1] - center, dt, self.edge_tau))
      same = self._path is not None and self._path.shape == path_off.shape
      self._path = _ema(self._path, path_off, dt, self.line_tau) if same else path_off

    drawn_center = self._center

    def at(offset: np.ndarray) -> np.ndarray:
      return np.stack([xs, drawn_center + offset], axis=-1)

    empty = np.empty((0, 2), dtype=np.float32)
    path = model.path.copy()
    if has_path:
      path[:, 1] = np.interp(path[:, 0], xs, drawn_center) + self._path
    return SceneModel(
      lane_lines=[empty if off is None else at(off) for off in self._lines],
      lane_line_probs=self._probs.copy(),
      road_edges=[] if self._edges is None else [at(self._edges[0]), at(self._edges[1])],
      path=path, max_x=model.max_x, path_max_x=model.path_max_x,
    )


def _ema(prev: np.ndarray, new: np.ndarray, dt: float, tau: float) -> np.ndarray:
  return prev + (dt / (tau + dt)) * (new - prev)


def repeating(phase: float, spacing: float, offset: float, x_min: float, x_max: float) -> np.ndarray:
  """Positions spaced `spacing` apart that slide toward you as `phase` (meters traveled) grows."""
  first = x_min + ((offset - phase - x_min) % spacing)  # the nearest one at or past x_min
  return np.arange(first, x_max, spacing, dtype=np.float32)


def round_far_end(left: np.ndarray, right: np.ndarray, frac: float = PATH_END_ROUND,
                  steps: int = PATH_END_STEPS) -> tuple[np.ndarray, np.ndarray]:
  """Round the far corners of a ribbon's end (left and right edges as screen points, near to far).

  Done on screen, not on the road: the path's end is far away, where a rounding in road meters would be squashed
  flat by perspective. The corners get a radius of frac of the end's half-width, kept within the last segment, so
  the ribbon still ends where it did and stays a strip of left/right pairs that draw_polygon fills.
  """
  if len(left) < 2 or len(right) < 2 or frac <= 0.0:
    return left, right
  end_l, end_r = left[-1].astype(np.float64), right[-1].astype(np.float64)
  center, half = (end_l + end_r) / 2, (end_r - end_l) / 2
  half_w = float(np.hypot(half[0], half[1]))
  ahead = center - (left[-2] + right[-2]) / 2
  seg = float(np.hypot(ahead[0], ahead[1]))
  if half_w < 1.0 or seg < 1e-3:
    return left, right
  across = half / half_w
  fwd = np.array([across[1], -across[0]])
  if fwd @ ahead < 0:
    fwd = -fwd
  r = min(frac * half_w, 0.9 * seg)
  phi = np.linspace(0.0, np.pi / 2, steps + 1)[:, None]
  base = center - fwd * r
  inset, rise = across * r * (1.0 - np.cos(phi)), fwd * r * np.sin(phi)
  cap_l, cap_r = base - half + inset + rise, base + half - inset + rise
  return (np.vstack([left[:-1], cap_l]).astype(np.float32), np.vstack([right[:-1], cap_r]).astype(np.float32))


def _hash01(n: np.ndarray, salt: float) -> np.ndarray:
  """A fixed pseudo-random value in [0, 1) for each slot number: the same slot always gets the same tree."""
  v = np.sin(np.asarray(n, dtype=np.float64) * 12.9898 + salt * 78.233) * 43758.5453
  return (v - np.floor(v)).astype(np.float32)


@dataclass
class SceneTree:
  x: float          # m ahead
  y: float          # m right (of the trunk)
  height: float
  crown_r: float


def tree_layout(phase: float, x_min: float, x_max: float) -> list[tuple[float, int, int]]:
  """(distance ahead, slot, side) for each tree slot between x_min and x_max; side -1 left, 1 right. A slot's trees
  pass at your speed and keep their place in the layout, which repeats every 1200 m."""
  n0 = int(np.ceil((phase + x_min) / TREE_SPACING))
  n1 = int(np.floor((phase + x_max) / TREE_SPACING))
  out = []
  for n in range(n0, n1 + 1):
    slot = n % TREE_SLOTS
    for side in (-1, 1):
      out.append((n * TREE_SPACING - phase, slot, side))
  return out


def scene_trees(phase: float, bounds_at: Callable[[np.ndarray], Edges | None], max_x: float) -> list[SceneTree]:
  """The trees beside the road: some slots stay empty, and each tree stands its own distance out from the shoulder.
  bounds_at gives the road's edges at a set of distances ahead (None: no road, no trees)."""
  slots = tree_layout(phase, NEAR_X + 1.0, min(TREE_MAX_X, max_x + 40.0))
  if not slots:
    return []
  n = np.array([sl for _, sl, _ in slots], dtype=np.float64) * 2 + np.array([sd > 0 for _, _, sd in slots])
  keep = _hash01(n, 1.0) < TREE_DENSITY
  xs = np.array([x for x, _, _ in slots], dtype=np.float32) + (_hash01(n, 2.0) - 0.5) * TREE_SPACING * 0.6
  sides = np.array([sd for _, _, sd in slots], dtype=np.float32)
  keep &= xs > NEAR_X + 1.0
  if not np.any(keep):
    return []
  xs, sides, n = xs[keep], sides[keep], n[keep]
  bounds = bounds_at(xs)
  if bounds is None:
    return []
  edge = np.where(sides < 0, bounds[0], bounds[1])
  gap = SHOULDER_W + TREE_GAP[0] + _hash01(n, 3.0) * TREE_GAP[1]
  ys = edge + sides * gap
  hs = TREE_HEIGHT[0] + _hash01(n, 4.0) * (TREE_HEIGHT[1] - TREE_HEIGHT[0])
  rs = TREE_CROWN_R[0] + _hash01(n, 5.0) * (TREE_CROWN_R[1] - TREE_CROWN_R[0])
  return [SceneTree(float(x), float(y), float(h), float(r)) for x, y, h, r in zip(xs, ys, hs, rs, strict=True)]


def _stars() -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
  rng = np.random.default_rng(7)
  return (rng.uniform(-np.pi, np.pi, STAR_COUNT), rng.uniform(0.0, 0.85, STAR_COUNT),
          rng.choice([1.0, 1.5, 2.0], STAR_COUNT), rng.uniform(0.3, 0.7, STAR_COUNT))


STARS = _stars()  # azimuth (rad), height up the sky (fraction), size (px at 1080 tall), brightness


def _wrap(a: np.ndarray) -> np.ndarray:
  return (a + np.pi) % (2 * np.pi) - np.pi


class RenderedWorld:
  """Draws the rendered world into a view rectangle. One per ModelRendererBP."""

  def __init__(self):
    self._phase = 0.0  # meters traveled, for the seams, posts and dashes
    self._yaw = 0.0    # radians turned, for the hills and stars (scenic)
    self._dt = 0.05
    self._smoother = SceneSmoother()
    self.palette: Palette = RENDERED  # the colors drawn with; ModelRendererBP sets the scenic road's

  def advance(self, v_ego: float, dt: float, motion: bool, yaw_rate: float = 0.0) -> None:
    """yaw_rate: rad/s, positive turning right (the model's orientationRate.z)."""
    self._dt = dt
    if motion:
      self._phase = (self._phase + max(0.0, v_ego) * dt) % 1200.0
    self._yaw = (self._yaw + yaw_rate * dt + np.pi) % (2 * np.pi) - np.pi

  @staticmethod
  def camera(rect: rl.Rectangle) -> ChaseCamera:
    return ChaseCamera(rect.x, rect.y, rect.width, rect.height)

  def lead_anchor(self, rect: rl.Rectangle, d_rel: float, y_right: float) -> tuple[float, float]:
    """Where the lead car's rear meets the road, on screen: the point the lead's distance box hangs from, as the
    chevron's apex does in the camera view (the box is drawn below it)."""
    p = self.camera(rect).project(d_rel, y_right, 0.0)
    return float(p[0]), float(p[1])

  def draw(self, rect: rl.Rectangle, model: SceneModel, leads: list[SceneLead], opts: SceneOptions,
           paint_path: PathPainter | None = None, path_half_w: float = PATH_HALF_W) -> None:
    """paint_path draws the path polygon (screen points, left edge near to far, then right edge far to near), so
    the path can look as it does in the camera view; without it the path is a plain translucent ribbon."""
    cam = self.camera(rect)
    pal = self.palette if opts.scenery else RENDERED
    self._draw_sky_and_ground(cam, pal)
    if opts.scenery:
      if pal.stars > 0.0:
        self._draw_stars(cam, pal)
      self._draw_hills(cam, pal)
    max_x = float(np.clip(model.max_x, 10.0, XS[-1]))
    xs = XS[XS <= max_x]
    model = self._smoother.smooth(model, self._dt)
    bounds = edge_bounds(model, xs)
    if opts.ground or opts.scenery:
      self._draw_grass(rect, cam, xs, bounds, pal)
    if bounds is not None:
      self._draw_road(rect, cam, xs, bounds, pal)
      self._draw_seams(cam, model, pal)
    if opts.scenery and pal.night > 0.0:
      self._draw_headlights(rect, cam, model, max_x, pal)
    lead_d = min((ld.d_rel for ld in leads), default=None) if opts.lead_vehicle else None
    drawn_path = self.path_ribbon_at(cam, model, max_x, lead_d, path_half_w)
    if drawn_path is not None:
      ribbon, ribbon_x = drawn_path
      if paint_path is not None:
        paint_path(ribbon, ribbon_x)
      else:
        draw_polygon(rect, ribbon, rl.Color(255, 255, 255, 40))
    self._draw_lane_lines(rect, cam, model, xs, max_x, opts.dashed_lines, pal)
    trees = scene_trees(self._phase, lambda x: edge_bounds(model, x), max_x) if opts.scenery and bounds is not None else []
    self._draw_roadside(cam, model, bounds is not None, trees, leads if opts.lead_vehicle else [], pal)

  # --- background --------------------------------------------------------------------------------------------

  @staticmethod
  def _draw_sky_and_ground(cam: ChaseCamera, pal: Palette) -> None:
    x, w = int(cam.x), int(cam.width)
    top, horizon, bottom = int(cam.y), int(cam.horizon_y), int(cam.y + cam.height)
    rl.draw_rectangle_gradient_v(x, top, w, horizon - top + 1, rl.Color(*pal.sky_top, 255), rl.Color(*pal.sky_bottom, 255))
    rl.draw_rectangle_gradient_v(x, horizon, w, bottom - horizon, fogged(pal.ground, pal.fog_end, pal=pal), rl.Color(*pal.ground, 255))

  def _draw_stars(self, cam: ChaseCamera, pal: Palette) -> None:
    """Stars that stay put in the sky: they slide across the view as you turn."""
    az, up, size, bright = STARS
    sx = cam.center_x + cam.focal * np.tan(np.clip(_wrap(az - self._yaw), -1.4, 1.4))
    sy = cam.horizon_y - up * (cam.horizon_y - cam.y)
    s = cam.height / 1080.0
    for i in np.nonzero((sx >= cam.x) & (sx < cam.x + cam.width))[0]:
      px = max(1.0, float(size[i]) * s * 1.5)
      rl.draw_rectangle_rec(rl.Rectangle(float(sx[i]), float(sy[i]), px, px), rl.Color(255, 255, 255, int(255 * bright[i] * pal.stars)))

  def _draw_hills(self, cam: ChaseCamera, pal: Palette) -> None:
    """Two hazy ridgelines on the horizon. They are far enough away to turn with you but not to pass you."""
    s = cam.height / 1080.0
    px = np.arange(cam.x, cam.x + cam.width + HILL_STEP_PX, HILL_STEP_PX, dtype=np.float64)
    az = self._yaw + np.arctan((px - cam.center_x) / cam.focal)
    base = cam.horizon_y + 2.0
    for height, swing, k1, k2, ph, haze in HILLS:
      top = cam.horizon_y - s * (height + swing * np.sin(k1 * az + ph) + swing * 0.5 * np.sin(k2 * az + 2.0 * ph))
      strip = [(float(x), float(min(t, base))) if j == 0 else (float(x), base)
               for x, t in zip(px, top, strict=True) for j in (0, 1)]
      draw_strip(strip, rl.Color(*mix(pal.hills, pal.fog, haze), 255))

  def _draw_grass(self, rect, cam: ChaseCamera, xs: np.ndarray, bounds: Edges | None, pal: Palette = RENDERED) -> None:
    """Grass from the horizon down, with mowing stripes that pass at your speed, and a gravel shoulder along each road
    edge. Drawn over the dark ground and under the road."""
    x, w = cam.x, cam.width
    fog_top = cam.horizon_y + 1.0
    far_y = float(cam.project(pal.fog_end, 0.0)[1])
    rl.draw_rectangle_rec(rl.Rectangle(x, fog_top - 1.0, w, far_y - fog_top + 2.0), fogged(pal.grass, pal.fog_end, pal=pal))
    plane = np.array([[x, far_y], [x, cam.y + cam.height], [x + w, cam.y + cam.height], [x + w, far_y]], dtype=np.float32)
    draw_polygon(rect, plane, gradient=self._fog_gradient(cam, pal.grass, 1.0, 1.0, pal))
    for x0 in repeating(self._phase, STRIPE_SPACING, 0.0, NEAR_X - STRIPE_LEN, STRIPE_MAX_X):
      a, b = max(NEAR_X, float(x0)), float(x0) + STRIPE_LEN
      if b <= a:
        continue
      fade = 1.0 - float(fog_t(a, pal)) / pal.fog_max
      self._quad(cam.project([a, a, b, b], [-GROUND_HALF_W, GROUND_HALF_W, GROUND_HALF_W, -GROUND_HALF_W]),
                 fogged(pal.grass_stripe, a, int(255 * fade), pal))
    if bounds is not None:
      for edge, out in ((bounds[0], -SHOULDER_W), (bounds[1], SHOULDER_W)):
        ribbon = np.vstack([cam.project(xs, np.minimum(edge, edge + out)), cam.project(xs, np.maximum(edge, edge + out))[::-1]])
        draw_polygon(rect, ribbon, gradient=self._fog_gradient(cam, pal.shoulder, 1.0, 1.0, pal))

  @staticmethod
  def _fog_gradient(cam: ChaseCamera, color: tuple, alpha_near: float, alpha_far: float, pal: Palette = RENDERED) -> Gradient:
    """Vertical gradient that matches distance fog on the flat road: far (top) to near (bottom)."""
    samples = [pal.fog_end] + [x for x in (120.0, 60.0) if pal.fog_start < x < pal.fog_end] + [pal.fog_start, NEAR_X]
    top, bottom = cam.y_fraction(pal.fog_end), 1.0
    colors, stops = [], []
    for i, x in enumerate(samples):
      a = alpha_far + (alpha_near - alpha_far) * (i / (len(samples) - 1))
      colors.append(fogged(color, x, int(255 * a), pal))
      stops.append((cam.y_fraction(x) - top) / max(bottom - top, 1e-3))
    # The polygon gradient measures Y from the bottom of the screen.
    mirror_top = (gui_app.height - 2 * cam.y - top * cam.height) / max(cam.height, 1.0)
    mirror_bottom = (gui_app.height - 2 * cam.y - bottom * cam.height) / max(cam.height, 1.0)
    return Gradient(start=(0.0, mirror_bottom), end=(0.0, mirror_top), colors=colors, stops=stops)

  def _draw_road(self, rect, cam: ChaseCamera, xs: np.ndarray, bounds, pal: Palette = RENDERED) -> None:
    left, right = bounds
    ribbon = np.vstack([cam.project(xs, left), cam.project(xs, right)[::-1]])
    draw_polygon(rect, ribbon, gradient=self._fog_gradient(cam, pal.road, 1.0, 1.0, pal))

  def _draw_seams(self, cam: ChaseCamera, model: SceneModel, pal: Palette = RENDERED) -> None:
    for x in repeating(self._phase, SEAM_SPACING, 3.0, NEAR_X, min(SEAM_MAX_X, model.max_x)):
      xx = np.array([x, x + SEAM_DEPTH], dtype=np.float32)
      bounds = edge_bounds(model, xx)
      if bounds is None:
        continue
      left, right = bounds
      quad = cam.project([x, x, x + SEAM_DEPTH, x + SEAM_DEPTH], [left[0], right[0], right[1], left[1]])
      self._quad(quad, rl.Color(*pal.seam, int(255 * pal.seam_alpha * (1.0 - float(fog_t(x, pal)) / pal.fog_max))))

  def _draw_headlights(self, rect, cam: ChaseCamera, model: SceneModel, max_x: float, pal: Palette) -> None:
    """Your headlights' light on the road ahead (dusk and night): it follows your path, widens and fades with
    distance, and is three soft layers, so it has no hard edge."""
    end = min(HEADLIGHT_X, max_x)
    xs = XS[XS <= end]
    path = forward_path(model.path)
    if xs.size < 2 or path.shape[0] < 2:
      return
    xs = xs[xs <= max(float(path[-1, 0]), NEAR_X + 1.0)]
    if xs.size < 2:
      return
    center = line_y(path, xs)
    top = cam.y_fraction(float(xs[-1]))
    for width, alpha in HEADLIGHT_LAYERS:
      half = np.interp(xs, [NEAR_X, HEADLIGHT_X], [1.3 * width, 4.0 * width]).astype(np.float32)
      ribbon = np.vstack([cam.project(xs, center - half), cam.project(xs, center + half)[::-1]])
      glow = [rl.Color(*HEADLIGHT_GLOW, 0), rl.Color(*HEADLIGHT_GLOW, int(alpha * 0.5 * pal.night)),
              rl.Color(*HEADLIGHT_GLOW, int(alpha * pal.night))]
      draw_polygon(rect, ribbon, gradient=Gradient(start=(0.0, top), end=(0.0, 1.0), colors=glow, stops=[0.0, 0.45, 1.0]))

  @staticmethod
  def path_ribbon_at(cam: ChaseCamera, model: SceneModel, max_x: float, lead_d: float | None,
                     half_w: float) -> tuple[np.ndarray, np.ndarray] | None:
    """The path as a screen polygon, from the bottom of the view to its end (short of the lead car, where a sharp
    turn swings it sideways), and each left-edge
    point's distance ahead, so a color per distance (the camera view's acceleration colors) lines up with it. Its
    width is kept across the path, so it does not thin in a curve."""
    path = model.path
    if path.shape[0] < 2:
      return None
    end = min(max_x, model.path_max_x)
    if lead_d is not None:
      end = min(end, lead_d - 1.0)
    path = forward_path(path)
    if path.shape[0] < model.path.shape[0]:  # a sharp turn: the path ends where it swings sideways
      end = min(end, float(path[-1, 0]))
    if end <= NEAR_X + 0.5:
      return None
    inside = path[(path[:, 0] > NEAR_X) & (path[:, 0] < end)]
    xs = np.concatenate([[NEAR_X], inside[:, 0], [end]]).astype(np.float32)
    ys = np.concatenate([line_y(path, np.array([NEAR_X], dtype=np.float32)), inside[:, 1],
                         line_y(path, np.array([end], dtype=np.float32))]).astype(np.float32)
    tx, ty = np.gradient(xs), np.gradient(ys)
    norm = np.maximum(np.hypot(tx, ty), 1e-6)
    nx, ny = -ty / norm * half_w, tx / norm * half_w  # across the path, toward its right
    left, right = round_far_end(cam.project(xs - nx, ys - ny), cam.project(xs + nx, ys + ny))
    # the rounded end replaces the last point with a few, all at the end's distance
    left_x = xs if len(left) == len(xs) else np.concatenate([xs[:-1], np.full(len(left) - len(xs) + 1, xs[-1])])
    return np.vstack([left, right[::-1]]).astype(np.float32), left_x.astype(np.float32)

  @classmethod
  def path_ribbon(cls, cam: ChaseCamera, model: SceneModel, max_x: float, lead_d: float | None,
                  half_w: float) -> np.ndarray | None:
    """The polygon of path_ribbon_at."""
    at = cls.path_ribbon_at(cam, model, max_x, lead_d, half_w)
    return None if at is None else at[0]

  def _draw_lane_lines(self, rect, cam: ChaseCamera, model: SceneModel, xs: np.ndarray, max_x: float,
                       dashed_option: bool, pal: Palette = RENDERED) -> None:
    dashed = dashed_lines(model) if dashed_option else [False] * len(model.lane_lines)
    for i, ln in enumerate(model.lane_lines):
      prob = float(model.lane_line_probs[i]) if i < len(model.lane_line_probs) else 0.0
      fade = float(np.clip((prob - LANE_LINE_FADE_FROM) / (LANE_LINE_MIN_PROB - LANE_LINE_FADE_FROM), 0.0, 1.0))
      if ln.shape[0] < 2 or fade <= 0.0:
        continue
      alpha = float(np.clip(prob * 1.1, 0.5, 0.95)) * (1.0 if i in (1, 2) else 0.7) * fade
      if dashed[i]:
        for a0 in repeating(self._phase, DASH_PERIOD, -2.0, NEAR_X - DASH_LEN, max_x):
          a, b = max(NEAR_X, float(a0)), min(max_x, float(a0) + DASH_LEN)
          if b <= a:
            continue
          seg = np.array([a, b], dtype=np.float32)
          ys = line_y(ln, seg)
          quad = cam.project([a, a, b, b], [ys[0] - LINE_HALF_W, ys[0] + LINE_HALF_W, ys[1] + LINE_HALF_W, ys[1] - LINE_HALF_W])
          self._quad(quad, fogged(pal.line, a, int(255 * alpha), pal))
      else:
        ys = line_y(ln, xs)
        ribbon = np.vstack([cam.project(xs, ys - LINE_HALF_W), cam.project(xs, ys + LINE_HALF_W)[::-1]])
        draw_polygon(rect, ribbon, gradient=self._fog_gradient(cam, pal.line, alpha, alpha * 0.6, pal))

  # --- beside the road: posts, trees, the lead cars -----------------------------------------------------------

  def _draw_roadside(self, cam: ChaseCamera, model: SceneModel, posts: bool, trees: list[SceneTree],
                     leads: list[SceneLead], pal: Palette = RENDERED) -> None:
    """Posts, trees and lead cars, far to near, so a nearer one covers a farther one."""
    post_list: list[tuple[float, float, tuple]] = []  # (x, y, reflector color)
    if posts:
      xs = repeating(self._phase, POST_SPACING, 10.0, NEAR_X, min(POST_MAX_X, model.max_x))
      bounds = road_bounds(model, xs) if xs.size else None
      if bounds is not None:
        for i, x in enumerate(xs):
          post_list.append((float(x), float(bounds[0][i]) - POST_OFFSET, REFLECTOR_LEFT))
          post_list.append((float(x), float(bounds[1][i]) + POST_OFFSET, REFLECTOR_RIGHT))
    order = ([(p[0], 0, i) for i, p in enumerate(post_list)] + [(t.x, 1, i) for i, t in enumerate(trees)] +
             [(float(ld.d_rel), 2, i) for i, ld in enumerate(leads)])
    for _, kind, i in sorted(order, key=lambda it: -it[0]):
      if kind == 0:
        self._draw_post(cam, *post_list[i], pal)
      elif kind == 1:
        self._draw_tree(cam, trees[i], pal)
      else:
        self.draw_lead_vehicle(cam, leads[i], pal)

  def _draw_post(self, cam: ChaseCamera, x: float, y: float, reflector: tuple, pal: Palette = RENDERED) -> None:
    self._face(cam, x, y - 0.06, y + 0.06, 0.0, 1.05, fogged(pal.post, x, pal=pal))
    refl = fogged(reflector, x, pal=pal)
    if pal.night > 0.0:  # reflectors catch your headlights: they shine through the dark
      refl = rl.Color(*mix((refl.r, refl.g, refl.b), reflector, pal.night), 255)
    self._face(cam, x - 0.01, y - 0.05, y + 0.05, 0.82, 0.98, refl)

  def _draw_tree(self, cam: ChaseCamera, tree: SceneTree, pal: Palette) -> None:
    x, y, h, r = tree.x, tree.y, tree.height, tree.crown_r
    px = cam.focal / max(x - CAM_X, 0.5)  # screen px per meter at the tree's distance
    self._face(cam, x, y - 0.18, y + 0.18, 0.0, h * 0.45, fogged(pal.trunk, x, pal=pal))
    c = cam.project(x, y, h * 0.62)
    draw_ellipse(int(c[0]), int(c[1]), r * px, r * px * 1.25, fogged(pal.tree, x, pal=pal))
    hi = cam.project(x, y - r * 0.25, h * 0.74)
    draw_ellipse(int(hi[0]), int(hi[1]), r * px * 0.55, r * px * 0.6, fogged(mix(pal.tree, (255, 255, 255), 0.12), x, pal=pal))

  # --- lead car ------------------------------------------------------------------------------------------------

  def draw_lead_vehicle(self, cam: ChaseCamera, lead: SceneLead, pal: Palette = RENDERED) -> None:
    d, y = float(lead.d_rel), float(lead.y_right)
    if d < NEAR_X + 2.0 or d > 250.0:
      return
    body, light = fogged(pal.car, d, pal=pal), fogged(mix(pal.car, (255, 255, 255), 0.2), d, pal=pal)
    dark, glass = fogged(mix(pal.car, (0, 0, 0), 0.5), d, pal=pal), fogged(pal.glass, d, pal=pal)
    tail = fogged(TAIL, d, pal=pal)
    if pal.night > 0.0:  # tail lights are lit: they shine through the dark
      tail = rl.Color(*mix((tail.r, tail.g, tail.b), TAIL_GLOW, pal.night), 255)
    pad = LEAD_PAD_RADAR if lead.is_radar else LEAD_PAD_VISION
    self._top(cam, d - 0.4, d + 4.9, y - 1.25, y + 1.25, 0.0, rl.Color(*pad, 128))
    self._top(cam, d - 0.1, d + 4.6, y - 1.0, y + 1.0, 0.0, rl.Color(0, 0, 0, 115))
    self._top(cam, d + 1.0, d + 3.0, y - 0.8, y + 0.8, 1.48, light)
    self._poly4(cam.project([d, d, d + 0.5, d + 0.5], [y - 0.92, y + 0.92, y + 0.9, y - 0.9], [1.05, 1.05, 1.08, 1.08]), light)
    self._poly4(cam.project([d + 0.5, d + 0.5, d + 1.0, d + 1.0], [y - 0.84, y + 0.84, y + 0.78, y - 0.78],
                            [1.08, 1.08, 1.48, 1.48]), glass)
    self._face(cam, d + 0.3, y - 0.95, y - 0.62, 0.0, 0.34, fogged(TIRE, d, pal=pal))
    self._face(cam, d + 0.3, y + 0.62, y + 0.95, 0.0, 0.34, fogged(TIRE, d, pal=pal))
    self._face(cam, d, y - 0.95, y + 0.95, 0.3, 1.05, body)
    self._face(cam, d - 0.05, y - 0.97, y + 0.97, 0.22, 0.42, dark)
    if pal.night > 0.0:  # a glow around each tail light
      glow = rl.Color(*TAIL_GLOW, int(70 * pal.night))
      self._face(cam, d - 0.04, y - 1.05, y - 0.48, 0.66, 1.05, glow)
      self._face(cam, d - 0.04, y + 0.48, y + 1.05, 0.66, 1.05, glow)
    self._face(cam, d - 0.02, y - 0.93, y - 0.6, 0.76, 0.95, tail)
    self._face(cam, d - 0.02, y + 0.6, y + 0.93, 0.76, 0.95, tail)
    self._face(cam, d - 0.03, y - 0.24, y + 0.24, 0.46, 0.62, fogged((210, 212, 216), d, pal=pal))

  # --- primitives --------------------------------------------------------------------------------------------

  @staticmethod
  def _quad(p: np.ndarray, color: rl.Color) -> None:
    """Quad given as near-left, near-right, far-right, far-left (any consistent loop works)."""
    draw_strip(p[[0, 1, 3, 2]], color)

  _poly4 = _quad

  def _face(self, cam: ChaseCamera, x: float, y0: float, y1: float, h0: float, h1: float, color: rl.Color) -> None:
    """Upright rectangle facing you at distance x, from y0 to y1 and h0 to h1."""
    self._quad(cam.project([x, x, x, x], [y0, y1, y1, y0], [h0, h0, h1, h1]), color)

  def _top(self, cam: ChaseCamera, x0: float, x1: float, y0: float, y1: float, h: float, color: rl.Color) -> None:
    """Flat rectangle at height h, from x0 to x1 and y0 to y1."""
    self._quad(cam.project([x0, x0, x1, x1], [y0, y1, y1, y0], h), color)
