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
from openpilot.selfdrive.ui.bp.onroad.lane_change_bp import LaneChangeOverlay, draw_ribbons
from openpilot.selfdrive.ui.bp.onroad.lane_shift_bp import LaneShiftIndicator
from openpilot.selfdrive.ui.bp.onroad.lead_tag_bp import LeadBox
from openpilot.selfdrive.ui.bp.lib.gradients import vertical_gradient
from openpilot.system.ui.lib.polygon import draw_polygon, Gradient
import itertools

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

# Chase camera, in the model frame. A lower, narrower view makes curves easier to see.
CAM_X = -6.0              # m behind the device
CAM_HEIGHT = 4.0          # m above the road
FOCAL = 1.8               # focal length, as a fraction of the view height
HORIZON = 0.30            # horizon, as a fraction of the view height from its top
NEAR_X = 2.0              # m: just past the bottom edge of the view

# Depth samples the road, lines and path are drawn at (denser near, where they are large on screen)
XS = np.array([NEAR_X, 4.0, 6.0, 9.0, 12.0, 16.0, 20.0, 25.0, 31.0, 38.0, 46.0, 55.0, 66.0, 79.0,
               94.0, 111.0, 130.0, 152.0, 176.0, 200.0], dtype=np.float32)

CENTER_FROM_PROB, CENTER_FULL_PROB = 0.3, 0.6  # your lane's lines start to set the lane center, then set it alone
LANE_REACH_FROM, LANE_REACH_FULL = 0.7, 0.9  # both lane lines must be this sure to extend the road
REF_IDX = int(np.searchsorted(XS, 10.0))  # the depth sample a lane-center jump is judged at

FOG_START, FOG_END, FOG_MAX = 30.0, 260.0, 0.85
GRADIENT_CACHE_MAX = 64   # fog gradients kept; past this they are all dropped and built again as needed

SEAM_SPACING, SEAM_DEPTH, SEAM_MAX_X = 15.0, 0.2, 150.0
POST_SPACING, POST_OFFSET, POST_MAX_X = 40.0, 0.7, 180.0
DASH_PERIOD, DASH_LEN = 12.0, 3.0
STRIPE_SPACING, STRIPE_LEN, STRIPE_MAX_X = 16.0, 8.0, 140.0  # mowing stripes across the grass
GROUND_HALF_W = 120.0     # m each side of you the grass stripes reach (past the view's edges)
SHOULDER_W = 1.2          # m of gravel shoulder beyond each road edge
SIDE_ROAD_LINE_INSET = 0.3  # m inside a map side road's edge its edge lines run
SIDE_ROAD_LINE_MIN_PX = 2.0  # px: a side road's edge lines are never drawn thinner than this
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

# How far ahead the road is drawn follows how sure the model is of the road's edges (their std, the larger of the two):
# all the way out up to SURE_STD, then shorter, down to UNSURE_REACH at UNSURE_STD. With lane lines seen the edges' std
# is typically 0.8 m; with none, 2.2 m (and 6 m at the 90th percentile), so an unmarked road or an open intersection
# fades out ahead instead of being drawn as far and as solid as a marked one.
SURE_STD, UNSURE_STD = 1.0, 3.0
UNSURE_REACH = 25.0       # m
EDGE_STD_TAU = 1.0        # s: how slowly the reach follows the model's confidence
END_FADE = 0.6            # the last fraction of a shortened road fades out (far off, a short stretch on screen)
# Your road from the map (with the map roads setting on), where the model is unsure of the road: turned and
# shifted to lie along the model over ALIGN_FROM..ALIGN_TO, then blended in past MAP_BLEND_FROM, over MAP_BLEND_LEN,
# as far as the model's doubt (1 - edge confidence). GPS heading is off by a few degrees; a turn bigger than
# MAP_MAX_TURN to line it up means you are leaving the mapped road (turning at a junction), and the map is not used.
ALIGN_FROM, ALIGN_TO = 5.0, 25.0
MAP_MAX_TURN = np.radians(15.0)
MAP_BLEND_FROM, MAP_BLEND_LEN = 25.0, 30.0
MAP_MAX_HEADING = np.radians(60.0)   # the map road is drawn by distance ahead only as far as it heads this near forward
MAP_MIN_RADIUS = 40.0     # m: ...and only up to a bend tighter than this (a junction's corner, a roundabout): there
MAP_BEND_STEP = 5.0       # the map's road is not the one you will drive, and drawn it zigzags. Measured over 2 steps
MAP_TAU = 0.5             # s: how slowly the map road comes in and goes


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


SIDE_ROAD_LEN = 70.0      # m of a side road drawn from your road's center line
SIDE_ROAD_CLEAR_OF = 18.0  # m: a shallow one (a ramp) is drawn on until it is this far out from your road's edge...
SIDE_ROAD_MAX_LEN = 240.0  # m: ...up to this long
SIDE_ROAD_STEP = 7.0      # m per drawn piece: each takes the fog of its own distance
SIDE_ROAD_CLEAR = 2.5     # m kept clear of trees and posts beside a side road
SIDE_ROAD_FADE_FROM, SIDE_ROAD_FADE_TO = 80.0, 150.0  # m: side roads fade out over this: far off, a junction's roads
                                                      # crowd into a tangle of lines near the horizon
SIDE_ROAD_REACH_FADE = 15.0  # m: a side road fades in over this inside the end of your drawn road, which is short and
                             # moves while the model is unsure of the road: it comes into view, not pops
SIDE_ROAD_BEHIND = 30.0      # m: a road whose junction you have passed is drawn on (what is still in view of it) until
SIDE_ROAD_TURN_FIT = np.radians(15.0)  # turned this far from a side road's frame, it is placed by the ground alone
SIDE_ROAD_BEHIND_FADE = 10.0  # its junction is this far behind, fading over the last of it: the next message drops it
                              # (it fades out) or puts it somewhere new, rather than it vanishing under you


def fog_t(x, pal: Palette = RENDERED):
  """How far toward the fog color a point x meters ahead is drawn (0 near, the palette's fog_max far). A float for a
  Python number (plain arithmetic: numpy on one value costs more than the drawing it is for), else an array."""
  if isinstance(x, (float, int)):
    t = (x - pal.fog_start) / (pal.fog_end - pal.fog_start)
    return (0.0 if t < 0.0 else 1.0 if t > 1.0 else t) * pal.fog_max
  return np.clip((np.asarray(x) - pal.fog_start) / (pal.fog_end - pal.fog_start), 0.0, 1.0) * pal.fog_max


def fogged(color: tuple, x: float, alpha: int = 255, pal: Palette = RENDERED) -> rl.Color:
  t, fog = float(fog_t(float(x), pal)), pal.fog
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


_QUAD_TRIS = np.array([0, 1, 2, 0, 2, 3])   # a quad given as a loop of 4 points, as two triangles


class TriBatch:
  """Shapes collected over a pass and drawn in one call, in the order they were added (later over earlier). Each
  draw call costs far more in Python than its pixels do to fill, and a pass draws dozens of small quads."""

  def __init__(self):
    self._points: list[np.ndarray] = []
    self._colors: list[np.ndarray] = []

  def quads(self, loops: np.ndarray, colors: np.ndarray) -> None:
    """loops: (N, 4, 2) quads, each a loop of its corners; colors: (N,) packed colors."""
    if len(loops):
      self._points.append(np.asarray(loops)[:, _QUAD_TRIS].reshape(-1, 2))
      self._colors.append(np.repeat(np.asarray(colors, dtype=np.uint32), 6))

  def quad(self, loop: np.ndarray, color: rl.Color) -> None:
    self.quads(np.asarray(loop)[None], _packed(color))

  def ellipse(self, cx: float, cy: float, rx: float, ry: float, color: rl.Color) -> None:
    """Drawn now, after what was added before it: a polygon fills a large ellipse faster than its triangles do."""
    self.draw()
    draw_ellipse(cx, cy, rx, ry, color)

  def draw(self) -> None:
    if not self._points:
      return
    rl.cpu.target_raylib()
    rl.cpu.triangles(np.ascontiguousarray(np.concatenate(self._points), dtype=np.float32),
                     np.ascontiguousarray(np.concatenate(self._colors)), rl.cpu.TRIANGLE_LIST)
    self._points, self._colors = [], []


def pack_colors(rgb: tuple, alphas) -> np.ndarray:
  """One color at several alphas (truncated, as rl.Color(int(...)) does), packed as raylib's cpu drawing takes
  colors: (N,)."""
  a = np.asarray(alphas, dtype=np.float64).astype(np.int64).astype(np.uint32)
  return np.uint32(int(rgb[0]) | int(rgb[1]) << 8 | int(rgb[2]) << 16) | a << 24


def fogged_packed(color: tuple, xs: np.ndarray, alphas, pal: Palette = RENDERED) -> np.ndarray:
  """fogged for many distances at once, packed as raylib's cpu drawing takes colors: (N,)."""
  t = np.asarray(fog_t(np.asarray(xs), pal), dtype=np.float64)
  rgb = [(color[i] + (pal.fog[i] - color[i]) * t).astype(np.int64).astype(np.uint32) for i in range(3)]
  a = np.broadcast_to(np.asarray(alphas, dtype=np.float64), t.shape).astype(np.int64).astype(np.uint32)
  return rgb[0] | rgb[1] << 8 | rgb[2] << 16 | a << 24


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
    """(N, 2) screen points for forward distances xf, right offsets yr and heights h (scalars broadcast). Called
    hundreds of times a frame on a few points each, so it broadcasts only when the two coordinates differ in shape."""
    d = np.maximum(np.asarray(xf, dtype=np.float32) - CAM_X, 0.5)
    focal = FOCAL * self.height
    sx = (self.x + self.width / 2) + focal * np.asarray(yr, dtype=np.float32) / d
    sy = (self.y + HORIZON * self.height) + focal * (CAM_HEIGHT - np.asarray(h, dtype=np.float32)) / d
    if sx.shape != sy.shape:
      sx, sy = np.broadcast_arrays(sx, sy)
    return np.stack([sx, sy], axis=-1)

  def y_fraction(self, xf: float) -> float:
    """Screen height of the road x meters ahead, as a fraction of the view from its top."""
    d = max(float(xf) - CAM_X, 0.5)
    return (HORIZON * self.height + FOCAL * self.height * CAM_HEIGHT / d) / self.height


@dataclass
class SceneModel:
  """The model output the scene draws: each line as (x, y) samples, plus how far ahead to draw."""
  lane_lines: list = field(default_factory=list)      # 4 arrays (N, >=2): x forward, y right
  lane_line_probs: np.ndarray = field(default_factory=lambda: np.zeros(4, dtype=np.float32))
  road_edges: list = field(default_factory=list)      # 2 arrays: left, right
  path: np.ndarray = field(default_factory=lambda: np.empty((0, 3), dtype=np.float32))
  max_x: float = 150.0        # m of road drawn ahead
  edge_std: float = 0.0  # uncertainty in the road edges, for map blending
  path_max_x: float = 100.0   # m of path drawn ahead (the plan's length)
  has_both_edge_stds: bool = False  # only use lane support with a complete pair of reported edge uncertainties


@dataclass
class MapRoad:
  """Your road from the map: its center line from where you are, (m along, m right) of its heading there."""
  points: np.ndarray
  width: float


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
  map_roads: bool = False


@dataclass
class SceneSideRoad:
  x: float          # m ahead, where it leaves your road
  angle: float      # degrees from your road there, positive to the right
  width: float      # m
  shape: np.ndarray | None = None  # (N, 2) m along and right of your road there, from (0, 0); None: a straight road
  alpha: float = 1.0  # fading in or out
  at_road_end: bool = False  # from where the map's road ends (a roundabout's): drawn up to the end of your road
  side: float = 0.0  # m right of you its junction is, across the road's frame (x is along it)
  turn: float = 0.0  # radians you have turned right from the road's frame (map_roads_bp holds it fixed to the ground)


@dataclass
class SideRoadPath:
  """A side road as drawn: its center line in the model frame (from your road's center line), half_w each side."""
  points: np.ndarray
  half_w: float
  alpha: float = 1.0

  def covers(self, x: float | np.ndarray, y: float | np.ndarray, margin: float | np.ndarray) -> np.ndarray:
    """Whether each point is within half_w + margin of the center line (past its start: not on your road)."""
    q = np.stack(np.broadcast_arrays(np.asarray(x, dtype=np.float64), np.asarray(y, dtype=np.float64)), axis=-1)
    a, b = self.points[:-1], self.points[1:]
    d = b - a
    v = q[..., None, :] - a
    t = np.clip((v * d).sum(-1) / np.maximum((d * d).sum(-1), 1e-9), 0.0, 1.0)
    dist = np.hypot(*np.moveaxis(v - d * t[..., None], -1, 0)).min(-1)
    return (dist < self.half_w + margin) & (np.hypot(*np.moveaxis(q - self.points[0], -1, 0)) > 1.0)


def clear_of_side_roads(items: list, at: list[tuple[float, float, float]], roads: list[SideRoadPath]) -> list:
  """The items that stand in no side road, given each one's x, y and margin."""
  if not items:
    return items
  x, y, margin = np.array(at).T
  covered = np.any([road.covers(x, y, margin) for road in roads], axis=0)
  return [item for item, c in zip(items, covered, strict=True) if not c]


def _densify(points: np.ndarray, step: float) -> np.ndarray:
  out = [points[0]]
  for a, b in itertools.pairwise(points):
    n = max(1, int(np.ceil(float(np.hypot(*(b - a))) / step)))
    out.extend(a + (b - a) * (i / n) for i in range(1, n + 1))
  return np.array(out)


def side_road_paths(roads: list[SceneSideRoad], model: SceneModel, max_x: float) -> list[SideRoadPath]:
  """Each side road leaves the center of your drawn road at its distance, its shape turned to the road's own heading
  there (so it fits the road the model sees, not the map's). Your road is drawn over its start. A road with no shape
  is straight at its angle, long enough for a shallow one to clear your road. One near max_x fades in over
  SIDE_ROAD_REACH_FADE; one at_road_end (a roundabout, where the map's road ends and with it often your drawn road,
  max_x) over SIDE_ROAD_REACH_FADE past it. One whose junction you have passed stays, placed by your road at the near
  edge of the view, until its junction is SIDE_ROAD_BEHIND behind.

  As you turn away from a road's frame (into it, at the junction) the model's road no longer runs through it, so it is
  placed by where it is on the ground instead (x along and side across its frame, turned by how far you have turned),
  fully once you have turned SIDE_ROAD_TURN_FIT: it swings round under the front of the car as you turn into it."""
  out = []
  for sr in roads:
    reach = max_x + (SIDE_ROAD_REACH_FADE if sr.at_road_end else 0.0)
    alpha = sr.alpha * min(1.0, (reach - sr.x) / SIDE_ROAD_REACH_FADE,
                           (sr.x + SIDE_ROAD_BEHIND) / SIDE_ROAD_BEHIND_FADE)
    if alpha <= 0.0:
      continue
    fit = float(np.clip(1.0 - abs(sr.turn) / SIDE_ROAD_TURN_FIT, 0.0, 1.0))   # how much the model's road places it
    at = max(sr.x, NEAR_X + 1.0)
    xx = np.array([at - 1.0, at + 1.0], dtype=np.float32)
    bounds = edge_bounds(model, xx) if fit > 0.0 else None
    if bounds is None:
      if fit >= 1.0:
        continue
      fit = 0.0
    c, s_ = np.cos(sr.turn), np.sin(sr.turn)
    origin = np.array([sr.x * c + sr.side * s_, -sr.x * s_ + sr.side * c])   # on the ground, from your heading now
    heading = -sr.turn
    if bounds is not None:
      yc = (bounds[0] + bounds[1]) / 2
      origin = fit * np.array([sr.x, float(yc.mean())]) + (1.0 - fit) * origin
      heading = fit * float(np.arctan2(yc[1] - yc[0], 2.0)) + (1.0 - fit) * heading
    if sr.shape is not None and len(sr.shape) >= 2:
      local = np.asarray(sr.shape, dtype=np.float64)
    else:
      road_half = float((bounds[1] - bounds[0]).mean()) / 2 if bounds is not None else sr.width / 2
      sin_a = abs(np.sin(np.radians(sr.angle)))
      length = SIDE_ROAD_LEN if sin_a < 1e-3 else float(np.clip((road_half + SIDE_ROAD_CLEAR_OF) / sin_a, SIDE_ROAD_LEN, SIDE_ROAD_MAX_LEN))
      a = np.radians(sr.angle)
      local = np.array([[0.0, 0.0], [length * np.cos(a), length * np.sin(a)]])
    c, s_ = np.cos(heading), np.sin(heading)
    pts = np.stack([local[:, 0] * c - local[:, 1] * s_, local[:, 0] * s_ + local[:, 1] * c], axis=-1) + origin
    out.append(SideRoadPath(_densify(pts, SIDE_ROAD_STEP), sr.width / 2, alpha))
  return out


def side_road_fade(x: float | np.ndarray) -> float | np.ndarray:
  """How much of a side road shows at x m ahead: all of it near, fading out between SIDE_ROAD_FADE_FROM and _TO."""
  return np.clip((SIDE_ROAD_FADE_TO - x) / (SIDE_ROAD_FADE_TO - SIDE_ROAD_FADE_FROM), 0.0, 1.0)


def _offset_line(run: np.ndarray, y: float | np.ndarray) -> np.ndarray:
  """The line y meters right of a center line (x forward, y right), kept from coming nearer than NEAR_X; y of shape
  (K, 1, 1) gives K lines."""
  d = np.gradient(run, axis=0)
  n = np.stack([-d[:, 1], d[:, 0]], axis=-1) / np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)[:, None]
  out = run + n * y
  out[..., 0] = np.maximum(out[..., 0], NEAR_X)
  return out


def visible_runs(points: np.ndarray) -> list[np.ndarray]:
  """The parts of a center line at or past NEAR_X (in view), each cut exactly where it crosses NEAR_X."""
  runs, cur = [], []
  for i, p in enumerate(points):
    inside = p[0] >= NEAR_X
    if i and inside != (points[i - 1][0] >= NEAR_X):
      a, b = points[i - 1], p
      cut = a + (b - a) * ((NEAR_X - a[0]) / (b[0] - a[0]))
      cur.append(cut)
      if not inside:
        runs.append(np.array(cur))
        cur = []
    if inside:
      cur.append(p)
  if len(cur) >= 2:
    runs.append(np.array(cur))
  return [r for r in runs if len(r) >= 2]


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


def lane_support(model: SceneModel, probs: np.ndarray) -> float:
  """How strongly both sides of a continuous lane support drawing the road past uncertain edges."""
  if not model.has_both_edge_stds or not has_road_edges(model) or len(model.lane_lines) < 3:
    return 0.0
  left, right = model.lane_lines[1:3]
  confidence = min(probs[1], probs[2])
  if confidence <= LANE_REACH_FROM or min(len(left), len(right)) < 2 or min(left[-1, 0], right[-1, 0]) < model.max_x:
    return 0.0
  # A split beyond the visible road doesn't matter. Check through the exact end, between depth samples.
  visible = np.append(XS[XS < model.max_x], np.float32(model.max_x))
  width = line_y(right, visible) - line_y(left, visible)
  if not np.all((width >= 2.0) & (width <= 5.0)):
    return 0.0
  return min(1.0, float(confidence - LANE_REACH_FROM) / (LANE_REACH_FULL - LANE_REACH_FROM))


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


def path_leaves_road(path: np.ndarray, model: SceneModel) -> float | None:
  """How far ahead the path's center first leaves the drawn road, or None if it stays on it. Where the map carries
  the road round a bend the model does not see, the path (the model's plan) runs on straight, off the road."""
  if not has_road_edges(model):
    return None
  pts = path[path[:, 0] > NEAR_X]
  if pts.shape[0] == 0:
    return None
  # checked at the path's points and the edges' points between them, so a corner between samples is not missed
  edge_x = np.concatenate([e[:, 0] for e in model.road_edges[:2]])
  xs = np.union1d(pts[:, 0], edge_x[(edge_x > pts[0, 0]) & (edge_x < pts[-1, 0])]).astype(np.float32)
  y = np.interp(xs, pts[:, 0], pts[:, 1])
  a, b = line_y(model.road_edges[0], xs), line_y(model.road_edges[1], xs)
  lo, hi = np.minimum(a, b), np.maximum(a, b)
  off = (y < lo) | (y > hi)
  if not off.any():
    return None
  i = int(np.argmax(off))
  if i == 0:
    return float(xs[0])
  # the crossing, between the last sample on the road and the first off it: m in from the edge it crosses at both (the
  # nearer edge at the last sample on the road can be the other one, where the path swings across the road)
  d0, d1 = (hi[i - 1] - y[i - 1], hi[i] - y[i]) if y[i] > hi[i] else (y[i - 1] - lo[i - 1], y[i] - lo[i])
  return float(xs[i - 1] + (xs[i] - xs[i - 1]) * d0 / (d0 - d1))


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
    self._edge_std: float | None = None
    self._lane_weight: float | None = None
    self._map: np.ndarray | None = None   # the map road as last lined up with the model
    self._map_on = 0.0                    # 0..1: how far the map road is in

  def smooth(self, model: SceneModel, dt: float, map_road: MapRoad | None = None, *, map_enabled: bool = True) -> SceneModel:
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

    model_center = self._center
    std = self._smooth_std(model.edge_std, dt)
    max_x = road_reach(std, model.max_x)
    # At a split, the far lane width can cross the cutoff repeatedly. Ease the reach between frames.
    # Extend only the drawing distance. Keep the road width used by dashes, shoulders and posts.
    lane_weight = lane_support(model, probs)
    prev = self._lane_weight
    self._lane_weight = lane_weight if prev is None else prev + dt / (PROB_TAU + dt) * (lane_weight - prev)
    lane_reach = max_x + self._lane_weight * (model.max_x - max_x)
    if not map_enabled:
      self._map, self._map_on = None, 0.0
    drawn_center, edges = model_center, self._edges
    aligned = align_map_road(map_road.points, model.path) if map_enabled and map_road is not None and has_path else None
    self._map_on += (dt / (MAP_TAU + dt)) * ((1.0 if aligned is not None else 0.0) - self._map_on)
    if aligned is not None:
      self._map = aligned
    if self._map is not None and self._map_on > 1e-3:
      # past MAP_BLEND_FROM, your road follows the map as far as the model is unsure of it, shifted sideways to
      # meet the model's road where they were lined up
      map_y, map_x = map_road_y(self._map, xs)
      lane_reach = min(lane_reach, map_x)  # never extend a mapped bend past its end, even during the fade
      near = (xs >= ALIGN_FROM) & (xs <= ALIGN_TO)
      map_y = map_y + float(np.mean((model_center - map_y)[near]))
      w = self._map_on * (1.0 - edge_confidence(std)) * np.clip((xs - MAP_BLEND_FROM) / MAP_BLEND_LEN, 0.0, 1.0)
      drawn_center = model_center + w * (map_y - model_center)
      max_x += self._map_on * max(0.0, min(model.max_x, map_x) - max_x)   # the map carries the road on
      if edges is None and map_road is not None:   # no road edges from the model: the map's width
        half = np.full_like(xs, map_road.width / 2)
        edges = (-half, half)

    max_x = max(max_x, lane_reach)

    def at(offset: np.ndarray) -> np.ndarray:
      return np.stack([xs, drawn_center + offset], axis=-1)

    empty = np.empty((0, 2), dtype=np.float32)
    path = model.path.copy()
    if has_path:   # the path is the model's plan: it stays on the model's road
      path[:, 1] = np.interp(path[:, 0], xs, model_center) + self._path
    return SceneModel(
      lane_lines=[empty if off is None else at(off) for off in self._lines],
      lane_line_probs=self._probs.copy(),
      road_edges=[] if edges is None else [at(edges[0]), at(edges[1])],
      path=path, max_x=max_x, path_max_x=model.path_max_x, edge_std=self._edge_std or 0.0,
    )

  def _smooth_std(self, std: float, dt: float) -> float:
    """The road-edge uncertainty over EDGE_STD_TAU: one frame's doubt does not pull the road in. Not reset with the
    lines: a lane change leaves the road where it is."""
    prev = self._edge_std
    self._edge_std = std if prev is None else prev + (dt / (EDGE_STD_TAU + dt)) * (std - prev)
    return self._edge_std


def edge_confidence(edge_std: float) -> float:
  """1 while the model is sure of the road's edges (std up to SURE_STD), down to 0 at UNSURE_STD."""
  return float(np.clip((UNSURE_STD - edge_std) / (UNSURE_STD - SURE_STD), 0.0, 1.0))


def road_reach(edge_std: float, max_x: float = 150.0) -> float:
  """How far ahead to draw the road for the model's road-edge uncertainty (m)."""
  return min(max_x, UNSURE_REACH + edge_confidence(edge_std) * (max_x - UNSURE_REACH))


def align_map_road(points: np.ndarray, path: np.ndarray) -> np.ndarray | None:
  """The map road turned about you so that over ALIGN_FROM..ALIGN_TO (by distance along it) it heads as the model's
  path does over the same distances ahead; None when it is too short, the path is, or the turn needed is more than
  MAP_MAX_TURN (you are leaving the mapped road)."""
  if points.shape[0] < 2 or path.shape[0] < 2 or float(path[-1, 0]) < ALIGN_TO:
    return None
  s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))])
  if s[-1] < ALIGN_TO:
    return None
  m0 = np.array([np.interp(ALIGN_FROM, s, points[:, 0]), np.interp(ALIGN_FROM, s, points[:, 1])])
  m1 = np.array([np.interp(ALIGN_TO, s, points[:, 0]), np.interp(ALIGN_TO, s, points[:, 1])])
  p0, p1 = np.interp([ALIGN_FROM, ALIGN_TO], path[:, 0], path[:, 1])
  turn = float(np.arctan2(p1 - p0, ALIGN_TO - ALIGN_FROM) - np.arctan2(m1[1] - m0[1], m1[0] - m0[0]))
  turn = (turn + np.pi) % (2 * np.pi) - np.pi
  if abs(turn) > MAP_MAX_TURN:
    return None
  c, sn = np.cos(turn), np.sin(turn)
  return np.stack([points[:, 0] * c - points[:, 1] * sn, points[:, 0] * sn + points[:, 1] * c], axis=-1)


def map_road_y(aligned: np.ndarray, xs: np.ndarray) -> tuple[np.ndarray, float]:
  """The aligned map road's sideways position at xs, and how far ahead it reaches by distance: it is cut where it
  stops heading forward (past MAP_MAX_HEADING) or bends tighter than MAP_MIN_RADIUS, and carried on straight from
  there."""
  pts = _cut_at_bend(aligned)
  d = np.diff(pts, axis=0)
  bad = np.nonzero((d[:, 0] <= 0) | (np.abs(np.arctan2(d[:, 1], d[:, 0])) > MAP_MAX_HEADING))[0]
  pts = pts if len(bad) == 0 else pts[:max(2, int(bad[0]) + 1)]
  x, y = pts[:, 0], pts[:, 1]
  slope = float((y[-1] - y[-2]) / max(x[-1] - x[-2], 1e-3))
  out = np.where(xs <= x[-1], np.interp(xs, x, y), y[-1] + slope * (xs - x[-1]))
  return out.astype(np.float32), float(x[-1])


def _cut_at_bend(points: np.ndarray) -> np.ndarray:
  """The road up to where it first turns more than 2 * MAP_BEND_STEP / MAP_MIN_RADIUS within 2 * MAP_BEND_STEP of
  distance along it, judged on points every MAP_BEND_STEP (the map's own can be a meter or 50 m apart): cut there,
  those points; with no such bend, the road as it is (to its own end, not the last whole step)."""
  s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))])
  if s[-1] < 2 * MAP_BEND_STEP:
    return points
  si = np.arange(0.0, s[-1] + 1e-6, MAP_BEND_STEP)
  r = np.stack([np.interp(si, s, points[:, 0]), np.interp(si, s, points[:, 1])], axis=-1)
  heading = np.unwrap(np.arctan2(*np.diff(r, axis=0).T[::-1]))
  sharp = np.nonzero(np.abs(heading[2:] - heading[:-2]) > 2 * MAP_BEND_STEP / MAP_MIN_RADIUS)[0]
  return points if len(sharp) == 0 else r[:int(sharp[0]) + 2]


def end_fade(x, end_x: float | None):
  """1 up to the last END_FADE of a shortened road, then down to 0 at its end; 1 everywhere for a road in full."""
  if end_x is None:
    return np.ones_like(np.asarray(x, dtype=np.float32)) if np.ndim(x) else 1.0
  return np.clip((end_x - np.asarray(x, dtype=np.float32)) / (END_FADE * end_x), 0.0, 1.0)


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
    self.side_roads: list[SceneSideRoad] = []
    self.map_road: MapRoad | None = None
    self._side_road_error = False
    self._end_x: float | None = None
    self._gradients: dict[tuple, Gradient] = {}  # fog gradients by their arguments: most are the same every frame
    self._batch: TriBatch | None = None          # open while _draw_roadside collects its shapes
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

  def lead_box(self, rect: rl.Rectangle, d_rel: float, y_right: float) -> LeadBox | None:
    if not self.lead_drawn(d_rel):
      return None
    d, y = d_rel, y_right
    # Use the shadow, rear face, and roof as drawn in draw_lead_vehicle.
    points = self.camera(rect).project([d - 0.1, d - 0.1, d, d, d + 3.0, d + 3.0],
                                       [y - 1.0, y + 1.0, y - 0.95, y + 0.95, y - 0.8, y + 0.8],
                                       [0.0, 0.0, 1.05, 1.05, 1.48, 1.48])
    return LeadBox(float(points[:, 0].min()), float(points[:, 1].min()), float(points[:, 0].max()), float(points[:, 1].max()))

  def draw(self, rect: rl.Rectangle, model: SceneModel, leads: list[SceneLead], opts: SceneOptions,
           paint_path: PathPainter | None = None, path_half_w: float = PATH_HALF_W,
           lane_change: LaneChangeOverlay | None = None, lane_shift: LaneShiftIndicator | None = None) -> None:
    """paint_path draws the path polygon (screen points, left edge near to far, then right edge far to near), so
    the path can look as it does in the camera view; without it the path is a plain translucent ribbon. lane_shift:
    Move Over for Trucks' ribbon, drawn over the path."""
    cam = self.camera(rect)
    pal = self.palette if opts.scenery else RENDERED
    self._draw_sky_and_ground(cam, pal)
    if opts.scenery:
      if pal.stars > 0.0:
        self._draw_stars(cam, pal)
      self._draw_hills(cam, pal)
    full_x = model.max_x
    model = self._smoother.smooth(model, self._dt, self.map_road, map_enabled=opts.map_roads)
    max_x = float(np.clip(model.max_x, 10.0, XS[-1]))
    self._end_x = max_x if model.max_x < full_x - 1.0 else None   # a road shortened for doubt fades out at its end
    xs = XS[XS <= max_x] if self._end_x is None else np.append(XS[XS < max_x], np.float32(max_x))
    bounds = edge_bounds(model, xs)
    if opts.ground or opts.scenery:
      self._draw_grass(rect, cam, xs, bounds, pal)
    axes = self._side_road_paths(model, max_x) if opts.map_roads and bounds is not None else []
    if axes:
      self._draw_side_roads(cam, axes, pal)
    if bounds is not None:
      self._draw_road(rect, cam, xs, bounds, pal)
      self._draw_seams(cam, model, pal)
    if opts.scenery and pal.night > 0.0:
      self._draw_headlights(rect, cam, model, max_x, pal)
    lane_change_shapes = []
    if lane_change is not None:
      # the curve starts where you are: the path's start
      start_y = float(np.interp(NEAR_X, model.path[:, 0], model.path[:, 1])) if model.path.shape[0] >= 2 else 0.0
      lane_change_shapes = lane_change.shapes(near_x=NEAR_X, far_x=max_x, start_y=start_y)
      draw_ribbons(rect, [s for s in lane_change_shapes if not s.over_path], lambda points: cam.project(points[:, 0], points[:, 1]))
    lead_d = min((ld.d_rel for ld in leads), default=None) if opts.lead_vehicle else None
    drawn_path = self.path_ribbon_at(cam, model, max_x, lead_d, path_half_w)
    if drawn_path is not None:
      ribbon, ribbon_x = drawn_path
      if paint_path is not None:
        paint_path(ribbon, ribbon_x)
      else:
        draw_polygon(rect, ribbon, rl.Color(255, 255, 255, 40))
    self._draw_lane_lines(rect, cam, model, xs, max_x, opts.dashed_lines, pal)
    if lane_change_shapes:  # the curve over the path and the line it crosses
      draw_ribbons(rect, [s for s in lane_change_shapes if s.over_path], lambda points: cam.project(points[:, 0], points[:, 1]))
    if lane_shift is not None:
      lane_shift.draw_ribbons(rect, model.path, path_half_w, lambda points: cam.project(points[:, 0], points[:, 1]), NEAR_X, lead_d)
    trees = scene_trees(self._phase, lambda x: edge_bounds(model, x), max_x) if opts.scenery and bounds is not None else []
    if axes:
      trees = clear_of_side_roads(trees, [(tree.x, tree.y, tree.crown_r + SIDE_ROAD_CLEAR) for tree in trees], axes)
    self._draw_roadside(cam, model, bounds is not None, trees, leads if opts.lead_vehicle else [], pal, axes)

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
      strip = np.empty((2 * len(px), 2))   # the ridge and the horizon under it, in turn
      strip[0::2, 0], strip[0::2, 1] = px, np.minimum(top, base)
      strip[1::2, 0], strip[1::2, 1] = px, base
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
    x0 = repeating(self._phase, STRIPE_SPACING, 0.0, NEAR_X - STRIPE_LEN, STRIPE_MAX_X)
    a, b = np.maximum(NEAR_X, x0), x0 + np.float32(STRIPE_LEN)
    a, b = a[b > a], b[b > a]
    if a.size:   # every stripe in one projection and one draw
      fade = 1.0 - np.asarray(fog_t(a, pal), dtype=np.float64) / pal.fog_max
      g = GROUND_HALF_W
      quads = cam.project(np.stack([a, a, b, b], axis=1), np.broadcast_to(np.array([-g, g, g, -g], dtype=np.float32), (a.size, 4)))
      self._quads(quads, fogged_packed(pal.grass_stripe, a, 255 * fade, pal))
    if bounds is not None:
      for edge, out in ((bounds[0], -SHOULDER_W), (bounds[1], SHOULDER_W)):
        ribbon = np.vstack([cam.project(xs, np.minimum(edge, edge + out)), cam.project(xs, np.maximum(edge, edge + out))[::-1]])
        draw_polygon(rect, ribbon, gradient=self._fog_gradient(cam, pal.shoulder, 1.0, 1.0, pal, self._end_x))

  def _fog_gradient(self, cam: ChaseCamera, color: tuple, alpha_near: float, alpha_far: float, pal: Palette = RENDERED,
                    end_x: float | None = None) -> Gradient:
    """Vertical gradient that matches distance fog on the flat road: far (top) to near (bottom). With end_x, it
    also fades out over the last END_FADE of a road that ends there. Kept by its arguments: the view, palette and
    colors change rarely, so most frames build none."""
    key = (cam, color, alpha_near, alpha_far, pal, end_x)
    cached = self._gradients.get(key)
    if cached is None:
      if len(self._gradients) >= GRADIENT_CACHE_MAX:
        self._gradients.clear()
      cached = self._gradients[key] = self._build_fog_gradient(cam, color, alpha_near, alpha_far, pal, end_x)
    return cached

  @staticmethod
  def _build_fog_gradient(cam: ChaseCamera, color: tuple, alpha_near: float, alpha_far: float, pal: Palette,
                          end_x: float | None) -> Gradient:
    samples = [pal.fog_end] + [x for x in (120.0, 60.0) if pal.fog_start < x < pal.fog_end] + [pal.fog_start, NEAR_X]
    if end_x is not None:
      samples = sorted(set(samples) | {end_x, end_x * (1.0 - END_FADE)}, reverse=True)
    top, bottom = cam.y_fraction(pal.fog_end), 1.0
    colors, stops = [], []
    for i, x in enumerate(samples):
      a = (alpha_far + (alpha_near - alpha_far) * (i / (len(samples) - 1))) * float(end_fade(x, end_x))
      colors.append(fogged(color, x, int(255 * a), pal))
      stops.append((cam.y_fraction(x) - top) / max(bottom - top, 1e-3))
    return vertical_gradient(rl.Rectangle(cam.x, cam.y, cam.width, cam.height), top, bottom, colors, stops)

  def _side_road_paths(self, model: SceneModel, max_x: float) -> list[SideRoadPath]:
    """The map's side roads to draw; on any error none (logged once), so the map roads can never stop the scene."""
    if not self.side_roads:
      return []
    try:
      return side_road_paths(self.side_roads, model, max_x)
    except Exception:
      if not self._side_road_error:
        self._side_road_error = True
        cloudlog.exception("rendered world: side roads")
      return []

  def _draw_side_roads(self, cam: ChaseCamera, paths: list[SideRoadPath], pal: Palette) -> None:
    """Each side road as a ribbon along its center line with a gravel shoulder and a white line along each edge, as
    your road has; the part before NEAR_X is left out. Every road's shoulders go down first, then every road, then
    every edge line, so where two side roads cross, one's shoulder does not cover the other. The edge lines are drawn
    on screen at no less than SIDE_ROAD_LINE_MIN_PX: a side road crosses your view, and far off a line across it
    painted at its real width is under a pixel tall and breaks up into dashes."""
    shoulders, roads, edge_lines = [], [], []   # (quads, colors) a ribbon; (from, to, width, color) a line's piece
    for path in paths:
      w = path.half_w
      across = np.array([-w - SHOULDER_W, -w, w, w + SHOULDER_W, -w + SIDE_ROAD_LINE_INSET, w - SIDE_ROAD_LINE_INSET])
      for run in visible_runs(path.points):
        lines = _offset_line(run, across[:, None, None])
        p = cam.project(lines[..., 0], lines[..., 1])
        # each ribbon and line far to near, in pieces each colored for its distance (its fog)
        x = np.minimum(run[:-1, 0], run[1:, 0])
        order = np.argsort(-x, kind="stable")
        x = x[order]
        alpha = 255 * path.alpha * side_road_fade(x)
        near, far = p[:, :-1][:, order], p[:, 1:][:, order]
        for ribbons, left, color in ((shoulders, 0, pal.shoulder), (shoulders, 2, pal.shoulder), (roads, 1, pal.road)):
          quads = np.stack([far[left], near[left], near[left + 1], far[left + 1]], axis=1)
          ribbons.append((quads, fogged_packed(color, x, alpha, pal)))
        for i in (4, 5):
          x = np.minimum(lines[i, :-1, 0], lines[i, 1:, 0])
          order = np.argsort(-x, kind="stable")
          x = x[order]
          widths = np.maximum(SIDE_ROAD_LINE_MIN_PX, cam.focal * 2 * LINE_HALF_W / np.maximum(x - CAM_X, 0.5))
          colors = fogged_packed(pal.line, x, 255 * (0.8 * path.alpha) * side_road_fade(x), pal)
          edge_lines += zip(p[i, :-1][order].tolist(), p[i, 1:][order].tolist(), widths.tolist(), colors.tolist(), strict=True)
    if shoulders:   # every shoulder and road in one draw
      quads, colors = zip(*shoulders, *roads, strict=True)
      self._quads(np.concatenate(quads), np.concatenate(colors))
    # one call a piece: a batch's triangles round differently, and a pixel on a line's edge would come and go
    for a, b, width, c in edge_lines:
      rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), width, rl.Color(c & 255, c >> 8 & 255, c >> 16 & 255, c >> 24))

  def _draw_road(self, rect, cam: ChaseCamera, xs: np.ndarray, bounds, pal: Palette = RENDERED) -> None:
    left, right = bounds
    ribbon = np.vstack([cam.project(xs, left), cam.project(xs, right)[::-1]])
    draw_polygon(rect, ribbon, gradient=self._fog_gradient(cam, pal.road, 1.0, 1.0, pal, self._end_x))

  def _draw_seams(self, cam: ChaseCamera, model: SceneModel, pal: Palette = RENDERED) -> None:
    x = repeating(self._phase, SEAM_SPACING, 3.0, NEAR_X, min(SEAM_MAX_X, model.max_x))
    if x.size == 0:
      return
    if not has_road_edges(model):
      return
    x2 = (x + np.float32(SEAM_DEPTH)).astype(np.float32)
    l0, r0 = line_y(model.road_edges[0], x), line_y(model.road_edges[1], x)    # every seam's near side...
    l1, r1 = line_y(model.road_edges[0], x2), line_y(model.road_edges[1], x2)  # ...and far side, in one look-up
    keep = (r0 - l0 > 1.0) & (r1 - l1 > 1.0)   # as edge_bounds, seam by seam
    quads = cam.project(np.stack([x, x, x2, x2], axis=1), np.stack([l0, r0, r1, l1], axis=1))[keep]
    alphas = 255 * pal.seam_alpha * (1.0 - np.asarray(fog_t(x[keep], pal), dtype=np.float64) / pal.fog_max)
    self._quads(quads, pack_colors(pal.seam, alphas))   # the seam's color unfogged: the fog is in its alpha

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
      draw_polygon(rect, ribbon, gradient=vertical_gradient(rect, top, 1.0, glow, [0.0, 0.45, 1.0]))

  @staticmethod
  def path_ribbon_at(cam: ChaseCamera, model: SceneModel, max_x: float, lead_d: float | None,
                     half_w: float) -> tuple[np.ndarray, np.ndarray] | None:
    """The path as a screen polygon, from the bottom of the view to its end (short of the lead car, where a sharp
    turn swings it sideways, or where it leaves the drawn road), and each left-edge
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
    crossing = path_leaves_road(path, model)
    if crossing is not None:
      end = min(end, crossing)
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
      if dashed[i]:  # every dash of the line in one projection and one draw
        a0 = repeating(self._phase, DASH_PERIOD, -2.0, NEAR_X - DASH_LEN, max_x)
        a, b = np.maximum(NEAR_X, a0), np.minimum(max_x, a0 + DASH_LEN)
        keep = b > a
        a, b = a[keep], b[keep]
        if a.size == 0:
          continue
        ya, yb = line_y(ln, a), line_y(ln, b)
        w = np.float32(LINE_HALF_W)
        quads = cam.project(np.stack([a, a, b, b], axis=1), np.stack([ya - w, ya + w, yb + w, yb - w], axis=1))
        dash_alpha = alpha * np.asarray(end_fade((a + b) / 2, self._end_x), dtype=np.float64)
        self._quads(quads, fogged_packed(pal.line, a, 255 * dash_alpha, pal))
      else:
        ys = line_y(ln, xs)
        ribbon = np.vstack([cam.project(xs, ys - LINE_HALF_W), cam.project(xs, ys + LINE_HALF_W)[::-1]])
        draw_polygon(rect, ribbon, gradient=self._fog_gradient(cam, pal.line, alpha, alpha * 0.6, pal, self._end_x))

  # --- beside the road: posts, trees, the lead cars -----------------------------------------------------------

  def _draw_roadside(self, cam: ChaseCamera, model: SceneModel, posts: bool, trees: list[SceneTree],
                     leads: list[SceneLead], pal: Palette = RENDERED, side_roads: list[SideRoadPath] | None = None) -> None:
    """Posts, trees and lead cars, far to near, so a nearer one covers a farther one. No post stands in a side road."""
    post_list: list[tuple[float, float, tuple]] = []  # (x, y, reflector color)
    if posts:
      xs = repeating(self._phase, POST_SPACING, 10.0, NEAR_X, min(POST_MAX_X, model.max_x))
      bounds = road_bounds(model, xs) if xs.size else None
      if bounds is not None:
        for i, x in enumerate(xs):
          post_list.append((float(x), float(bounds[0][i]) - POST_OFFSET, REFLECTOR_LEFT))
          post_list.append((float(x), float(bounds[1][i]) + POST_OFFSET, REFLECTOR_RIGHT))
    if side_roads:
      post_list = clear_of_side_roads(post_list, [(p[0], p[1], SIDE_ROAD_CLEAR) for p in post_list], side_roads)
    order = ([(p[0], 0, i) for i, p in enumerate(post_list)] + [(t.x, 1, i) for i, t in enumerate(trees)] +
             [(float(ld.d_rel), 2, i) for i, ld in enumerate(leads)])
    posts_drawn = self._post_quads(cam, post_list, pal)
    # everything goes into one batch, far to near, and is drawn in one call at the end
    self._batch = TriBatch()
    try:
      for _, kind, i in sorted(order, key=lambda it: -it[0]):
        if kind == 0:
          self._quads(*posts_drawn[i])
        elif kind == 1:
          self._draw_tree(cam, trees[i], pal)
        else:
          self.draw_lead_vehicle(cam, leads[i], pal)
      self._batch.draw()
    finally:
      self._batch = None

  @staticmethod
  def _post_quads(cam: ChaseCamera, posts: list[tuple[float, float, tuple]],
                  pal: Palette = RENDERED) -> list[tuple[np.ndarray, np.ndarray]]:
    """Each post's quads (its post, then its reflector) and their colors, every post projected in one call."""
    if not posts:
      return []
    x = np.array([p[0] for p in posts], dtype=np.float32)
    y = np.array([p[1] for p in posts], dtype=np.float32)
    four = np.ones((1, 4), dtype=np.float32)
    body = cam.project(x[:, None] * four, np.stack([y - 0.06, y + 0.06, y + 0.06, y - 0.06], axis=1),
                       np.array([0.0, 0.0, 1.05, 1.05], dtype=np.float32))
    refl = cam.project((x - np.float32(0.01))[:, None] * four, np.stack([y - 0.05, y + 0.05, y + 0.05, y - 0.05], axis=1),
                       np.array([0.82, 0.82, 0.98, 0.98], dtype=np.float32))
    out = []
    for i, (px, _, reflector) in enumerate(posts):
      rc = fogged(reflector, px, pal=pal)
      if pal.night > 0.0:  # reflectors catch your headlights: they shine through the dark
        rc = rl.Color(*mix((rc.r, rc.g, rc.b), reflector, pal.night), 255)
      colors = np.concatenate([_packed(fogged(pal.post, px, pal=pal)), _packed(rc)])
      out.append((np.stack([body[i], refl[i]]), colors))
    return out

  def _draw_tree(self, cam: ChaseCamera, tree: SceneTree, pal: Palette) -> None:
    x, y, h, r = tree.x, tree.y, tree.height, tree.crown_r
    px = cam.focal / max(x - CAM_X, 0.5)  # screen px per meter at the tree's distance
    self._face(cam, x, y - 0.18, y + 0.18, 0.0, h * 0.45, fogged(pal.trunk, x, pal=pal))
    c = cam.project([x, x], [y, y - r * 0.25], [h * 0.62, h * 0.74])   # the crown, and its highlight
    self._ellipse(int(c[0, 0]), int(c[0, 1]), r * px, r * px * 1.25, fogged(pal.tree, x, pal=pal))
    self._ellipse(int(c[1, 0]), int(c[1, 1]), r * px * 0.55, r * px * 0.6, fogged(mix(pal.tree, (255, 255, 255), 0.12), x, pal=pal))

  # --- lead car ------------------------------------------------------------------------------------------------

  @staticmethod
  def lead_drawn(d_rel: float) -> bool:
    return NEAR_X + 2.0 <= d_rel <= 250.0

  def draw_lead_vehicle(self, cam: ChaseCamera, lead: SceneLead, pal: Palette = RENDERED) -> None:
    d, y = float(lead.d_rel), float(lead.y_right)
    if not self.lead_drawn(d):
      return
    body, light = fogged(pal.car, d, pal=pal), fogged(mix(pal.car, (255, 255, 255), 0.2), d, pal=pal)
    dark, glass = fogged(mix(pal.car, (0, 0, 0), 0.5), d, pal=pal), fogged(pal.glass, d, pal=pal)
    tail = fogged(TAIL, d, pal=pal)
    if pal.night > 0.0:  # tail lights are lit: they shine through the dark
      tail = rl.Color(*mix((tail.r, tail.g, tail.b), TAIL_GLOW, pal.night), 255)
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

  def _quad(self, p: np.ndarray, color: rl.Color) -> None:
    """Quad given as near-left, near-right, far-right, far-left (any consistent loop works). Into the open batch
    while _draw_roadside fills one; else drawn now."""
    if self._batch is not None:
      self._batch.quad(p, color)
    else:
      draw_strip(p[[0, 1, 3, 2]], color)

  _poly4 = _quad

  def _quads(self, loops: np.ndarray, colors: np.ndarray) -> None:
    """Many quads, (N, 4, 2) loops and (N,) packed colors, in one draw; into the open batch while there is one."""
    if self._batch is not None:
      self._batch.quads(loops, colors)
    else:
      batch = TriBatch()
      batch.quads(loops, colors)
      batch.draw()

  def _ellipse(self, cx: float, cy: float, rx: float, ry: float, color: rl.Color) -> None:
    if self._batch is not None:
      self._batch.ellipse(cx, cy, rx, ry, color)
    else:
      draw_ellipse(cx, cy, rx, ry, color)

  def _face(self, cam: ChaseCamera, x: float, y0: float, y1: float, h0: float, h1: float, color: rl.Color) -> None:
    """Upright rectangle facing you at distance x, from y0 to y1 and h0 to h1."""
    self._quad(cam.project([x, x, x, x], [y0, y1, y1, y0], [h0, h0, h1, h1]), color)

  def _top(self, cam: ChaseCamera, x0: float, x1: float, y0: float, y1: float, h: float, color: rl.Color) -> None:
    """Flat rectangle at height h, from x0 to x1 and y0 to y1."""
    self._quad(cam.project([x0, x0, x1, x1], [y0, y1, y1, y0], h), color)
