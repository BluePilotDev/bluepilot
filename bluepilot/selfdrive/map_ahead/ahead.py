"""
BluePilot: where you are on the map, and the roads that leave yours ahead.

match() puts a position and heading on the nearest road that runs the way you are going. side_roads_ahead() follows
that road forward (onto the straightest road where it ends) and lists every road that leaves it at a junction: how
far ahead, at what angle, its lane count, whether it is one-way or named, whether it looks like a ramp (unnamed,
one-way away from you, at a shallow angle: the tiles do not say which roads are ramps), and its shape: the road
followed SHAPE_LEN from the junction (RAMP_SHAPE_LEN for a ramp), carrying on where it ends onto the straightest road,
in meters along and to the right of your heading at the junction. A roundabout's ring comes out as two arcs, one each
way round from where you enter it.

Positions are a tile's meters east (x) and north (y); headings are compass degrees (0 north, 90 east).
"""
import math
from dataclasses import dataclass

import numpy as np

from openpilot.bluepilot.selfdrive.map_ahead.tiles import Tile

MATCH_RADIUS = 25.0         # m: no road this close, no match
MAX_HEADING_DIFF = 45.0     # degrees, moving: a road at more than this to your heading is not yours
HEADING_COST = 0.15         # m of distance one degree of heading difference costs, when roads are close together
STAY_BONUS = 6.0            # m: the road matched last time wins a near tie (a junction's other road)
LOOK_AHEAD = 150.0          # m of road followed
CONTINUE_MAX_TURN = 50.0    # degrees: where a road ends, the next one this straight carries you on
RAMP_MAX_ANGLE = 40.0       # degrees: a one-way, unnamed road leaving at no more than this looks like a ramp
MAX_STEPS = 400
SHAPE_LEN = 80.0            # m of each side road's shape
RAMP_SHAPE_LEN = 160.0      # m of a ramp's: it leaves at a shallow angle and takes a while to clear your road
SHAPE_MAX_POINTS = 24
SHAPE_MIN_STEP = 3.0        # m between kept shape points
SHAPE_MAX_TURN = 60.0       # degrees: where a side road ends, the next road this straight carries its shape on


@dataclass(frozen=True)
class Match:
  road: int
  k: int              # the segment: from the road's node k to node k + 1
  forward: bool       # you travel in the road's node order
  point: np.ndarray   # the nearest point on the road
  offset: float       # m from that point (GPS error plus how far you are from the road's centerline)


@dataclass(frozen=True)
class SideRoad:
  distance: float     # m ahead along your road
  angle: float        # degrees from your heading there, positive to the right
  lanes: int          # 0: not tagged
  one_way: bool
  named: bool
  ramp: bool
  node: int           # the junction (stable while the tile is loaded)
  shape: tuple[tuple[float, float], ...] = ()  # (m along, m right) of your heading at the junction, from (0, 0)


def heading_of(v: np.ndarray) -> float:
  return math.degrees(math.atan2(float(v[0]), float(v[1]))) % 360.0


def angle_diff(a: float, b: float) -> float:
  """a minus b, in (-180, 180]."""
  return (a - b + 180.0) % 360.0 - 180.0


def match(tile: Tile, xy: np.ndarray, bearing: float, moving: bool, prev: Match | None = None) -> Match | None:
  a, b = tile.seg_from, tile.seg_to
  if len(a) == 0:
    return None
  lo, hi = np.minimum(a, b) - MATCH_RADIUS, np.maximum(a, b) + MATCH_RADIUS
  idx = np.nonzero(np.all((xy >= lo) & (xy <= hi), axis=1))[0]
  if idx.size == 0:
    return None
  d = b[idx] - a[idx]
  t = np.clip(((xy - a[idx]) * d).sum(1) / np.maximum((d ** 2).sum(1), 1e-9), 0.0, 1.0)
  near = a[idx] + d * t[:, None]
  dist = np.hypot(*(xy - near).T)
  hd = np.degrees(np.arctan2(d[:, 0], d[:, 1])) % 360.0
  fwd_diff = np.abs((hd - bearing + 180.0) % 360.0 - 180.0)
  forward = fwd_diff <= 90.0
  dh = np.where(forward, fwd_diff, 180.0 - fwd_diff)
  one_way = np.array([tile.roads[r].one_way for r in tile.seg_road[idx]])
  cost = dist + (HEADING_COST * dh if moving else 0.0)
  if prev is not None:
    cost = cost - np.where(tile.seg_road[idx] == prev.road, STAY_BONUS, 0.0)
  bad = dist > MATCH_RADIUS
  if moving:
    bad |= (dh > MAX_HEADING_DIFF) | (one_way & ~forward)
  cost = np.where(bad, np.inf, cost)
  j = int(np.argmin(cost))
  if not np.isfinite(cost[j]):
    return None
  s = int(idx[j])
  return Match(int(tile.seg_road[s]), int(tile.seg_k[s]), bool(forward[j]) or not moving, near[j], float(dist[j]))


def _branches(tile: Tile, node: int):
  """(road, index, step, next node) for every way out of a node along a road."""
  for r, k in tile.at_node[node]:
    ns = tile.roads[r].nodes
    for step in (-1, 1):
      if 0 <= k + step < len(ns):
        yield r, k, step, int(ns[k + step])


def trace_shape(tile: Tile, road: int, k: int, step: int, heading: float, length: float) -> tuple[tuple[float, float], ...]:
  """A side road's shape from the junction at its node k, leaving in direction step: up to length meters, as points
  along and to the right of heading (compass degrees). Where the road ends it carries on onto the straightest road
  (a road split in two records, or round a roundabout's ring), and it stops where it comes back to a point it passed."""
  th = math.radians(heading)
  along, right = np.array([math.sin(th), math.cos(th)]), np.array([math.cos(th), -math.sin(th)])
  ns = tile.roads[road].nodes
  origin = int(ns[k])
  o = tile.xy[origin]
  pts = [(0.0, 0.0)]
  seen = {origin}
  prev, run, i = o, 0.0, k + step
  for _ in range(MAX_STEPS):
    if not 0 <= i < len(ns):  # the road ends: on along the straightest road from here, if one is straight enough
      end = int(ns[i - step])
      heading_in = heading_of(tile.xy[end] - tile.xy[int(ns[i - 2 * step])]) if 0 <= i - 2 * step < len(ns) else heading
      best = None
      for r, kk, s, to in _branches(tile, end):
        if to in seen:
          continue
        turn = abs(angle_diff(heading_of(tile.xy[to] - tile.xy[end]), heading_in))
        if turn <= SHAPE_MAX_TURN and (best is None or turn < best[0]):
          best = (turn, r, kk, s)
      if best is None:
        break
      _, road, kk, step = best
      ns = tile.roads[road].nodes
      i = kk + step
    nid = int(ns[i])
    if nid in seen:
      break
    seen.add(nid)
    p = tile.xy[nid]
    d = float(np.hypot(*(p - prev)))
    if run + d >= length:
      q = prev + (p - prev) * ((length - run) / max(d, 1e-6))
      pts.append((float((q - o) @ along), float((q - o) @ right)))
      break
    run += d
    prev = p
    pts.append((float((p - o) @ along), float((p - o) @ right)))
    i += step
  return _thin(pts)


def _thin(pts: list[tuple[float, float]]) -> tuple[tuple[float, float], ...]:
  """Drops points closer than SHAPE_MIN_STEP to the last kept one (always keeping the ends), then every other point
  until at most SHAPE_MAX_POINTS are left."""
  if len(pts) <= 2:
    return tuple(pts)
  kept = [pts[0]]
  for p in pts[1:-1]:
    if math.hypot(p[0] - kept[-1][0], p[1] - kept[-1][1]) >= SHAPE_MIN_STEP:
      kept.append(p)
  kept.append(pts[-1])
  while len(kept) > SHAPE_MAX_POINTS:
    kept = kept[:-1:2] + [kept[-1]]
  return tuple(kept)


def side_roads_ahead(tile: Tile, m: Match, max_dist: float = LOOK_AHEAD) -> list[SideRoad]:
  road, step = m.road, (1 if m.forward else -1)
  ns = tile.roads[road].nodes
  i = m.k + 1 if m.forward else m.k              # the first node ahead
  came_from = int(ns[m.k] if m.forward else ns[m.k + 1])
  pos, run = m.point, 0.0
  out: list[SideRoad] = []
  seen: set[int] = set()
  for _ in range(MAX_STEPS):
    nid = int(ns[i])
    if nid in seen:
      break
    seen.add(nid)
    v = tile.xy[nid] - pos
    run += float(np.hypot(*v))
    if run > max_dist:
      break
    heading_in = heading_of(v) if run > 1e-3 else heading_of(tile.xy[nid] - tile.xy[came_from])
    # where you go on from here: along this road, or where it ends, the straightest road on
    nxt = None
    if 0 <= i + step < len(ns):
      nxt = (road, i, step, int(ns[i + step]))
    else:
      best = None
      for r, k, s, to in _branches(tile, nid):
        if to == came_from or (tile.roads[r].one_way and s < 0):
          continue
        turn = abs(angle_diff(heading_of(tile.xy[to] - tile.xy[nid]), heading_in))
        if turn <= CONTINUE_MAX_TURN and (best is None or turn < best[0]):
          best = (turn, (r, k, s, to))
      nxt = None if best is None else best[1]
    if tile.degree[nid] >= 3:
      listed: set[int] = set()
      rings: set[int] = set()  # a closed road (a roundabout's ring, a loop street) is listed once, not each way round
      for r, k, s, to in _branches(tile, nid):
        if to in (came_from, None if nxt is None else nxt[3]) or to in listed or r in rings:
          continue
        listed.add(to)
        if tile.roads[r].nodes[0] == tile.roads[r].nodes[-1]:
          rings.add(r)
        rd = tile.roads[r]
        side_angle = angle_diff(heading_of(tile.xy[to] - tile.xy[nid]), heading_in)
        away = not rd.one_way or s > 0   # drivable away from the junction
        ramp = rd.one_way and away and not rd.named and abs(side_angle) <= RAMP_MAX_ANGLE
        shape = trace_shape(tile, r, k, s, heading_in, RAMP_SHAPE_LEN if ramp else SHAPE_LEN)
        out.append(SideRoad(run, side_angle, rd.lanes, rd.one_way, rd.named, ramp, nid, shape))
    if nxt is None:
      break
    road, i, step = nxt[0], nxt[1] + nxt[2], nxt[2]
    ns = tile.roads[road].nodes
    came_from, pos = nid, tile.xy[nid]
  return out
