"""
BluePilot: mapd's offline map tiles, read as a road graph.

sunnypilot's mapd downloads OpenStreetMap roads as 0.25 degree tiles under Paths.mapd_root()/offline, in two degree
folders: offline/<lat floored to 2>/<lon floored to 2>/<minLat>_<minLon>_<maxLat>_<maxLon>, packed Cap'n Proto in the
schema of bluepilot/vendor/mapd_offline/offline.capnp. A tile holds every road that reaches within its overlap of
the tile. Each road keeps its name, route number, lane count (0: not tagged), one-way flag and its points; there is
no road type, so a ramp is only ever a guess from its shape.

Tile turns one into a graph in meters east (x) and north (y) of the tile's center. A point roads share is one node;
a junction is a node with three or more neighbors (two roads that only meet end to end are one road split in two).
"""
import math
import os
from dataclasses import dataclass

import numpy as np

TILE_DEG = 0.25
GROUP_DEG = 2
SCHEMA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "vendor", "mapd_offline", "offline.capnp")
TRAVERSAL_WORDS = 1 << 40   # a city tile is a few MB: past pycapnp's default limit
M_PER_DEG_LAT = 110540.0
M_PER_DEG_LON = 111320.0    # at the equator; times cos(latitude)

_schema = None


def _offline():
  global _schema
  if _schema is None:
    import capnp
    capnp.remove_import_hook()
    _schema = capnp.load(SCHEMA)
  return _schema.Offline


def tile_bounds(lat: float, lon: float) -> tuple[float, float, float, float]:
  la, lo = math.floor(lat / TILE_DEG) * TILE_DEG, math.floor(lon / TILE_DEG) * TILE_DEG
  return la, lo, la + TILE_DEG, lo + TILE_DEG


def tile_path(root: str, lat: float, lon: float) -> str:
  """The tile file that holds a position, as mapd names it."""
  la, lo, la1, lo1 = tile_bounds(lat, lon)
  group = f"{int(math.floor(la / GROUP_DEG) * GROUP_DEG)}/{int(math.floor(lo / GROUP_DEG) * GROUP_DEG)}"
  return os.path.join(root, "offline", group, f"{la:.6f}_{lo:.6f}_{la1:.6f}_{lo1:.6f}")


@dataclass(frozen=True)
class Road:
  nodes: np.ndarray   # node ids, in the road's own order
  lanes: int          # 0: not tagged
  one_way: bool       # drivable only in the order of its nodes
  named: bool         # has a name or a route number


class Tile:
  """A tile's roads as a graph: node positions, the roads through each node, each node's neighbors."""

  def __init__(self, data: bytes):
    tile = _offline().from_bytes_packed(data, traversal_limit_in_words=TRAVERSAL_WORDS)
    self.bounds = (tile.minLat, tile.minLon, tile.maxLat, tile.maxLon)
    self.lat0 = (tile.minLat + tile.maxLat) / 2
    self.lon0 = (tile.minLon + tile.maxLon) / 2
    self.kx = M_PER_DEG_LON * math.cos(math.radians(self.lat0))
    ids: dict[tuple[int, int], int] = {}
    xy: list[tuple[float, float]] = []
    self.roads: list[Road] = []
    for w in tile.ways:
      nodes = []
      for n in w.nodes:
        key = (round(n.latitude * 1e7), round(n.longitude * 1e7))
        nid = ids.get(key)
        if nid is None:
          nid = ids[key] = len(xy)
          xy.append(((n.longitude - self.lon0) * self.kx, (n.latitude - self.lat0) * M_PER_DEG_LAT))
        if not nodes or nodes[-1] != nid:
          nodes.append(nid)
      if len(nodes) >= 2:
        self.roads.append(Road(np.array(nodes, dtype=np.int32), int(w.lanes), bool(w.oneWay), bool(w.name or w.ref)))
    self.xy = np.array(xy, dtype=np.float64).reshape(-1, 2)

    # the roads through each node (road, index along it), and each node's neighbors
    self.at_node: list[list[tuple[int, int]]] = [[] for _ in range(len(self.xy))]
    neighbors: list[set[int]] = [set() for _ in range(len(self.xy))]
    seg_a, seg_road, seg_k = [], [], []
    for r, road in enumerate(self.roads):
      ns = road.nodes
      for k, nid in enumerate(ns):
        self.at_node[nid].append((r, k))
        if k:
          neighbors[nid].add(int(ns[k - 1]))
          neighbors[int(ns[k - 1])].add(int(nid))
      seg_a.append(ns[:-1])
      seg_road.append(np.full(len(ns) - 1, r, dtype=np.int32))
      seg_k.append(np.arange(len(ns) - 1, dtype=np.int32))
    self.degree = np.array([len(s) for s in neighbors], dtype=np.int32)
    # every road segment: from node, to node, its road and its index along the road
    self.seg_road = np.concatenate(seg_road) if seg_road else np.empty(0, dtype=np.int32)
    self.seg_k = np.concatenate(seg_k) if seg_k else np.empty(0, dtype=np.int32)
    a = np.concatenate(seg_a) if seg_a else np.empty(0, dtype=np.int32)
    self.seg_from = self.xy[a] if len(a) else np.empty((0, 2))
    self.seg_to = self.xy[np.array([self.roads[r].nodes[k + 1] for r, k in zip(self.seg_road, self.seg_k, strict=True)],
                                   dtype=np.int32)] if len(a) else np.empty((0, 2))

  @classmethod
  def load(cls, path: str) -> "Tile | None":
    """The tile at path; None when it is missing or cannot be read (a partial download, another format)."""
    try:
      with open(path, "rb") as f:
        return cls(f.read())
    except Exception:
      return None

  def contains(self, lat: float, lon: float) -> bool:
    return self.bounds[0] <= lat < self.bounds[2] and self.bounds[1] <= lon < self.bounds[3]

  def to_xy(self, lat: float, lon: float) -> np.ndarray:
    return np.array([(lon - self.lon0) * self.kx, (lat - self.lat0) * M_PER_DEG_LAT])
