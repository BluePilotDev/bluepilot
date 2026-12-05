"""
BluePilot: bp_map_ahead, the roads that leave yours ahead, from mapd's downloaded map tiles.

Twice a second: put the GPS fix on the map (sunnypilot's fused fix, which carries on through turns and tunnels, else
the raw one), follow your road 150 m ahead and send mapAheadBP with every road that leaves it. A fix puts you where
you were when it was taken: the fused one about 0.2 s ago, the raw one a second or two ago (it comes once a second and
the receiver takes over half a second to report it; while the fuser is not running it passes that raw fix through
unchanged). So the fix is moved on along your heading by the distance you have covered since, or every road ahead
would be drawn 20 m or more beyond where it is. The comma 3X rendered world
draws them. A tile loads when you cross into it (about two seconds on the device, so nothing is sent meanwhile); one
that is missing or cannot be read is tried again after RETRY_S, since mapd may still be downloading it.

Runs only while gate.should_run says so, and selfdrived leaves it out of processNotRunning: this only feeds a drawing.
"""
import math
import os
import time
from dataclasses import dataclass, field

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.gps import get_gps_location_service
from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog

from openpilot.bluepilot.selfdrive.map_ahead.ahead import Match, SideRoad, match, side_roads_ahead
from openpilot.bluepilot.selfdrive.map_ahead.gate import maps_downloaded
from openpilot.bluepilot.selfdrive.map_ahead.tiles import Tile, tile_path

RATE_HZ = 2.0
MOVING = 3.0        # m/s: below this the GPS heading means little, so any road through the fix will do
RETRY_S = 30.0
MAX_SIDE_ROADS = 8
RAW_LATENCY = {'gpsLocation': 0.63, 'gpsLocationExternal': 0.095}  # s from a raw fix to its message (as gps_fuser)
MAX_AGE = 3.0       # s: an older fix is moved on no further than this

Status = custom.MapAheadBP.Status


@dataclass(frozen=True)
class Fix:
  lat: float
  lon: float
  bearing: float
  speed: float
  age: float = 0.0    # s since the fix was taken


@dataclass
class Result:
  status: int
  match: Match | None = None
  side_roads: list[SideRoad] = field(default_factory=list)
  lanes: int = 0
  one_way: bool = False


class MapAhead:
  def __init__(self, root: str):
    self.root = root
    self.tile: Tile | None = None
    self.failed: dict[str, float] = {}   # tile path: when it last failed to load
    self.prev: Match | None = None

  def _tile_for(self, fix: Fix, now: float) -> Tile | None:
    if self.tile is not None and self.tile.contains(fix.lat, fix.lon):
      return self.tile
    path = tile_path(self.root, fix.lat, fix.lon)
    if now - self.failed.get(path, -RETRY_S) < RETRY_S:
      return None
    t0 = time.monotonic()
    tile = Tile.load(path)
    if tile is None:
      self.failed[path] = now
      cloudlog.info(f"bp_map_ahead: no readable tile at {os.path.basename(path)}")
    else:
      self.failed.pop(path, None)
      cloudlog.info(f"bp_map_ahead: tile {os.path.basename(path)}, {len(tile.roads)} roads, {time.monotonic() - t0:.1f} s")
    self.tile, self.prev = tile, None
    return tile

  def update(self, fix: Fix | None, now: float) -> Result:
    if not maps_downloaded(self.root):
      self.tile, self.prev = None, None
      return Result(Status.noMaps)
    if fix is None:
      return Result(Status.noFix)
    tile = self._tile_for(fix, now)
    if tile is None:
      return Result(Status.noTile)
    xy = tile.to_xy(fix.lat, fix.lon)
    moving = fix.speed >= MOVING
    if moving:  # where you are now: on along your heading by what you have covered since the fix
      b = math.radians(fix.bearing)
      xy = xy + fix.speed * fix.age * np.array([math.sin(b), math.cos(b)])
    m = match(tile, xy, fix.bearing, moving, self.prev)
    self.prev = m
    if m is None:
      return Result(Status.noRoad)
    road = tile.roads[m.road]
    return Result(Status.matched, m, side_roads_ahead(tile, m)[:MAX_SIDE_ROADS], road.lanes, road.one_way)


def read_fix(sm: messaging.SubMaster, services: list[str], now: float) -> Fix | None:
  """The fused fix, else the raw one, with its age at now (monotonic s). A gpsLocationSP that is not fused is the raw
  fix passed through, republished with no age of its own, so the raw message is read instead."""
  for s in services:
    g = sm[s]
    if not (sm.seen[s] and sm.alive[s] and g.hasFix and not (g.latitude == 0.0 and g.longitude == 0.0)):
      continue
    if s == 'gpsLocationSP' and not g.fused:
      continue
    age = now - sm.logMonoTime[s] * 1e-9 + RAW_LATENCY.get(s, 0.0)
    return Fix(g.latitude, g.longitude, g.bearingDeg, g.speed, min(max(age, 0.0), MAX_AGE))
  return None


def to_message(r: Result, valid: bool = True):
  msg = messaging.new_message('mapAheadBP', valid=valid)
  out = msg.mapAheadBP
  out.status = r.status
  out.roadLanes = max(0, min(255, r.lanes))
  out.roadOneWay = r.one_way
  if r.match is not None:
    out.matchOffset = r.match.offset
  roads = out.init('sideRoads', len(r.side_roads))
  for o, s in zip(roads, r.side_roads, strict=True):
    o.distance, o.angleDeg = s.distance, s.angle
    o.lanes = max(0, min(255, s.lanes))
    o.oneWay, o.named, o.ramp, o.id = s.one_way, s.named, s.ramp, s.node
    o.shapeAlong = [p[0] for p in s.shape]
    o.shapeRight = [p[1] for p in s.shape]
  return msg


def main():
  services = ['gpsLocationSP', get_gps_location_service(Params())]
  sm = messaging.SubMaster(services)
  pm = messaging.PubMaster(['mapAheadBP'])
  ahead = MapAhead(Paths.mapd_root())
  rk = Ratekeeper(RATE_HZ, print_delay_threshold=None)
  while True:
    sm.update(0)
    now = time.monotonic()
    pm.send('mapAheadBP', to_message(ahead.update(read_fix(sm, services, now), now)))
    rk.keep_time()


if __name__ == "__main__":
  main()
