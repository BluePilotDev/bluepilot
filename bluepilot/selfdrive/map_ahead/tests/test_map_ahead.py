import math
import os
import tempfile
import unittest
from dataclasses import dataclass
from unittest import mock

import numpy as np

from openpilot.cereal import messaging
from openpilot.bluepilot.selfdrive.map_ahead import ahead, gate, map_aheadd, tiles
from openpilot.bluepilot.selfdrive.map_ahead.tiles import Tile, tile_path

LAT0, LON0 = 42.125, -83.625   # the center of the tile 42.0..42.25, -83.75..-83.5
KX = tiles.M_PER_DEG_LON * math.cos(math.radians(LAT0))


def ll(x: float, y: float) -> tuple[float, float]:
  return LAT0 + y / tiles.M_PER_DEG_LAT, LON0 + x / KX


# Main runs north (two records, meeting at y=200). Cross crosses it at y=0. An unnamed one-way road leaves to the
# right at about 20 degrees at y=100 (a ramp), and an unnamed one-way road comes in from the left at y=200.
@dataclass
class TestRoad:
  name: str
  lanes: int
  one_way: bool
  pts: list[tuple[float, float]]


ROADS = [
  TestRoad("Main", 2, False, [(0, -200), (0, 0), (0, 100), (0, 200)]),
  TestRoad("Main", 2, False, [(0, 200), (0, 400)]),
  TestRoad("Cross", 0, False, [(-150, 0), (0, 0), (150, 0)]),
  TestRoad("", 1, True, [(0, 100), (30, 182), (60, 260)]),
  TestRoad("", 1, True, [(-100, 260), (0, 200)]),
]


def tile_bytes(roads=ROADS) -> bytes:
  t = tiles._offline().new_message()
  t.minLat, t.minLon, t.maxLat, t.maxLon = 42.0, -83.75, 42.25, -83.5
  ways = t.init("ways", len(roads))
  for w, r in zip(ways, roads, strict=True):
    w.name, w.lanes, w.oneWay = r.name, r.lanes, r.one_way
    nodes = w.init("nodes", len(r.pts))
    for n, p in zip(nodes, r.pts, strict=True):
      n.latitude, n.longitude = ll(*p)
  return t.to_bytes_packed()


class TestTiles(unittest.TestCase):
  def test_tile_path(self):
    self.assertEqual(tile_path("/r", 42.1, -83.6), "/r/offline/42/-84/42.000000_-83.750000_42.250000_-83.500000")
    self.assertEqual(tile_path("/r", -33.9, 151.2), "/r/offline/-34/150/-34.000000_151.000000_-33.750000_151.250000")

  def test_graph(self):
    t = Tile(tile_bytes())
    self.assertEqual(len(t.roads), 5)
    self.assertTrue(t.contains(42.1, -83.6))
    self.assertFalse(t.contains(42.3, -83.6))
    np.testing.assert_allclose(t.to_xy(*ll(10, 20)), [10, 20], atol=0.01)
    junctions = {tuple(np.round(t.xy[i])) for i in np.nonzero(t.degree >= 3)[0]}
    self.assertEqual(junctions, {(0, 0), (0, 100), (0, 200)})

  def test_missing_or_garbage(self):
    with tempfile.TemporaryDirectory() as d:
      self.assertIsNone(Tile.load(os.path.join(d, "nope")))
      bad = os.path.join(d, "bad")
      with open(bad, "wb") as f:
        f.write(b"\x00\x01not a tile" * 50)
      self.assertIsNone(Tile.load(bad))


class TestAhead(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.tile = Tile(tile_bytes())

  def side_roads(self, x, y, bearing, max_dist=300.0):
    m = ahead.match(self.tile, np.array([x, y], dtype=float), bearing, True)
    self.assertIsNotNone(m)
    assert m is not None
    return m, ahead.side_roads_ahead(self.tile, m, max_dist)

  def test_north(self):
    m, roads = self.side_roads(3, -50, 2)
    self.assertTrue(m.forward)
    self.assertAlmostEqual(m.offset, 3, places=3)
    got = [(round(s.distance), round(s.angle), s.ramp, s.named) for s in roads]
    self.assertEqual(got[:2], [(50, -90, False, True), (50, 90, False, True)])
    self.assertEqual(got[2], (150, 20, True, False))           # the ramp
    self.assertEqual(got[3], (250, -59, False, False))         # one-way in: not a ramp, carried on past Main's split
    self.assertEqual(len(got), 4)

  def test_shapes(self):
    _, roads = self.side_roads(3, -50, 0)
    shapes = [[(round(a), round(b)) for a, b in s.shape] for s in roads]
    self.assertEqual(shapes[0], [(0, 0), (0, -80)])            # Cross, cut at SHAPE_LEN
    self.assertEqual(shapes[1], [(0, 0), (0, 80)])
    self.assertEqual(shapes[2], [(0, 0), (82, 30), (150, 56)])  # the ramp, to RAMP_SHAPE_LEN
    self.assertEqual(shapes[3], [(0, 0), (41, -69)])           # it ends there

  def test_roundabout_ring(self):
    # a one-way ring of 12 points, radius 15 m, entered from the south by a two-way road
    ring = [(15 * math.sin(math.radians(a)), 100 + 15 - 15 * math.cos(math.radians(a))) for a in range(0, 360, 30)]
    t = Tile(tile_bytes([TestRoad("Entry", 2, False, [(0, -100), (0, 0), (0, 100)]),
                         TestRoad("", 1, True, [(0.0, 100.0)] + ring[1:] + [(0.0, 100.0)])]))
    m = ahead.match(t, np.array([1.0, -40.0]), 0, True)
    assert m is not None
    roads = ahead.side_roads_ahead(t, m)
    self.assertEqual(len(roads), 1)                            # the ring once, not once each way round
    shape = np.array(roads[0].shape)
    self.assertGreater(len(shape), 8)
    self.assertLess(float(np.abs(np.hypot(shape[1:, 0] - 15, shape[1:, 1]) - 15).max()), 0.5)  # on the circle
    self.assertLessEqual(len(shape), ahead.SHAPE_MAX_POINTS)

  def test_look_ahead_limit(self):
    _, roads = self.side_roads(3, -45, 0, max_dist=150)
    self.assertEqual([round(s.distance) for s in roads], [45, 45, 145])

  def test_south(self):
    m, roads = self.side_roads(-3, 150, 181)
    self.assertFalse(m.forward)
    got = [(round(s.distance), round(s.angle), s.ramp) for s in roads]
    self.assertEqual(got[0], (50, -160, False))                # the ramp, behind you: not one to take
    self.assertEqual(sorted(got[1:]), [(150, -90, False), (150, 90, False)])

  def test_wrong_way_on_a_one_way(self):
    # on the ramp, heading against it: no road (Main is 45 m off)
    self.assertIsNone(ahead.match(self.tile, np.array([45.0, 221.0]), 200, True))
    m = ahead.match(self.tile, np.array([45.0, 221.0]), 20, True)
    self.assertIsNotNone(m)
    assert m is not None
    self.assertEqual(m.road, 3)

  def test_heading_picks_the_road(self):
    # at the crossing heading east: Cross, not Main
    m = ahead.match(self.tile, np.array([4.0, 1.0]), 90, True)
    assert m is not None
    self.assertEqual(m.road, 2)
    self.assertIsNone(ahead.match(self.tile, np.array([500.0, 500.0]), 0, True))

  def test_stays_on_its_road(self):
    # equally near Main and Cross heading between them: the road matched before wins
    p = np.array([3.0, 3.0])
    first = ahead.match(self.tile, p, 45, True)
    assert first is not None
    again = ahead.match(self.tile, p, 45, True, first)
    assert again is not None
    self.assertEqual(again.road, first.road)
    other = ahead.match(self.tile, np.array([0.0, -40.0]), 0, True)
    switched = ahead.match(self.tile, p, 45, True, ahead.match(self.tile, np.array([-40.0, 0.0]), 90, True))
    assert other is not None and switched is not None
    self.assertNotEqual(switched.road, ahead.match(self.tile, p, 45, True, other).road)

  def test_stopped_takes_any_heading(self):
    self.assertIsNotNone(ahead.match(self.tile, np.array([45.0, 221.0]), 200, False))


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, return_default=False):
    return self.values.get(key)


class TestGate(unittest.TestCase):
  ON = {"BPSceneMapRoads": True, "BPHideCameraView": True, "BPDrivingScene": 1}

  def test_gate(self):
    with mock.patch.object(gate, "maps_downloaded", return_value=True):
      self.assertTrue(gate.should_run(True, FakeParams(**self.ON), None))
      # the old scenic road (2), until the UI moves it to 1 with scenery: still the rendered world
      self.assertTrue(gate.should_run(True, FakeParams(**{**self.ON, "BPDrivingScene": 2}), None))
      self.assertFalse(gate.should_run(False, FakeParams(**self.ON), None))
      for key, off in (("BPSceneMapRoads", False), ("BPHideCameraView", False), ("BPDrivingScene", 0),
                       ("BPDrivingScene", None), ("BPDrivingScene", "x")):
        self.assertFalse(gate.should_run(True, FakeParams(**{**self.ON, key: off}), None), key)
    with mock.patch.object(gate, "maps_downloaded", return_value=False):
      self.assertFalse(gate.should_run(True, FakeParams(**self.ON), None))

  def test_only_where_there_is_a_rendered_world(self):
    """The same settings, restored from a comma 3X backup: the process runs on the 3X and not on the comma four."""
    gate.has_rendered_world.cache_clear()
    self.addCleanup(gate.has_rendered_world.cache_clear)
    with mock.patch.object(gate, "maps_downloaded", return_value=True):
      for device, runs in (("tici", True), ("tizi", True), ("mici", False), ("pc", True)):
        gate.has_rendered_world.cache_clear()
        with self.subTest(device), mock.patch("openpilot.common.hardware.HARDWARE.get_device_type", return_value=device):
          self.assertEqual(gate.should_run(True, FakeParams(**self.ON), None), runs)

  def test_off_by_default(self):
    from openpilot.common.params import Params
    self.assertEqual(Params().get("BPSceneMapRoads", return_default=True), False)

  def test_wired_in(self):
    from openpilot.system.manager.process_config import managed_processes
    self.assertTrue(gate.PROCESS in managed_processes, gate.PROCESS)
    src = os.path.join(os.path.dirname(__file__), *[".."] * 4, "openpilot", "selfdrive", "selfdrived", "selfdrived.py")
    with open(src) as f:
      self.assertTrue(f"ignored_processes.add('{gate.PROCESS}')" in f.read())


class TestProcess(unittest.TestCase):
  def test_states(self):
    Status = map_aheadd.Status
    fix = map_aheadd.Fix(*ll(3, -45), 0.0, 10.0)
    with tempfile.TemporaryDirectory() as root:
      p = map_aheadd.MapAhead(root)
      self.assertEqual(p.update(fix, 0.0).status, Status.noMaps)
      os.makedirs(os.path.join(root, "offline"))
      self.assertEqual(p.update(None, 0.0).status, Status.noFix)
      with mock.patch.object(Tile, "load", wraps=Tile.load) as load:
        self.assertEqual(p.update(fix, 0.0).status, Status.noTile)
        self.assertEqual(p.update(fix, 10.0).status, Status.noTile)   # not tried again yet
        self.assertEqual(load.call_count, 1)
        path = tile_path(root, fix.lat, fix.lon)
        os.makedirs(os.path.dirname(path))
        with open(path, "wb") as f:
          f.write(tile_bytes())
        r = p.update(fix, 10.0 + map_aheadd.RETRY_S)
        self.assertEqual(r.status, Status.matched)
        p.update(fix, 40.0 + map_aheadd.RETRY_S)
        self.assertEqual(load.call_count, 2)                          # the tile stays loaded
      self.assertEqual((r.lanes, r.one_way), (2, False))
      far = map_aheadd.Fix(*ll(500, 500), 0.0, 10.0)
      self.assertEqual(p.update(far, 100.0).status, Status.noRoad)

      msg = map_aheadd.to_message(r).mapAheadBP
      self.assertEqual(msg.status, "matched")
      self.assertEqual(msg.roadLanes, 2)
      self.assertEqual(len(msg.sideRoads), 3)
      self.assertEqual([s.ramp for s in msg.sideRoads], [False, False, True])
      self.assertAlmostEqual(msg.sideRoads[2].distance, 145, delta=0.5)
      self.assertEqual([round(v) for v in msg.sideRoads[2].shapeAlong], [0, 82, 150])
      self.assertEqual([round(v) for v in msg.sideRoads[2].shapeRight], [0, 30, 56])

      # a fix 1.5 s old at 10 m/s: you are 15 m on, so every road is 15 m nearer
      late = p.update(map_aheadd.Fix(*ll(3, -45), 0.0, 10.0, age=1.5), 200.0)
      self.assertAlmostEqual(late.side_roads[2].distance, 130, delta=0.5)
      stopped = p.update(map_aheadd.Fix(*ll(3, -45), 0.0, 1.0, age=1.5), 200.0)
      self.assertAlmostEqual(stopped.side_roads[2].distance, 145, delta=0.5)   # below MOVING the heading means little

  def test_read_fix(self):
    class SM(messaging.SubMaster):  # the fields read_fix reads, no sockets
      def __init__(self, msgs, mono):
        self.data, self.logMonoTime = msgs, mono
        self.seen = self.alive = {k: k in msgs for k in ('gpsLocationSP', 'gpsLocation')}
        for k in ('gpsLocationSP', 'gpsLocation'):  # never received: the default message, as SubMaster has
          self.data.setdefault(k, getattr(messaging.new_message(k), k))

    def gps(service, fused=None):
      m = messaging.new_message(service)
      g = getattr(m, service)
      g.hasFix, g.latitude, g.longitude, g.bearingDeg, g.speed = True, LAT0, LON0, 90.0, 12.0
      if fused is not None:
        g.fused = fused
      return g

    services = ['gpsLocationSP', 'gpsLocation']
    fix = map_aheadd.read_fix(SM({'gpsLocationSP': gps('gpsLocationSP', True), 'gpsLocation': gps('gpsLocation')},
                                 {'gpsLocationSP': int(99.95e9), 'gpsLocation': int(99.5e9)}), services, 100.0)
    assert fix is not None
    self.assertAlmostEqual(fix.age, 0.05, places=6)                    # fused: only since its message
    fix = map_aheadd.read_fix(SM({'gpsLocationSP': gps('gpsLocationSP', False), 'gpsLocation': gps('gpsLocation')},
                                 {'gpsLocationSP': int(99.95e9), 'gpsLocation': int(99.5e9)}), services, 100.0)
    assert fix is not None
    self.assertAlmostEqual(fix.age, 0.5 + map_aheadd.RAW_LATENCY['gpsLocation'], places=6)  # raw passed through: the raw one
    fix = map_aheadd.read_fix(SM({'gpsLocation': gps('gpsLocation')}, {'gpsLocation': int(90e9)}), services, 100.0)
    assert fix is not None
    self.assertEqual(fix.age, map_aheadd.MAX_AGE)


if __name__ == "__main__":
  unittest.main()
