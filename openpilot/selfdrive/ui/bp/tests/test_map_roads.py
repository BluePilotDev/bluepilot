import unittest
from unittest import mock

import numpy as np
import raylib_nb as rl

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.bp.onroad import map_roads_bp
from openpilot.selfdrive.ui.bp.onroad.rendered_world import (
  MAP_BEND_STEP, MAP_MAX_TURN, NEAR_X, RENDERED, SIDE_ROAD_BEHIND, SIDE_ROAD_BEHIND_FADE, SIDE_ROAD_REACH_FADE, SIDE_ROAD_TURN_FIT,
  XS, MapRoad, RenderedWorld,
  SceneModel, SceneSideRoad, SceneSmoother, SideRoadPath, _offset_line,
  align_map_road, clear_of_side_roads, map_road_y, path_leaves_road, side_road_paths, visible_runs,
)


def straight_model() -> SceneModel:
  xs = np.linspace(0.0, 150.0, 20, dtype=np.float32)
  edge = lambda y: np.stack([xs, np.full_like(xs, y)], axis=-1)  # noqa: E731
  return SceneModel(lane_lines=[edge(-5.4), edge(-1.8), edge(1.8), edge(5.4)], lane_line_probs=np.ones(4, dtype=np.float32),
                    road_edges=[edge(-6.0), edge(6.0)], path=np.stack([xs, np.zeros_like(xs), np.zeros_like(xs)], axis=-1))


def message(status="matched", shape=((0.0, 0.0), (20.0, 10.0)), ahead=((0.0, 0.0), (100.0, 0.0)), offset=1.0,
            roundabout=False):
  m = messaging.new_message('mapAheadBP')
  m.mapAheadBP.status = status
  m.mapAheadBP.matchOffset = offset
  m.mapAheadBP.roadLanes = 2
  m.mapAheadBP.aheadAlong = [p[0] for p in ahead]
  m.mapAheadBP.aheadRight = [p[1] for p in ahead]
  r = m.mapAheadBP.init('sideRoads', 1)[0]
  r.distance, r.angleDeg, r.lanes, r.id = 40.0, 30.0, 2, 7
  r.roundabout = roundabout
  r.shapeAlong = [p[0] for p in shape]
  r.shapeRight = [p[1] for p in shape]
  return m.mapAheadBP


class TestSideRoadPaths(unittest.TestCase):
  def test_shape_placed_at_the_junction(self):
    paths = side_road_paths([SceneSideRoad(30.0, 90.0, 6.8, np.array([[0.0, 0.0], [0.0, 20.0]]))], straight_model(), 150.0)
    self.assertEqual(len(paths), 1)
    np.testing.assert_allclose(paths[0].points[0], [30.0, 0.0], atol=1e-3)
    np.testing.assert_allclose(paths[0].points[-1], [30.0, 20.0], atol=1e-3)
    self.assertAlmostEqual(paths[0].half_w, 3.4)

  def test_no_shape_is_straight_at_its_angle(self):
    p = side_road_paths([SceneSideRoad(30.0, -90.0, 6.8)], straight_model(), 150.0)[0].points
    np.testing.assert_allclose(p[:, 0], 30.0, atol=1e-3)
    self.assertLess(float(p[-1, 1]), -20.0)

  def test_out_of_range(self):
    far_behind = -SIDE_ROAD_BEHIND - 1.0
    self.assertEqual(side_road_paths([SceneSideRoad(far_behind, 90.0, 6.8), SceneSideRoad(200.0, 90.0, 6.8)], straight_model(), 150.0), [])

  def test_a_roundabout_shows_to_the_end_of_your_road(self):
    # your drawn road ends at 100 m, where the map's road meets a roundabout: its ring and the roads off it, listed
    # there, are drawn in full; another road there is not drawn yet (it would hang off the end of your road)
    ring = np.array([[0.0, 0.0], [20.0, 20.0], [40.0, 0.0], [0.0, 0.0]])
    paths = side_road_paths([SceneSideRoad(100.0, 45.0, 6.8, ring, at_road_end=True), SceneSideRoad(100.0, 45.0, 6.8, ring)],
                            straight_model(), 100.0)
    self.assertEqual([p.alpha for p in paths], [1.0])

  def test_junction_passed(self):
    # a road whose junction is 5 m behind you, running on ahead of you (a roundabout's ring drawn from where you
    # entered it): still drawn, in full, from the near edge of the view; one further behind fades out
    shape = np.array([[0.0, 0.0], [20.0, 20.0], [40.0, 0.0]])
    fading = -SIDE_ROAD_BEHIND + SIDE_ROAD_BEHIND_FADE / 2
    paths = side_road_paths([SceneSideRoad(-5.0, 45.0, 6.8, shape), SceneSideRoad(fading, 45.0, 6.8, shape)],
                            straight_model(), 150.0)
    self.assertEqual([p.alpha for p in paths], [1.0, 0.5])
    np.testing.assert_allclose(paths[0].points[0], [-5.0, 0.0], atol=1e-3)
    runs = visible_runs(paths[0].points)
    self.assertEqual(len(runs), 1)
    self.assertAlmostEqual(float(runs[0][0][0]), NEAR_X)

  def test_fades_in_at_the_road_s_end(self):
    # the drawn road ends at 60 m: a road just inside it is faint, one SIDE_ROAD_REACH_FADE inside it in full
    paths = side_road_paths([SceneSideRoad(x, 90.0, 6.8) for x in (58.0, 60.0 - SIDE_ROAD_REACH_FADE, 61.0)], straight_model(), 60.0)
    self.assertEqual([round(p.alpha, 2) for p in paths], [round(2.0 / SIDE_ROAD_REACH_FADE, 2), 1.0])

  def test_turned_into_is_placed_on_the_ground(self):
    # you have turned 90 degrees left into a road that left 5 m ahead to the left: its junction is now 5 m to your
    # right and it runs straight ahead of you, whatever the model's road does
    shape = np.array([[0.0, 0.0], [0.0, -20.0]])
    p = side_road_paths([SceneSideRoad(5.0, -90.0, 6.8, shape, turn=-np.pi / 2)], straight_model(), 150.0)[0].points
    np.testing.assert_allclose(p[0], [0.0, 5.0], atol=1e-6)
    np.testing.assert_allclose(p[-1], [20.0, 5.0], atol=1e-6)
    # not turned: placed by the model's road (its center at the junction), as before
    p = side_road_paths([SceneSideRoad(30.0, -90.0, 6.8, shape, side=2.0)], straight_model(), 150.0)[0].points
    np.testing.assert_allclose(p[0], [30.0, 0.0], atol=1e-3)
    # half way to SIDE_ROAD_TURN_FIT: half of each
    half = -float(SIDE_ROAD_TURN_FIT) / 2
    p = side_road_paths([SceneSideRoad(30.0, -90.0, 6.8, shape, side=2.0, turn=half)], straight_model(), 150.0)[0].points
    ground = np.array([30.0 * np.cos(half) + 2.0 * np.sin(half), -30.0 * np.sin(half) + 2.0 * np.cos(half)])
    np.testing.assert_allclose(p[0], (ground + [30.0, 0.0]) / 2, atol=1e-3)

  def test_visible_runs_cut_at_near_x(self):
    runs = visible_runs(np.array([[10.0, 0.0], [0.0, 5.0], [-5.0, 8.0], [5.0, 12.0]]))
    self.assertEqual(len(runs), 2)
    self.assertAlmostEqual(float(runs[0][-1][0]), NEAR_X)
    self.assertAlmostEqual(float(runs[1][0][0]), NEAR_X)
    self.assertEqual(visible_runs(np.array([[0.0, 0.0], [1.0, 5.0]])), [])

  def test_offset_line(self):
    # a side road leaving to the right (+y): its right edge (+ offset) is on the far side, toward you (-x)
    run = np.array([[30.0, 0.0], [30.0, 10.0], [30.0, 20.0]])
    np.testing.assert_allclose(_offset_line(run, 3.0), [[27.0, 0.0], [27.0, 10.0], [27.0, 20.0]])
    np.testing.assert_allclose(_offset_line(np.array([[3.0, 0.0], [3.0, 10.0]]), 3.0)[:, 0], [NEAR_X, NEAR_X])  # kept past NEAR_X

  def test_covers(self):
    path = SideRoadPath(np.array([[30.0, 0.0], [30.0, 40.0]]), 3.0)
    self.assertTrue(bool(path.covers(31.0, 20.0, 1.0)))
    self.assertFalse(bool(path.covers(40.0, 20.0, 1.0)))
    self.assertFalse(bool(path.covers(30.0, 0.5, 1.0)))   # on your road, where it starts: not its own
    np.testing.assert_array_equal(path.covers(np.array([31.0, 40.0]), np.array([20.0, 20.0]), 1.0), [True, False])


class TestSideRoadDrawing(unittest.TestCase):
  RECT = rl.Rectangle(0, 0, 2160, 1080)

  def test_shoulders_and_roads_in_one_draw(self):
    # two crossing roads, 4 and 6 pieces long, both nearer than the fog so each layer has one color
    paths = [SideRoadPath(np.array([[x, 5.0] for x in np.linspace(4.0, 12.0, 5)]), 3.4),
             SideRoadPath(np.array([[x, x - 4.0] for x in np.linspace(4.0, 12.0, 7)]), 3.4, 0.5)]
    world, calls = RenderedWorld(), mock.Mock()
    with mock.patch.object(rl.cpu, "target_raylib"), mock.patch.object(rl.cpu, "triangles", calls.triangles), \
         mock.patch.object(rl, "draw_line_ex", calls.line):
      world._draw_side_roads(world.camera(self.RECT), paths, RENDERED)
    # then a line call per piece of each edge line
    self.assertEqual([call[0] for call in calls.mock_calls], ["triangles"] + ["line"] * (10 * 2))
    points, colors = calls.triangles.call_args.args[:2]
    self.assertEqual(points.shape, (10 * 3 * 6, 2))  # a piece: two shoulders and the road, 6 corners each

    # every road's shoulders, then every road
    def rgba(color: tuple, alpha: float) -> int:
      return color[0] | color[1] << 8 | color[2] << 16 | int(255 * alpha) << 24
    self.assertEqual(colors[::6].tolist(), [rgba(RENDERED.shoulder, 1.0)] * 8 + [rgba(RENDERED.shoulder, 0.5)] * 12 +
                                           [rgba(RENDERED.road, 1.0)] * 4 + [rgba(RENDERED.road, 0.5)] * 6)
    lines = [call.args[3] for call in calls.line.call_args_list]
    self.assertEqual([(c.r, c.g, c.b, c.a) for c in lines], [(*RENDERED.line, 204)] * 8 + [(*RENDERED.line, 102)] * 12)
    # each ribbon far to near: down the screen
    self.assertTrue(np.all(np.diff(points[:4 * 6].reshape(4, 6, 2)[:, :, 1].max(axis=1)) > 0))

  def test_nothing_in_view(self):
    world = RenderedWorld()
    with mock.patch.object(rl.cpu, "triangles") as triangles:
      world._draw_side_roads(world.camera(self.RECT), [SideRoadPath(np.array([[-9.0, 5.0], [-2.0, 5.0]]), 3.4)], RENDERED)
    triangles.assert_not_called()

  def test_posts_and_trees_clear_of_side_roads(self):
    roads = [SideRoadPath(np.array([[30.0, 0.0], [30.0, 40.0]]), 3.0), SideRoadPath(np.array([[60.0, 0.0], [60.0, -40.0]]), 3.0)]
    at = [(31.0, 20.0, 1.0), (36.0, 20.0, 1.0), (36.0, 20.0, 4.0), (60.0, -20.0, 1.0), (60.0, 20.0, 1.0)]
    with mock.patch.object(SideRoadPath, "covers", autospec=True, side_effect=SideRoadPath.covers) as covers:
      self.assertEqual(clear_of_side_roads(list("abcde"), at, roads), ["b", "e"])
    self.assertEqual(covers.call_count, len(roads))  # one look-up a road, not one an item
    self.assertEqual(clear_of_side_roads([], [], roads), [])


def arc(radius: float, length: float = 150.0, n: int = 40) -> np.ndarray:
  """A road curving right on a circle from (0, 0), heading along x."""
  a = np.linspace(0.0, length / radius, n)
  return np.stack([radius * np.sin(a), radius * (1 - np.cos(a))], axis=-1)


def turned(points: np.ndarray, deg: float) -> np.ndarray:
  c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
  return np.stack([points[:, 0] * c - points[:, 1] * s, points[:, 0] * s + points[:, 1] * c], axis=-1)


class TestMapRoadFit(unittest.TestCase):
  def test_path_crossing_uses_the_edge_it_exits(self):
    model = straight_model()
    model.path = np.array([[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [16.0, -5.9, 0.0], [20.0, 7.0, 0.0]], dtype=np.float32)
    crossing = path_leaves_road(model.path, model)
    assert crossing is not None
    self.assertAlmostEqual(crossing, 16.0 + 4.0 * 11.9 / 12.9, places=2)

  def test_lined_up_with_the_path(self):
    path = np.stack([np.linspace(0, 100, 30), np.zeros(30), np.zeros(30)], axis=-1)
    straight = np.array([[0.0, 0.0], [150.0, 0.0]])
    fixed = align_map_road(turned(straight, 6.0), path)   # GPS heading 6 degrees off
    assert fixed is not None
    np.testing.assert_allclose(fixed[-1], [150.0, 0.0], atol=1e-3)
    self.assertIsNone(align_map_road(turned(straight, np.degrees(MAP_MAX_TURN) + 5), path))  # leaving the mapped road
    self.assertIsNone(align_map_road(np.array([[0.0, 0.0], [10.0, 0.0]]), path))             # too short

  def test_y_by_distance_cut_where_it_turns_back(self):
    y, reach = map_road_y(arc(30.0), XS)
    self.assertLess(reach, 30.0 * np.sin(np.radians(60)) + 3)   # cut near 60 degrees round
    self.assertTrue(np.all(np.diff(y) >= 0))                     # carried on straight past there, no zigzag

  def test_cut_at_a_tight_bend(self):
    # straight for 40 m, then the corner of a junction (a 15 m radius): cut where the corner starts
    corner = np.vstack([[[0.0, 0.0], [40.0, 0.0]], arc(15.0, 30.0)[1:] + [40.0, 0.0]])
    _, reach = map_road_y(corner, XS)
    self.assertAlmostEqual(reach, 40.0, delta=MAP_BEND_STEP + 1)
    _, reach = map_road_y(arc(400.0), XS)   # a highway curve: in full
    self.assertGreater(reach, 140.0)
    for end in (54.9, 55.1):   # a straight road: to its own end, not the last whole MAP_BEND_STEP
      _, reach = map_road_y(np.array([[0.0, 0.0], [end, 0.0]]), XS)
      self.assertAlmostEqual(reach, end, places=3)

  def test_unsure_road_follows_the_map(self):
    straight = SceneModel(lane_lines=[], road_edges=[np.stack([XS, np.full_like(XS, -3.0)], -1), np.stack([XS, np.full_like(XS, 3.0)], -1)],
                          path=np.stack([XS, np.zeros_like(XS), np.zeros_like(XS)], -1))
    curve = MapRoad(arc(400.0), 6.8)
    far = int(np.searchsorted(XS, 100.0))
    for std, bends in ((0.8, False), (4.0, True)):
      sm = SceneSmoother()
      straight.edge_std = std
      for _ in range(60):
        out = sm.smooth(straight, 0.05, curve)
      center = (out.road_edges[0][:, 1] + out.road_edges[1][:, 1]) / 2
      with self.subTest(std=std):
        self.assertEqual(bool(center[far] > 5.0), bends)              # 400 m radius: about 12 m right at 100 m
        self.assertAlmostEqual(float(center[0]), 0.0, delta=0.5)       # near you it is the model's road
        np.testing.assert_allclose(out.path[:, 1], 0.0, atol=1e-3)     # the path stays the model's
        self.assertEqual(out.max_x, 150.0 if not bends else out.max_x)
    self.assertGreater(out.max_x, 100.0)                               # the map carries an unsure road on


class TestMapRoads(unittest.TestCase):
  def roads(self, msgs, v=10.0, frames=1):
    mr = map_roads_bp.MapRoads()
    queue = list(msgs)
    mr.poll = lambda: queue.pop(0) if queue else None
    out = []
    for i in range(frames):
      out = mr.update(v, 0.05, i * 0.05)
    return out

  def test_reads_shape(self):
    out = self.roads([message()])
    self.assertEqual(len(out), 1)
    assert out[0].shape is not None
    np.testing.assert_allclose(out[0].shape, [[0, 0], [20, 10]])
    self.assertAlmostEqual(out[0].width, 2 * map_roads_bp.LANE_W)

  def test_comes_closer_at_your_speed(self):
    out = self.roads([message()], v=10.0, frames=21)   # 1 s at 10 m/s after the message
    self.assertAlmostEqual(out[0].x, 30.0, delta=0.6)

  def test_correction_eased_out(self):
    mr = map_roads_bp.MapRoads()
    fix = message()   # the second fix puts the road 4 m nearer than dead reckoning
    fix.sideRoads[0].distance = 40.0 - 10.0 * 0.15 - 4.0
    queue = [message(), None, None, fix]
    mr.poll = lambda: queue.pop(0) if queue else None
    xs = [mr.update(10.0, 0.05, i * 0.05)[0].x for i in range(30)]
    self.assertAlmostEqual(xs[3], xs[2] - 0.5, delta=0.6)  # no jump at the new fix
    self.assertAlmostEqual(xs[-1], 40.0 - 10.0 * 0.05 * 29 - 4.0, delta=0.3)  # ...and settled onto it

  def test_turning_into_a_road(self):
    # a road leaving to the left, then a quarter circle left at 5 m/s from a radius before its junction: you come out
    # on it, its junction (the corner) a radius behind you, and it runs on ahead of you
    r = 10.0
    msg = message(shape=((0.0, 0.0), (0.0, -30.0)))
    msg.sideRoads[0].distance, msg.sideRoads[0].angleDeg = 2 * r - 0.5, -90.0   # sent after the first 0.5 m
    mr = map_roads_bp.MapRoads()
    queue = [msg]
    mr.poll = lambda: queue.pop(0) if queue else None
    for i in range(20):   # 1 s straight to the start of the turn, 10 m
      out = mr.update(10.0, 0.05, i * 0.05)
    frames = int(round(np.pi / 2 * r / 5.0 / 0.05))
    for _ in range(frames):
      out = mr.update(5.0, 0.05, 1.0, yaw_rate=-5.0 / r)   # the clock held: no message is stale
    sr = out[0]
    self.assertAlmostEqual(sr.turn, -np.pi / 2, delta=0.02)
    self.assertAlmostEqual(sr.x, 0.0, delta=0.3)    # along the road you left: level with you...
    self.assertAlmostEqual(sr.side, r, delta=0.3)   # ...a radius to the right of you, across it
    p = side_road_paths([sr], straight_model(), 150.0)[0].points
    np.testing.assert_allclose(p[0], [-r, 0.0], atol=0.4)
    np.testing.assert_allclose(p[-1], [30.0 - r, 0.0], atol=0.6)

  def test_a_fix_mid_turn_keeps_the_road_where_it_is_across(self):
    # turning into a road, you are off the line through its junction: a new fix moves it along its frame only
    r = 10.0
    msg = message(shape=((0.0, 0.0), (0.0, -30.0)))
    msg.sideRoads[0].distance, msg.sideRoads[0].angleDeg = 2 * r - 0.5, -90.0
    mr = map_roads_bp.MapRoads()
    queue = [msg]
    mr.poll = lambda: queue.pop(0) if queue else None
    for i in range(20):
      mr.update(10.0, 0.05, i * 0.05)
    out = []
    for _ in range(int(round(np.pi / 4 * r / 5.0 / 0.05))):   # half the quarter circle
      out = mr.update(5.0, 0.05, 1.0, yaw_rate=-5.0 / r)
    before = out[0]
    self.assertGreater(abs(before.side), 1.0)   # well off the line through the junction
    fix = message(shape=((0.0, 0.0), (0.0, -30.0)))
    fix.sideRoads[0].distance, fix.sideRoads[0].angleDeg = before.x, -90.0   # the same distance along
    queue.append(fix)
    after = mr.update(5.0, 0.05, 1.0, yaw_rate=-5.0 / r)[0]
    self.assertAlmostEqual(after.side, before.side, delta=0.3)   # one frame's movement, not a jump to 0
    self.assertAlmostEqual(after.x, before.x, delta=0.4)

  def test_frame_held_near_the_junction(self):
    # a road's frame takes your heading while it is LOCK_X or more ahead, and holds it nearer: turned 20 degrees since
    def msg(d):
      m = message()
      m.sideRoads[0].distance = d
      return m
    mr = map_roads_bp.MapRoads()
    queue = [msg(40.0), *[None] * 9, msg(map_roads_bp.LOCK_X - 5.0), *[None] * 9, msg(map_roads_bp.LOCK_X + 5.0)]
    mr.poll = lambda: queue.pop(0) if queue else None
    rate = np.radians(20.0) / 0.5
    out = [mr.update(10.0, 0.05, i * 0.05, yaw_rate=rate if 0 < i <= 10 else 0.0) for i in range(21)]
    self.assertAlmostEqual(np.degrees(out[10][0].turn), 20.0, delta=0.5)   # held
    self.assertAlmostEqual(np.degrees(out[20][0].turn), 0.0, delta=0.5)    # taken again, far off

  def test_not_matched_or_unreadable(self):
    self.assertEqual(self.roads([message(status="noRoad")]), [])
    bad = message(shape=())
    self.assertIsNone(self.roads([bad])[0].shape)
    self.assertEqual(self.roads(["not a message"]), [])   # logged, no roads, no exception

  def test_two_roads_at_one_junction_on_one_side(self):
    msg = message()
    roads = msg.init('sideRoads', 2)
    for r, (angle, rid) in zip(roads, ((45.0, 7), (90.0, 8)), strict=True):
      r.distance, r.angleDeg, r.lanes, r.id = 40.0, angle, 2, rid
    self.assertEqual(sorted(o.angle for o in self.roads([msg])), [45.0, 90.0])

  def test_road_ahead_moves_on(self):
    mr = map_roads_bp.MapRoads()
    queue = [message(ahead=((0.0, 0.0), (50.0, 0.0), (100.0, 10.0)))]
    mr.poll = lambda: queue.pop(0) if queue else None
    for i in range(21):   # 1 s at 10 m/s
      mr.update(10.0, 0.05, i * 0.05)
    road = mr.road
    assert road is not None
    np.testing.assert_allclose(road.points[0], [0.0, 0.0])
    np.testing.assert_allclose(road.points[1], [40.0, 0.0], atol=0.6)
    self.assertAlmostEqual(road.width, 2 * map_roads_bp.LANE_W)

  def test_stale(self):
    fading = self.roads([message()], frames=int(map_roads_bp.STALE_S / 0.05) + 3)
    self.assertLess(fading[0].alpha, 1.0)   # no messages: fading out, not gone at once
    out = self.roads([message()], frames=int((map_roads_bp.STALE_S + map_roads_bp.FADE_S) / 0.05) + 3)
    self.assertEqual(out, [])

  def test_off_the_road(self):
    # a 2-lane two-way road, 3.4 m to its edge: a fix 3.4 + OFF_ROAD_M off hides the map's roads, and it takes one
    # back within 3.4 + ON_ROAD_M to bring them back
    mr = map_roads_bp.MapRoads()
    far, mid, near = (3.4 + map_roads_bp.OFF_ROAD_M + 1, 3.4 + (map_roads_bp.OFF_ROAD_M + map_roads_bp.ON_ROAD_M) / 2,
                      3.4 + map_roads_bp.ON_ROAD_M - 1)
    queue = [message(offset=mid), *[None] * 9, message(offset=far), *[None] * 9, message(offset=mid), *[None] * 9,
             message(offset=near)]
    mr.poll = lambda: queue.pop(0) if queue else None
    seen = [(bool(mr.update(10.0, 0.05, i * 0.05)), mr.road is not None) for i in range(40)]
    self.assertEqual(seen[9], (True, True))     # within OFF_ROAD_M: drawn
    self.assertEqual(seen[19], (False, False))  # past it: faded out, and no road ahead from the map
    self.assertEqual(seen[29], (False, False))  # back inside OFF_ROAD_M but not ON_ROAD_M: still hidden
    self.assertEqual(seen[39], (True, True))    # within ON_ROAD_M: drawn again

  def test_a_roundabout_s_road_is_another_road(self):
    # the same road (id, side) drawn from where your road meets a roundabout, then from its own junction once you are
    # on the ring: one fades out as the other fades in, rather than one road sliding between the two
    mr = map_roads_bp.MapRoads()
    queue = [message(roundabout=True), *[None] * 9, message()]
    mr.poll = lambda: queue.pop(0) if queue else None
    out = [mr.update(10.0, 0.05, i * 0.05) for i in range(12)]
    self.assertEqual([r.at_road_end for r in out[9]], [True])
    self.assertEqual(sorted(r.at_road_end for r in out[11]), [False, True])

  def test_fades_in_and_out(self):
    mr = map_roads_bp.MapRoads()
    empty = message()
    empty.init('sideRoads', 0)
    queue = [message(), *[None] * 9, empty]   # the road, then a message without it
    mr.poll = lambda: queue.pop(0) if queue else None
    alphas = [(o[0].alpha if (o := mr.update(10.0, 0.05, i * 0.05)) else 0.0) for i in range(30)]
    self.assertAlmostEqual(alphas[0], 0.05 / map_roads_bp.FADE_S)   # comes in...
    self.assertEqual(alphas[9], 1.0)
    self.assertTrue(0.0 < alphas[11] < 1.0)                          # ...and goes out over FADE_S, still moving on
    self.assertEqual(alphas[-1], 0.0)


class TestMapStatus(unittest.TestCase):
  """Why nothing from the map is drawn, shown once it has lasted STATUS_DELAY_S."""

  def status_after(self, msgs, seconds: float, maps: bool = True, every: int = 10) -> str | None:
    mr = map_roads_bp.MapRoads()
    queue = list(msgs)
    i = [0]

    def poll():   # a message every `every` frames (2 Hz at 20 fps), the last one repeated
      i[0] += 1
      if not queue or (i[0] - 1) % every:
        return None
      return queue.pop(0) if len(queue) > 1 else queue[0]
    mr.poll = poll
    with mock.patch.object(map_roads_bp, "maps_downloaded", return_value=maps):
      for f in range(int(round(seconds / 0.05))):
        mr.update(10.0, 0.05, f * 0.05)
    return mr.status

  def test_nothing_while_matched(self):
    self.assertIsNone(self.status_after([message()], 10.0))

  def test_each_reason_the_daemon_sends(self):
    for status, text in map_roads_bp.STATUS_TEXT.items():
      with self.subTest(status=status):
        self.assertEqual(self.status_after([message(status=status)], 10.0), text)

  def test_not_before_it_has_lasted(self):
    self.assertIsNone(self.status_after([message(status="noFix")], map_roads_bp.STATUS_DELAY_S - 0.5))

  def test_no_messages_without_downloaded_maps(self):
    self.assertEqual(self.status_after([], 10.0, maps=False), map_roads_bp.NO_MAPS)

  def test_no_messages_with_maps_downloaded(self):
    self.assertEqual(self.status_after([], 10.0, maps=True), map_roads_bp.NOT_RUNNING)

  def test_off_the_mapped_road(self):
    self.assertEqual(self.status_after([message(offset=30.0)], 10.0), map_roads_bp.OFF_ROAD)


if __name__ == "__main__":
  unittest.main()
