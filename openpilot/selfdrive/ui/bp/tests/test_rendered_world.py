import unittest
from unittest import mock

import numpy as np
import raylib_nb as rl

from openpilot.selfdrive.ui.bp.onroad.rendered_world import (
  PATH_END_STEPS, SURE_STD, UNSURE_REACH, UNSURE_STD, end_fade, road_reach,
  forward_path, path_leaves_road, round_far_end,
  CAM_HEIGHT, FOG_MAX, NEAR_X, XS, ChaseCamera, MapRoad, RenderedWorld, SceneModel, SceneSmoother, dashed_lines,
  edge_bounds, fog_t, lane_center, repeating, road_bounds,
)
import itertools


def straight(offset: float, n: int = 33, length: float = 192.0) -> np.ndarray:
  x = np.linspace(0.0, length, n, dtype=np.float32)
  return np.stack([x, np.full(n, offset, dtype=np.float32)], axis=-1)


def right_turn(radius: float = 10.0, n: int = 33) -> np.ndarray:
  """A path turning right on a circle until it heads back toward you (170 degrees): x, y, z."""
  a = np.linspace(0.0, np.radians(170.0), n, dtype=np.float32)
  return np.stack([radius * np.sin(a), radius * (1.0 - np.cos(a)), np.zeros(n, dtype=np.float32)], axis=-1)


def three_lane_model() -> SceneModel:
  """You in the middle lane of three 3.6 m lanes; the road edges 0.6 m past the outer lines."""
  return SceneModel(lane_lines=[straight(-5.4), straight(-1.8), straight(1.8), straight(5.4)],
                    lane_line_probs=np.array([0.9, 0.95, 0.95, 0.9], dtype=np.float32),
                    road_edges=[straight(-6.0), straight(6.0)])


class TestChaseCamera(unittest.TestCase):
  def setUp(self):
    self.cam = ChaseCamera(0.0, 0.0, 2160.0, 1080.0)

  def test_center_of_the_road_is_the_center_of_the_view(self):
    for x in (0.0, 20.0, 150.0):
      self.assertAlmostEqual(float(self.cam.project(x, 0.0)[0]), 1080.0, places=3)

  def test_the_road_rises_toward_the_horizon_with_distance(self):
    ys = self.cam.project(np.array([0.0, 10.0, 50.0, 200.0]), 0.0)[:, 1]
    self.assertTrue(np.all(np.diff(ys) < 0))
    self.assertTrue(np.all(ys > self.cam.horizon_y))

  def test_a_point_at_camera_height_sits_on_the_horizon(self):
    self.assertAlmostEqual(float(self.cam.project(40.0, 0.0, CAM_HEIGHT)[1]), self.cam.horizon_y, places=3)

  def test_right_is_right_on_screen(self):
    self.assertGreater(float(self.cam.project(20.0, 2.0)[0]), float(self.cam.project(20.0, -2.0)[0]))

  def test_the_near_road_reaches_the_bottom_of_the_view(self):
    self.assertGreater(self.cam.y_fraction(NEAR_X), 1.0)


class TestLeadAnchor(unittest.TestCase):
  def test_anchor_is_where_the_lead_meets_the_road(self):
    world, rect = RenderedWorld(), rl.Rectangle(0, 0, 2160, 1080)
    cam = world.camera(rect)
    ax, ay = world.lead_anchor(rect, 30.0, 0.5)
    px, py = cam.project(30.0, 0.5, 0.0)
    self.assertAlmostEqual(ax, float(px), places=3)
    self.assertAlmostEqual(ay, float(py), places=3)

  def test_a_closer_lead_hangs_lower(self):
    world, rect = RenderedWorld(), rl.Rectangle(0, 0, 2160, 1080)
    self.assertGreater(world.lead_anchor(rect, 15.0, 0.0)[1], world.lead_anchor(rect, 60.0, 0.0)[1])

  def test_the_car_box_holds_the_anchor_and_shrinks_with_distance(self):
    world, rect = RenderedWorld(), rl.Rectangle(0.0, 0.0, 2160.0, 1080.0)
    near, far = world.lead_box(rect, 20.0, 0.0), world.lead_box(rect, 80.0, 0.0)
    assert near is not None and far is not None  # both on the drawn road
    ax, ay = world.lead_anchor(rect, 20.0, 0.0)
    self.assertTrue(near.left < ax < near.right and near.top < ay <= near.bottom + 1.0)
    self.assertGreater(near.right - near.left, far.right - far.left)
    self.assertGreater(near.bottom - near.top, far.bottom - far.top)


class TestLeadBox(unittest.TestCase):
  def test_only_drawn_leads_have_a_box(self):
    world, rect = RenderedWorld(), rl.Rectangle(0, 0, 2160, 1080)
    self.assertIsNone(world.lead_box(rect, 3.0, 0.0))
    self.assertIsNone(world.lead_box(rect, 255.0, 0.0))
    close, far = world.lead_box(rect, 9.0, 0.0), world.lead_box(rect, 90.0, 0.0)
    assert close is not None and far is not None
    self.assertGreater(close.right - close.left, far.right - far.left)

  def test_off_center_box_uses_the_drawn_roof(self):
    world, rect = RenderedWorld(), rl.Rectangle(0, 0, 2160, 1080)
    cam = world.camera(rect)
    for y in (-4.0, 4.0):
      with self.subTest(y=y):
        box = world.lead_box(rect, 15.0, y)
        assert box is not None
        roof = cam.project(18.0, y, 1.48)
        self.assertAlmostEqual(box.top, roof[1])


class TestRoad(unittest.TestCase):
  def test_bounds_follow_the_road_edges(self):
    bounds = road_bounds(three_lane_model(), np.array([0.0, 50.0], dtype=np.float32))
    assert bounds is not None
    left, right = bounds
    np.testing.assert_allclose(left, [-6.0, -6.0])
    np.testing.assert_allclose(right, [6.0, 6.0])

  def test_bounds_widen_to_hold_a_line_past_the_edge(self):
    model = three_lane_model()
    model.road_edges = [straight(-3.0), straight(6.0)]
    bounds = road_bounds(model, np.array([10.0], dtype=np.float32))
    assert bounds is not None
    left, _ = bounds
    self.assertLessEqual(float(left[0]), -5.4 - 0.3 + 1e-5)

  def test_no_road_without_edges(self):
    model = three_lane_model()
    model.road_edges = []
    self.assertIsNone(road_bounds(model, np.array([10.0], dtype=np.float32)))

  def test_lines_between_lanes_are_dashed_and_the_outer_lines_solid(self):
    self.assertEqual(dashed_lines(three_lane_model()), [False, True, True, False])

  def test_a_single_lane_road_has_no_dashes(self):
    model = SceneModel(lane_lines=[straight(-5.4), straight(-1.8), straight(1.8), straight(5.4)],
                       lane_line_probs=np.array([0.1, 0.95, 0.95, 0.1], dtype=np.float32),
                       road_edges=[straight(-2.4), straight(2.4)])
    self.assertEqual(dashed_lines(model)[1:3], [False, False])

  def test_fog_is_clear_near_and_capped_far(self):
    self.assertEqual(float(fog_t(5.0)), 0.0)
    self.assertAlmostEqual(float(fog_t(1000.0)), FOG_MAX, places=5)


class TestRoadEndFade(unittest.TestCase):
  def test_shoulders_and_solid_lanes_share_the_pavement_fade(self):
    scene = RenderedWorld()
    scene._end_x = 40.0
    cam = ChaseCamera(0.0, 0.0, 2160.0, 1080.0)
    rect = rl.Rectangle(0, 0, 2160, 1080)
    model = three_lane_model()
    xs = np.array([NEAR_X, 20.0, 40.0], dtype=np.float32)

    with mock.patch.object(scene, "_fog_gradient") as fog, mock.patch.object(scene, "_quad"), mock.patch.object(scene, "_quads"), \
         mock.patch("openpilot.selfdrive.ui.bp.onroad.rendered_world.draw_polygon"), mock.patch.object(rl, "draw_rectangle_rec"):
      scene._draw_grass(rect, cam, xs, edge_bounds(model, xs))
      scene._draw_lane_lines(rect, cam, model, xs, 40.0, False)

    # The grass plane keeps its normal fog. Both shoulders and all four lines follow the road end.
    ends = [call.args[5] if len(call.args) > 5 else None for call in fog.call_args_list]
    self.assertEqual(ends, [None] + [40.0] * 6)

  def test_dashes_near_the_end_fade(self):
    scene = RenderedWorld()
    cam = ChaseCamera(0.0, 0.0, 2160.0, 1080.0)
    rect = rl.Rectangle(0, 0, 2160, 1080)
    model = three_lane_model()
    xs = np.array([NEAR_X, 20.0, 36.0], dtype=np.float32)

    def dash_alphas(end_x):
      scene._end_x = end_x
      with mock.patch.object(scene, "_quads") as quads, mock.patch("openpilot.selfdrive.ui.bp.onroad.rendered_world.draw_polygon"):
        scene._draw_lane_lines(rect, cam, model, xs, 36.0, True)
      return [int(c) >> 24 for call in quads.call_args_list for c in call.args[1]]   # each dash's alpha

    normal = dash_alphas(None)
    shortened = dash_alphas(36.0)
    self.assertGreater(len(normal), 2)
    self.assertEqual(len(shortened), len(normal))
    self.assertEqual(shortened[0], normal[0])
    self.assertLess(shortened[-1], normal[-1])


def shifted(model: SceneModel, dy: float, right_edge: float | None = None, probs=None) -> SceneModel:
  """The same road moved dy to your right (you moved left), optionally with the right edge at another offset."""
  def move(ln: np.ndarray) -> np.ndarray:
    return ln + np.array([0.0, dy], dtype=np.float32)
  edges = [move(e) for e in model.road_edges]
  if right_edge is not None:
    edges[1] = straight(right_edge + dy)
  return SceneModel(lane_lines=[move(ln) for ln in model.lane_lines],
                    lane_line_probs=model.lane_line_probs if probs is None else np.array(probs, dtype=np.float32),
                    road_edges=edges)


def step(smoother: SceneSmoother, model: SceneModel) -> SceneModel:
  return smoother.smooth(model, 0.05)  # one 20 Hz frame


def edges_of(model: SceneModel) -> tuple[np.ndarray, np.ndarray]:
  bounds = edge_bounds(model, XS)
  assert bounds is not None
  return bounds


def frame_moves(values: list[float]) -> float:
  return max(abs(b - a) for a, b in itertools.pairwise(values[10:]))


class TestSceneSmoother(unittest.TestCase):
  def test_a_width_change_eases_in(self):
    smoother, model = SceneSmoother(), three_lane_model()
    step(smoother, model)
    _, right = edges_of(step(smoother, shifted(model, 0.0, right_edge=8.0)))  # the right edge jumps 2 m out
    self.assertLess(float(right[5]), 6.2)
    for _ in range(120):  # 6 s
      _, right = edges_of(step(smoother, shifted(model, 0.0, right_edge=8.0)))
    self.assertAlmostEqual(float(right[5]), 8.0, places=2)

  def test_an_edge_that_flickers_barely_moves_the_road(self):
    smoother, model = SceneSmoother(), three_lane_model()
    rights = [float(edges_of(step(smoother, shifted(model, 0.0, right_edge=8.0 if i % 2 else 6.0)))[1][5])
              for i in range(40)]
    self.assertLess(frame_moves(rights), 0.15)

  def test_an_outer_line_that_comes_and_goes_barely_moves_the_road(self):
    # the right edge sits inside the outer right line; the road widens to hold that line only while it is seen
    smoother, model = SceneSmoother(), three_lane_model()
    rights = []
    for i in range(40):
      probs = [0.9, 0.95, 0.95, 0.9 if i % 2 else 0.1]
      rights.append(float(edges_of(step(smoother, shifted(model, 0.0, right_edge=3.0, probs=probs)))[1][5]))
    self.assertLess(frame_moves(rights), 0.25)

  def test_a_line_that_wobbles_is_steadied(self):
    smoother, model = SceneSmoother(), three_lane_model()
    ys = []
    for i in range(40):
      wobbly = shifted(model, 0.0)
      wobbly.lane_lines[2] = straight(1.8 + (0.2 if i % 2 else -0.2))
      ys.append(float(step(smoother, wobbly).lane_lines[2][5, 1]))
    self.assertLess(frame_moves(ys), 0.1)

  def test_a_line_fades_out_instead_of_popping(self):
    smoother, model = SceneSmoother(), three_lane_model()
    step(smoother, model)
    out = step(smoother, shifted(model, 0.0, probs=[0.9, 0.95, 0.95, 0.0]))  # the outer right line is lost
    self.assertGreater(float(out.lane_line_probs[3]), 0.75)
    for _ in range(60):  # 3 s
      out = step(smoother, shifted(model, 0.0, probs=[0.9, 0.95, 0.95, 0.0]))
    self.assertLess(float(out.lane_line_probs[3]), 0.05)

  def test_moving_across_the_road_does_not_lag(self):
    smoother, model = SceneSmoother(), three_lane_model()
    step(smoother, model)
    for i in range(1, 41):  # drift 2 m left over 2 s, as in a lane change
      out = step(smoother, shifted(model, 0.05 * i))
    left, right = edges_of(out)
    self.assertAlmostEqual(float(left[5]), -6.0 + 2.0, delta=0.2)
    self.assertAlmostEqual(float(right[5]), 6.0 + 2.0, delta=0.2)
    self.assertAlmostEqual(float(out.lane_lines[1][5, 1]), -1.8 + 2.0, delta=0.2)

  def test_a_lane_handover_starts_over(self):
    smoother, model = SceneSmoother(), three_lane_model()
    step(smoother, model)
    # the model now calls the lane to your left yours: lines move 3.6 m right, and the right edge is new
    _, right = edges_of(step(smoother, shifted(model, 3.6, right_edge=6.0)))
    self.assertAlmostEqual(float(right[5]), 6.0 + 3.6, places=4)

  def test_the_path_is_steadied_with_the_lines(self):
    smoother, model = SceneSmoother(), three_lane_model()
    ys = []
    for i in range(40):
      model.path = np.column_stack([straight(0.15 if i % 2 else -0.15), np.zeros(33, dtype=np.float32)])
      ys.append(float(step(smoother, model).path[5, 1]))
    self.assertLess(frame_moves(ys), 0.1)

  def test_no_edges_no_road(self):
    model = three_lane_model()
    model.road_edges = []
    self.assertIsNone(edge_bounds(SceneSmoother().smooth(model, 0.05), XS))

  def test_clear_lane_survives_one_uncertain_road_edge(self):
    model = three_lane_model()
    model.lane_line_probs[:] = [0.0, 0.985, 0.971, 0.0]
    model.edge_std = 50.83
    model.has_both_edge_stds = True
    drawn = SceneSmoother().smooth(model, 0.05, map_enabled=False)
    self.assertEqual(drawn.max_x, 150.0)
    left, right = drawn.road_edges
    np.testing.assert_allclose(left[:, 1], -6.0)
    np.testing.assert_allclose(right[:, 1], 6.0)

    self.assertEqual(SceneSmoother().smooth(model, 0.05).max_x, 150.0)
    model.lane_line_probs[2] = 0.2
    self.assertEqual(SceneSmoother().smooth(model, 0.05).max_x, UNSURE_REACH)

  def test_extending_the_road_preserves_the_lane_markings_and_shoulder_positions(self):
    model = three_lane_model()
    model.road_edges = [straight(-9.0), straight(9.0)]  # another lane beyond each outer line
    model.edge_std = 50.83
    model.has_both_edge_stds = True
    for maps in (False, True):
      with self.subTest(maps=maps):
        drawn = SceneSmoother().smooth(model, 0.05, map_enabled=maps)
        self.assertEqual(drawn.max_x, 150.0)
        self.assertEqual(dashed_lines(drawn), [True, True, True, True])
        np.testing.assert_allclose(drawn.road_edges[0][:, 1], -9.0)
        np.testing.assert_allclose(drawn.road_edges[1][:, 1], 9.0)

  def test_a_short_map_road_keeps_its_own_reach_until_maps_are_turned_off(self):
    model = three_lane_model()
    model.path = straight(0.0)
    model.edge_std = 4.0
    model.has_both_edge_stds = True
    road = MapRoad(np.array([[0.0, 0.0], [40.0, 0.0], [60.0, 2.0]]), 9.0)
    smoother = SceneSmoother()
    for _ in range(100):
      drawn = smoother.smooth(model, 0.05, road)
      self.assertLessEqual(drawn.max_x, 60.0)  # even while the map fades in
    self.assertAlmostEqual(drawn.max_x, 60.0, delta=0.1)
    self.assertAlmostEqual(smoother.smooth(model, 0.05, road, map_enabled=False).max_x, 150.0)

  def test_lane_support_is_limited_to_the_visible_road(self):
    model = three_lane_model()
    model.edge_std = 4.0
    model.has_both_edge_stds = True
    model.lane_lines[2][-1, 1] = 5.0  # a split beyond the visible road
    self.assertEqual(SceneSmoother().smooth(model, 0.05).max_x, 150.0)
    model.lane_lines[2] = straight(1.8, length=20.0)
    self.assertEqual(SceneSmoother().smooth(model, 0.05).max_x, UNSURE_REACH)
    model.lane_lines[2] = straight(-2.0)
    self.assertEqual(SceneSmoother().smooth(model, 0.05).max_x, UNSURE_REACH)

  def test_a_lane_split_eases_the_road_back_instead_of_flashing(self):
    model = three_lane_model()
    model.edge_std = 4.0
    model.has_both_edge_stds = True
    smoother = SceneSmoother()
    self.assertEqual(smoother.smooth(model, 0.05).max_x, 150.0)
    model.lane_lines[2] = straight(3.3)
    self.assertGreater(smoother.smooth(model, 0.05).max_x, 125.0)
    for _ in range(100):
      drawn = smoother.smooth(model, 0.05)
    self.assertAlmostEqual(drawn.max_x, UNSURE_REACH, delta=1.0)

  def test_unreliable_model_edges_shorten_the_road_with_maps_off(self):
    model = three_lane_model()
    model.edge_std = 4.0
    drawn = SceneSmoother().smooth(model, 0.05, map_enabled=False)
    self.assertAlmostEqual(drawn.max_x, UNSURE_REACH)


class TestPath(unittest.TestCase):
  def setUp(self):
    self.cam = ChaseCamera(0.0, 0.0, 2160.0, 1080.0)
    self.model = three_lane_model()
    self.model.path = np.column_stack([straight(0.0), np.zeros(33, dtype=np.float32)])
    self.model.path_max_x = 100.0

  def test_the_path_runs_from_the_bottom_of_the_view_and_keeps_the_model_points(self):
    ribbon = RenderedWorld.path_ribbon(self.cam, self.model, 150.0, None, 0.9)
    assert ribbon is not None
    left = ribbon[:len(ribbon) // 2]
    self.assertAlmostEqual(float(left[0][1]), float(self.cam.project(NEAR_X, -0.9)[1]), places=3)
    self.assertAlmostEqual(float(left[-1][1]), float(self.cam.project(100.0, -0.9)[1]), places=3)
    inside = int(np.sum((self.model.path[:, 0] > NEAR_X) & (self.model.path[:, 0] < 100.0)))
    self.assertEqual(len(left), inside + 2 + PATH_END_STEPS)  # and the rounded end's corner points

  def test_each_drawn_point_has_its_distance(self):
    at = RenderedWorld.path_ribbon_at(self.cam, self.model, 150.0, None, 0.9)
    assert at is not None
    ribbon, xs = at
    self.assertEqual(len(xs), len(ribbon) // 2)          # one per left-edge point, the rounded end's included
    self.assertAlmostEqual(float(xs[0]), NEAR_X)         # the path starts ahead of you, not at the model's first point
    self.assertAlmostEqual(float(xs[-1]), 100.0)
    self.assertTrue(np.all(np.diff(xs) >= 0.0))

  def test_the_path_stops_short_of_the_lead_car(self):
    ribbon = RenderedWorld.path_ribbon(self.cam, self.model, 150.0, 30.0, 0.9)
    assert ribbon is not None
    self.assertAlmostEqual(float(ribbon[len(ribbon) // 2 - 1][1]), float(self.cam.project(29.0, -0.9)[1]), places=3)

  def test_no_path_under_a_lead_at_your_bumper(self):
    self.assertIsNone(RenderedWorld.path_ribbon(self.cam, self.model, 150.0, 2.0, 0.9))

  def test_a_sharp_turn_ends_the_path_where_it_swings_sideways(self):
    self.model.path = right_turn()
    ribbon = RenderedWorld.path_ribbon(self.cam, self.model, 150.0, None, 0.9)
    assert ribbon is not None
    last = forward_path(self.model.path)[-1]
    self.assertLess(float(last[0]), 10.0)  # the 10 m radius turn: past about 75 degrees at under 10 m ahead
    self.assertGreater(float(last[0]), 8.0)
    # nothing of it is drawn farther ahead than that (its outer side reaches half its width beyond)
    self.assertGreaterEqual(float(ribbon[:, 1].min()), float(self.cam.project(float(last[0]) + 0.9, 0.0)[1]) - 1e-3)

  def test_the_path_keeps_its_width_in_a_curve(self):
    x = np.linspace(0.0, 60.0, 33, dtype=np.float32)
    self.model.path = np.column_stack([x, x, np.zeros(33, dtype=np.float32)])  # heading 45 degrees right
    ribbon = RenderedWorld.path_ribbon(self.cam, self.model, 150.0, None, 0.9)
    assert ribbon is not None
    left = ribbon[:len(ribbon) // 2]
    px = float(x[x > NEAR_X][0])  # the first model point past NEAR_X
    py = px
    across = 0.9 / np.sqrt(2.0)  # 0.9 m at right angles to the path, not 0.9 m sideways
    np.testing.assert_allclose(left[1], self.cam.project(px + across, py - across), atol=1e-3)

  def test_a_straight_path_is_unchanged_by_the_turn_rule(self):
    np.testing.assert_array_equal(forward_path(self.model.path), self.model.path)

  def test_the_path_ends_at_the_drawn_road_edge(self):
    x = np.linspace(0.0, 192.0, 33, dtype=np.float32)
    bend = np.where(x > 40.0, (x - 40.0) ** 2 / 200.0, 0.0).astype(np.float32)
    self.model.road_edges = [np.stack([x, bend - 6.0], -1), np.stack([x, bend + 6.0], -1)]
    crossing = path_leaves_road(self.model.path, self.model)
    assert crossing is not None
    self.assertGreater(crossing, 70.0)
    self.assertLess(crossing, 85.0)
    drawn = RenderedWorld.path_ribbon_at(self.cam, self.model, 150.0, None, 0.9)
    assert drawn is not None
    self.assertAlmostEqual(float(drawn[1][-1]), crossing, places=4)

  def test_a_lead_is_drawn_between_the_near_edge_and_the_road_s_end(self):
    self.assertEqual([RenderedWorld.lead_drawn(d) for d in (3.0, NEAR_X + 2.0, 60.0, 250.0, 260.0)],
                     [False, True, True, True, False])

  def test_the_path_ends_where_it_leaves_the_road(self):
    # the map carries the road round a right bend past 40 m; the model's path runs on straight
    x = np.linspace(0.0, 192.0, 33, dtype=np.float32)
    bend = np.where(x > 40.0, (x - 40.0) ** 2 / 200.0, 0.0).astype(np.float32)
    self.model.road_edges = [np.stack([x, bend - 6.0], -1), np.stack([x, bend + 6.0], -1)]
    leave = path_leaves_road(self.model.path, self.model)
    assert leave is not None
    self.assertGreater(leave, 70.0)   # past 40 + sqrt(6 * 200) = 75 m the straight path is off the road
    self.assertLess(leave, 85.0)
    ribbon = RenderedWorld.path_ribbon(self.cam, self.model, 150.0, None, 0.9)
    assert ribbon is not None
    self.assertGreaterEqual(float(ribbon[:, 1].min()), float(self.cam.project(leave + 0.9, 0.0)[1]) - 1e-3)
    self.assertIsNone(path_leaves_road(self.model.path, three_lane_model()))   # on a straight road it stays on

  def test_the_path_is_cut_at_the_crossing_between_samples(self):
    # the road's right edge steps in from 6 m to 0 between 10 and 16 m: the path at y=0.5 crosses it at 15 m,
    # though its samples are 5 m apart
    self.model.path = np.array([[0.0, 0.5, 0.0], [5.0, 0.5, 0.0], [10.0, 0.5, 0.0], [20.0, 0.5, 0.0]], dtype=np.float32)
    x = np.array([0.0, 10.0, 16.0, 200.0], dtype=np.float32)
    self.model.road_edges = [np.stack([x, np.full(4, -6.0, np.float32)], -1), np.stack([x, np.array([6.0, 6.0, 0.0, 0.0], np.float32)], -1)]
    leave = path_leaves_road(self.model.path, self.model)
    assert leave is not None
    self.assertAlmostEqual(leave, 15.0, delta=0.6)   # not 20 m, the first sample off the road

  def test_the_crossing_is_on_the_edge_crossed(self):
    # edges at -3 and +3 m; the path swings from 0.1 m inside the left edge at 16 m to 1 m past the right at 20 m: it
    # leaves over the right edge at 19.42 m, not where the left edge's distance would put it (16.4 m)
    self.model.path = np.array([[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [16.0, -2.9, 0.0], [20.0, 4.0, 0.0]], dtype=np.float32)
    self.model.road_edges = [straight(-3.0, n=2), straight(3.0, n=2)]   # no edge point between the two samples
    leave = path_leaves_road(self.model.path, self.model)
    assert leave is not None
    self.assertAlmostEqual(leave, 16.0 + 4.0 * 5.9 / 6.9, places=2)


class TestForwardPath(unittest.TestCase):
  def test_the_path_ends_before_it_turns_back(self):
    p = forward_path(right_turn())
    self.assertTrue(np.all(np.diff(p[:, 0]) > 0))
    heading = np.degrees(np.arctan2(np.diff(p[:, 1]), np.diff(p[:, 0])))
    self.assertLessEqual(float(np.abs(heading).max()), 75.0)

  def test_the_road_is_centered_on_the_turn_without_zigzags(self):
    # no lane lines are seen in the turn, so your lane's center is the path
    center = lane_center([None] * 4, np.zeros(4, dtype=np.float32), right_turn(), XS)
    self.assertTrue(np.all(np.diff(center) >= 0))  # a right turn: it only moves right, then holds
    # ...where the path heads past 75 degrees (7.4 m right), not at the turn's far end (19.7 m right, coming back)
    self.assertLess(float(center[-1]), 8.0)

  def test_unseen_lines_center_the_road_between_its_edges_not_on_the_path(self):
    bounds = (np.full_like(XS, -6.0), np.full_like(XS, 6.0))
    center = lane_center([None] * 4, np.zeros(4, dtype=np.float32), right_turn(), XS, bounds)
    np.testing.assert_allclose(center, 0.0)

  def test_a_turn_does_not_bend_the_road_edges(self):
    # lines unseen, the road edges straight; the path swings through a sharp right turn and back, frame by frame
    smoother, model = SceneSmoother(), three_lane_model()
    model.lane_line_probs = np.zeros(4, dtype=np.float32)
    worst = 0.0
    for i in range(40):
      model.path = right_turn(radius=20.0 + 5.0 * (i % 2))  # under a lane handover's jump at 10 m ahead
      left, right = edges_of(step(smoother, model))
      worst = max(worst, float(np.abs(left + 6.0).max()), float(np.abs(right - 6.0).max()))
    self.assertLess(worst, 0.05)

  def test_stopped_the_path_is_kept(self):
    stopped = np.zeros((33, 3), dtype=np.float32)
    self.assertEqual(forward_path(stopped).shape[0], 2)


class TestRoundedPathEnd(unittest.TestCase):
  # a straight strip 100 px wide on screen, bottom (near) to top (far)
  LEFT = np.array([[950.0, 1000.0], [950.0, 700.0], [950.0, 400.0]], dtype=np.float32)
  RIGHT = np.array([[1050.0, 1000.0], [1050.0, 700.0], [1050.0, 400.0]], dtype=np.float32)

  def test_the_end_stays_where_it_was_and_its_corners_come_in(self):
    left, right = round_far_end(self.LEFT, self.RIGHT, frac=0.5, steps=4)
    self.assertEqual(len(left), len(right))
    self.assertAlmostEqual(float(left[-1][1]), 400.0, places=3)
    self.assertAlmostEqual(float(right[-1][1]), 400.0, places=3)
    self.assertAlmostEqual(float(left[-1][0]), 975.0, places=3)   # in by the radius, 0.5 of the 50 px half-width
    self.assertAlmostEqual(float(right[-1][0]), 1025.0, places=3)
    self.assertTrue(np.all(np.diff(left[:, 1]) < 0))  # still runs near to far: no fold
    np.testing.assert_allclose(left[:2], self.LEFT[:2])  # the rest of the strip is untouched

  def test_a_short_last_segment_keeps_the_corner_inside_it(self):
    left = self.LEFT.copy()
    right = self.RIGHT.copy()
    left[-1, 1] = right[-1, 1] = 690.0  # last segment only 10 px long
    out_l, _ = round_far_end(left, right, frac=0.5, steps=4)
    corner_start = out_l[-5]  # the first of the corner's 5 points
    self.assertTrue(690.0 < float(corner_start[1]) < 700.0)  # starts within the 10 px segment, not behind it
    self.assertAlmostEqual(float(out_l[-1][0]), 959.0, places=3)  # radius held to 0.9 of the segment

  def test_nothing_to_round_on_a_single_pair(self):
    left, _right = round_far_end(self.LEFT[:1], self.RIGHT[:1])
    np.testing.assert_array_equal(left, self.LEFT[:1])


class TestMotion(unittest.TestCase):
  def test_marks_slide_toward_you_as_you_drive(self):
    before = repeating(0.0, 15.0, 3.0, -50.0, 150.0)  # far enough behind that no mark leaves between the two
    after = repeating(2.0, 15.0, 3.0, -50.0, 150.0)
    np.testing.assert_allclose(after[:len(before)] - before[:len(after)], -2.0, atol=1e-4)

  def test_marks_cover_the_view_at_any_phase(self):
    for phase in np.linspace(0.0, 60.0, 37):
      xs = repeating(float(phase), 15.0, 3.0, NEAR_X, 150.0)
      self.assertGreaterEqual(float(xs[0]), NEAR_X)
      self.assertLess(float(xs[0]), NEAR_X + 15.0)
      self.assertTrue(np.allclose(np.diff(xs), 15.0))

  def test_road_motion_off_holds_the_marks_still(self):
    world = RenderedWorld()
    world.advance(30.0, 0.05, motion=False)
    self.assertEqual(world._phase, 0.0)
    world.advance(30.0, 0.05, motion=True)
    self.assertAlmostEqual(world._phase, 1.5)

  def test_reversing_does_not_run_the_road_backward(self):
    world = RenderedWorld()
    world.advance(-3.0, 0.05, motion=True)
    self.assertEqual(world._phase, 0.0)



class TestRoadReach(unittest.TestCase):
  def test_reach_follows_edge_confidence(self):
    self.assertEqual(road_reach(0.0), 150.0)
    self.assertEqual(road_reach(SURE_STD), 150.0)                       # lane lines seen: typically 0.8 m
    self.assertEqual(road_reach(UNSURE_STD), UNSURE_REACH)               # unsure: a short stretch in front of you
    self.assertEqual(road_reach(10.0), UNSURE_REACH)
    self.assertAlmostEqual(road_reach((SURE_STD + UNSURE_STD) / 2), (150.0 + UNSURE_REACH) / 2)
    self.assertEqual(road_reach(0.0, max_x=80.0), 80.0)

  def test_end_fade(self):
    self.assertEqual(end_fade(100.0, None), 1.0)
    np.testing.assert_allclose(end_fade(np.array([0.0, 20.0, 35.0, 50.0, 60.0]), 50.0), [1.0, 1.0, 0.5, 0.0, 0.0], atol=1e-5)

  def test_smoother_shortens_the_road_and_eases_back(self):
    sm, m = SceneSmoother(), three_lane_model()
    m.edge_std = 0.8
    self.assertEqual(sm.smooth(m, 0.05).max_x, 150.0)
    m.edge_std = 4.0
    first = sm.smooth(m, 0.05).max_x
    self.assertGreater(first, 140.0)                                      # one doubtful frame barely moves it
    for _ in range(100):                                                  # 5 s of doubt: the road pulls in
      out = sm.smooth(m, 0.05)
    self.assertAlmostEqual(out.max_x, UNSURE_REACH, delta=2.0)
    m.edge_std = 0.8
    for _ in range(100):
      out = sm.smooth(m, 0.05)
    self.assertAlmostEqual(out.max_x, 150.0, delta=2.0)


if __name__ == "__main__":
  unittest.main()
