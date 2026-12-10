import unittest

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.ui.bp.onroad.lane_change_bp import (
  LANE_CHANGE_BLOCKED, LANE_CHANGE_BLUE, MERGE_MAX_X, MERGE_MIN_X, MERGE_S, LaneChangeOverlay, smootherstep,
)

LCS, LCD = log.LaneChangeState, log.LaneChangeDirection
X = np.linspace(0.0, 100.0, 33, dtype=np.float32)
SURE = [0.9, 0.95, 0.95, 0.9]


def lines_at(offsets) -> list[np.ndarray]:
  """Four straight lane lines at these lateral offsets (m, right positive)."""
  return [np.stack([X, np.full_like(X, y), np.zeros_like(X)], axis=-1) for y in offsets]


THREE_LANES = [-5.4, -1.8, 1.8, 5.4]


def run(ov: LaneChangeOverlay, state, direction, offsets=THREE_LANES, probs=SURE, frames: int = 1, blind=(False, False),
        path=None, v_ego: float = 0.0):
  for _ in range(frames):
    ov.update(state, direction, blind[0], blind[1], lines_at(offsets), probs, 0.05, path=path, v_ego=v_ego)


def fill(ov: LaneChangeOverlay):
  shapes = ov.shapes()
  assert shapes, "nothing drawn"
  return shapes[0]


def curve(ov: LaneChangeOverlay, start_y: float = 0.0) -> np.ndarray:
  """The curve's center line, (N,3): midway between the edges of the thin line (the narrowest over-path ribbon)."""
  lines = [s for s in ov.shapes(start_y=start_y) if s.over_path and s.fade]
  assert lines, "no curve drawn"
  line = min(lines, key=lambda s: float(np.mean(np.abs(s.right[:, 1] - s.left[:, 1]))))
  return (line.left + line.right) / 2


def plan_into(y_lane: float, merge_x: float) -> np.ndarray:
  """A plan that moves over from 0 to y_lane by merge_x, then stays there."""
  return np.stack([X, y_lane * smootherstep(X / merge_x), np.zeros_like(X)], axis=-1)


class TestLaneChangeOverlay(unittest.TestCase):
  def test_nothing_without_a_lane_change(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.off, LCD.none, frames=10)
    self.assertFalse(ov.visible)
    self.assertEqual(ov.shapes(), [])

  def test_the_lane_to_the_right_while_changing_right(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.laneChangeStarting, LCD.right, frames=10)
    f = fill(ov)
    self.assertAlmostEqual(float(f.left[0, 1]), 1.8, delta=0.2)
    self.assertAlmostEqual(float(f.right[0, 1]), 5.4, delta=0.2)
    self.assertEqual(f.color[:3], LANE_CHANGE_BLUE)
    self.assertFalse(f.over_path)               # the lane's tint goes under the path...
    self.assertTrue(all(s.over_path for s in ov.shapes()[1:]))  # ...the curve over it

  def test_the_lane_to_the_left_while_changing_left(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.laneChangeStarting, LCD.left, frames=10)
    f = fill(ov)
    self.assertAlmostEqual(float(f.left[0, 1]), -5.4, delta=0.2)
    self.assertAlmostEqual(float(f.right[0, 1]), -1.8, delta=0.2)

  def test_red_while_the_blind_spot_on_that_side_is_occupied(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.preLaneChange, LCD.left, frames=10, blind=(True, False))
    self.assertEqual(fill(ov).color[:3], LANE_CHANGE_BLOCKED)
    self.assertTrue(all(s.color[:3] == LANE_CHANGE_BLOCKED for s in ov.shapes()))
    ov = LaneChangeOverlay()
    run(ov, LCS.preLaneChange, LCD.left, frames=10, blind=(False, True))  # the other side does not count
    self.assertEqual(fill(ov).color[:3], LANE_CHANGE_BLUE)

  def test_it_pulses_while_waiting_to_start(self):
    ov = LaneChangeOverlay()
    alphas = []
    for _ in range(40):  # 2 s
      run(ov, LCS.preLaneChange, LCD.right)
      alphas.append(max(s.color[3] for s in ov.shapes()))
    self.assertGreater(max(alphas[10:]) - min(alphas[10:]), 60)

  def test_the_highlight_stays_on_the_lane_when_the_model_renumbers_its_lines(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.laneChangeStarting, LCD.right, frames=10)
    # you drift right, the lines slide left...
    for i in range(1, 21):
      run(ov, LCS.laneChangeStarting, LCD.right, [y - 0.08 * i for y in THREE_LANES])
    self.assertFalse(ov.crossed)
    # ...and over the line the model makes the lane you moved into yours: lines 1 and 2
    run(ov, LCS.laneChangeStarting, LCD.right, [-3.5, 0.1, 3.7, 7.3])  # was -7.0, -3.4, 0.2, 3.8
    self.assertTrue(ov.crossed)
    run(ov, LCS.laneChangeStarting, LCD.right, [-3.5, 0.1, 3.7, 7.3], frames=5)
    f = fill(ov)
    self.assertLess(float(f.left[0, 1]), 0.5)  # the lane now holds you: its left side is to your left
    self.assertGreater(float(f.right[0, 1]), 1.0)

  def test_crossing_is_also_seen_from_your_lane_lines_coming_back(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.laneChangeStarting, LCD.left, frames=5)
    run(ov, LCS.laneChangeStarting, LCD.left, probs=[0.0, 0.05, 0.05, 0.0], frames=10)  # straddling the line
    self.assertFalse(ov.crossed)
    run(ov, LCS.laneChangeStarting, LCD.left, probs=[0.3, 0.6, 0.6, 0.3])
    self.assertTrue(ov.crossed)

  def test_after_crossing_it_fades_out_with_no_running_light(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.laneChangeStarting, LCD.left, frames=5)
    run(ov, LCS.laneChangeStarting, LCD.left, probs=[0.0, 0.05, 0.05, 0.0], frames=5)
    run(ov, LCS.laneChangeStarting, LCD.left, frames=2)
    self.assertTrue(ov.crossed)
    self.assertEqual(len(ov.shapes()), 3)  # the tint, the glow and the line: no light runs along it
    run(ov, LCS.laneChangeStarting, LCD.left, frames=40)  # 2 s
    self.assertEqual(ov.shapes(), [])

  def test_a_cancelled_lane_change_fades_out(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.preLaneChange, LCD.right, frames=10)
    run(ov, LCS.off, LCD.none, frames=20)
    self.assertFalse(ov.visible)
    self.assertEqual(ov.direction, 0)

  def test_frames_without_new_model_data_keep_it_going(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.laneChangeStarting, LCD.right, frames=3)
    for _ in range(5):
      ov.update(LCS.laneChangeStarting, LCD.right, False, False, None, None, 1 / 60)
    self.assertTrue(ov.visible)
    self.assertTrue(ov.shapes())



class TestLaneChangeCurve(unittest.TestCase):
  def test_it_starts_at_your_car_and_ends_in_the_new_lanes_center(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.laneChangeStarting, LCD.right, frames=20, path=plan_into(3.6, 40.0), v_ego=25.0)
    c = curve(ov, start_y=0.2)
    self.assertAlmostEqual(float(c[0, 1]), 0.2, delta=0.05)    # where you are
    self.assertAlmostEqual(float(c[-1, 1]), 3.6, delta=0.05)   # the middle of the lane to the right
    past = c[c[:, 0] >= ov.merge_x + 1.0]
    self.assertTrue(len(past) and np.allclose(past[:, 1], 3.6, atol=0.05))  # and on along it
    self.assertTrue(np.all(np.diff(c[:, 1]) >= -1e-4))         # one smooth move over: it never comes back

  def test_it_leaves_your_lane_and_meets_the_new_one_straight(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.laneChangeStarting, LCD.right, frames=20, path=plan_into(3.6, 40.0), v_ego=25.0)
    c = curve(ov)
    slope = np.diff(c[:, 1]) / np.diff(c[:, 0])
    self.assertLess(abs(float(slope[0])), 0.02)
    self.assertLess(abs(float(slope[np.searchsorted(c[:, 0], ov.merge_x) - 1])), 0.02)
    self.assertGreater(float(slope.max()), 0.05)

  def test_once_it_starts_the_curve_reaches_the_lane_where_the_plan_does(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.laneChangeStarting, LCD.right, frames=40, path=plan_into(3.6, 35.0), v_ego=25.0)
    plan_in = float(X[np.argmax(np.abs(plan_into(3.6, 35.0)[:, 1] - 3.6) < 0.35)])
    self.assertAlmostEqual(ov.merge_x, plan_in, delta=1.0)

  def test_waiting_it_shows_the_move_a_few_seconds_ahead(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.preLaneChange, LCD.left, frames=40, v_ego=20.0)
    self.assertAlmostEqual(ov.merge_x, min(20.0 * MERGE_S, MERGE_MAX_X), delta=0.5)
    run(ov, LCS.preLaneChange, LCD.left, frames=40, v_ego=1.0)  # crawling: never closer than MERGE_MIN_X
    self.assertAlmostEqual(ov.merge_x, MERGE_MIN_X, delta=0.5)

  def test_until_the_plan_turns_the_end_comes_nearer_as_you_drive(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.preLaneChange, LCD.right, frames=40, v_ego=20.0)
    before = ov.merge_x
    run(ov, LCS.laneChangeStarting, LCD.right, frames=10, v_ego=20.0)  # no plan into the lane yet
    self.assertLess(ov.merge_x, before - 5.0)
    self.assertGreaterEqual(ov.merge_x, MERGE_MIN_X)

  def test_as_you_move_over_the_curve_straightens_under_you(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.laneChangeStarting, LCD.right, frames=20, path=plan_into(3.6, 40.0), v_ego=25.0)
    first = curve(ov)
    run(ov, LCS.laneChangeStarting, LCD.right, [y - 1.5 for y in THREE_LANES], frames=10,
        path=plan_into(2.1, 30.0), v_ego=25.0)
    later = curve(ov)
    self.assertAlmostEqual(float(later[0, 1]), 0.0, delta=0.05)   # still from your car
    self.assertLess(float(later[-1, 1]), float(first[-1, 1]) - 1.0)  # the new lane is nearer you now

  def test_a_light_runs_along_it_while_changing(self):
    ov = LaneChangeOverlay()
    run(ov, LCS.laneChangeStarting, LCD.right, frames=13, path=plan_into(3.6, 40.0), v_ego=25.0)
    lights = [s for s in ov.shapes() if not s.fade]
    self.assertTrue(lights)
    self.assertTrue(all(s.over_path for s in lights))
    ov = LaneChangeOverlay()
    run(ov, LCS.preLaneChange, LCD.right, frames=13, v_ego=25.0)
    self.assertFalse([s for s in ov.shapes() if not s.fade])  # not while waiting: it pulses instead


if __name__ == "__main__":
  unittest.main()
