"""BluePilot: which way the car moves, end to end. The radar's frames go through the side tracker (mrr_tracker.py),
the nudge's policy (lane_nudge.py) and Blendful's lane-center target, and the car's path is checked. The radar's side,
the model's frame and the offset each have their own sign; a wrong one anywhere moves the car toward the truck."""
import unittest

import numpy as np

from openpilot.bluepilot.selfdrive.controls.radar.lane_nudge import LaneNudge, Gate, Side
from openpilot.bluepilot.selfdrive.controls.radar.mrr_tracker import MrrTracker
from openpilot.bluepilot.selfdrive.controls.radar.tests.test_blendful_nudge import sim
from openpilot.bluepilot.selfdrive.controls.radar.tests.test_lane_nudge import V, inp
from openpilot.bluepilot.selfdrive.controls.radar.tests.test_mrr_tracker import BUS, ESCAPE, EXPEDITION, F150, SPANS, scan_frames

LANE_W = 3.6
SECONDS = 8.0


def trailer(y_raw):
  """A trailer's side beside the car, a return every 3 m from 2 m to 17 m ahead, keeping pace. y_raw is the side as an
  F-150's radar sends it (left-positive there)."""
  return [(d, y_raw, 0.0) for d in np.arange(2.0, 17.1, 3.0)]


def drive(platform, y_raw):
  """The trailer for SECONDS on this platform -> (the policy's last output, the car's lateral position at the end in
  m, left-positive)."""
  tracker, policy = MrrTracker(BUS, platform), LaneNudge()
  offsets = []
  for n in range(int(SECONDS / 0.05)):
    # the span changes every scan, as on the car: that is what lets the unfold tell a return from its neighbors
    assert tracker.update(scan_frames(trailer(y_raw), n + 1, int(n * 5e7), SPANS[n % len(SPANS)]), V)
    tracker.cycle()
    out = policy.update(inp(tracks=tracker.side_tracks, lane_w=LANE_W, radar_ok=tracker.ready))
    offsets.append(out.offset)
  return out, float(sim(offsets, v=V)[-20:].mean())


class TestNudgeDirection(unittest.TestCase):
  NEXT_LANE = LANE_W / 2 + 0.4  # m from our centerline: the trailer's side, 0.4 m past our line

  def test_truck_on_the_right_moves_the_car_left(self):
    out, y = drive(F150, -self.NEXT_LANE)
    self.assertEqual(out.threat_side, Side.RIGHT)
    self.assertGreater(out.offset, 0.2)
    self.assertGreater(y, 0.15)

  def test_truck_on_the_left_moves_the_car_right(self):
    out, y = drive(F150, self.NEXT_LANE)
    self.assertEqual(out.threat_side, Side.LEFT)
    self.assertLess(out.offset, -0.2)
    self.assertLess(y, -0.15)

  def test_the_same_on_a_platform_whose_radar_counts_the_other_way(self):
    """An Escape's radar sends a vehicle on the right with the sign an F-150's sends one on the left."""
    out, y = drive(ESCAPE, self.NEXT_LANE)
    self.assertEqual(out.threat_side, Side.RIGHT)
    self.assertGreater(y, 0.15)
    out, y = drive(ESCAPE, -self.NEXT_LANE)
    self.assertEqual(out.threat_side, Side.LEFT)
    self.assertLess(y, -0.15)

  def test_the_car_stays_put_while_the_side_is_not_known(self):
    for y_raw in (self.NEXT_LANE, -self.NEXT_LANE):
      out, y = drive(EXPEDITION, y_raw)
      self.assertEqual(out.gate, Gate.RADAR)
      self.assertEqual(out.offset, 0.0)
      self.assertEqual(y, 0.0)


if __name__ == "__main__":
  unittest.main()
