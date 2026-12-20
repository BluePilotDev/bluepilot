"""BluePilot: wait for room ahead in the target lane before a lane change (bp_desire_helper.BPTargetLaneGap).

The 10:57 case is the F-150 Lightning's BlueCruise drive, from the raw front radar: a car in the left lane 4-5 m ahead at
our speed held the lane change; it went once that car was 10 m ahead and pulling away at 1.9 m/s.
"""
from types import SimpleNamespace as NS

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.bluepilot.selfdrive.controls.bp_desire_helper import BPTargetLaneGap
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState, LaneChangeDirection
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode

V_EGO = 28.  # m/s
LEFT, RIGHT = LaneChangeDirection.left, LaneChangeDirection.right


def nudge(left=(99., 0.), right=(99., 0.)):
  """A laneNudgeBP as the gap check reads it."""
  return NS(aheadLeft=left[0], aheadLeftV=left[1], aheadRight=right[0], aheadRightV=right[1])


def gap(enabled=True):
  g = BPTargetLaneGap()
  g.enabled = enabled
  g.param_read_counter = 1  # don't read the param over the test's value
  return g


class TestBPTargetLaneGap(OpenpilotTestCase):
  def test_the_1057_case(self):
    g = gap()
    for d, v, held in ((4.5, 0.0, True), (5.0, -0.3, True), (8.0, 1.5, True), (10.0, 1.9, False), (18., 3.1, False),
                       (25.0, 0.0, False)):  # the next car up the lane, 25 m ahead at our speed: room
      with self.subTest(d=d, v=v):
        g.set_lane_nudge(nudge(left=(d, v)))
        self.assertEqual(g.blocked(LEFT), held)

  def test_a_slow_car_holds_out_to_the_slow_distance(self):
    g = gap()
    g.set_lane_nudge(nudge(right=(15., 0.5)))
    self.assertTrue(g.blocked(RIGHT))
    g.set_lane_nudge(nudge(right=(15., 2.0)))  # pulling away
    self.assertFalse(g.blocked(RIGHT))
    g.set_lane_nudge(nudge(right=(21., -1.0)))  # past the slow distance: the blind spot takes it from here
    self.assertFalse(g.blocked(RIGHT))

  def test_only_the_target_lane_counts(self):
    g = gap()
    g.set_lane_nudge(nudge(right=(3., 0.)))
    self.assertFalse(g.blocked(LEFT))
    self.assertTrue(g.blocked(RIGHT))
    self.assertFalse(g.blocked(LaneChangeDirection.none))

  def test_off_or_no_fresh_radar_holds_nothing(self):
    g = gap(enabled=False)
    g.set_lane_nudge(nudge(left=(3., 0.)))
    self.assertFalse(g.blocked(LEFT))
    g = gap()
    g.set_lane_nudge(nudge(left=(3., 0.)))
    g.set_lane_nudge(None)  # stale, invalid, or the tracker not running
    self.assertFalse(g.blocked(LEFT))

  def test_the_setting_is_off_by_default(self):
    Params().remove("BPLaneChangeGapCheck")
    g = BPTargetLaneGap()
    g.update_params()
    self.assertFalse(g.enabled)


class TestDesireHelper(OpenpilotTestCase):
  def drive(self, seconds, DH, ahead, left_blinker=True):
    for _ in range(round(seconds / DT_MDL)):
      DH._bp_gap.set_lane_nudge(nudge(left=ahead))
      cs = NS(vEgo=V_EGO, leftBlinker=left_blinker, rightBlinker=False, steeringPressed=False, steeringTorque=0.,
              brakePressed=False, leftBlindspot=False, rightBlindspot=False)
      DH.update(cs, True, 0.9 if DH.lane_change_state == LaneChangeState.laneChangeStarting else 0.)
    return DH.lane_change_state

  def helper(self, gap_check: bool):
    params = Params()
    params.put("AutoLaneChangeTimer", AutoLaneChangeMode.NUDGELESS)
    params.put_bool("AutoLaneChangeBsmDelay", False)
    params.put_bool("BPLaneChangeBlinkerHold", False)
    params.put_bool("BPLaneChangeGapCheck", gap_check)
    return DesireHelper()

  def test_a_car_at_the_front_corner_holds_the_lane_change_until_it_pulls_ahead(self):
    DH = self.helper(gap_check=True)
    self.drive(DT_MDL, DH, (99., 0.), left_blinker=False)
    self.assertEqual(self.drive(3., DH, (4.5, 0.)), LaneChangeState.preLaneChange)  # the blind spot is clear
    self.assertEqual(self.drive(0.5, DH, (12., 2.0)), LaneChangeState.laneChangeStarting)

  def test_off_it_goes_on_the_blind_spot_alone(self):
    DH = self.helper(gap_check=False)
    self.drive(DT_MDL, DH, (99., 0.), left_blinker=False)
    self.assertEqual(self.drive(0.5, DH, (4.5, 0.)), LaneChangeState.laneChangeStarting)

  def test_it_never_starts_a_lane_change_by_itself(self):
    DH = self.helper(gap_check=True)
    self.assertEqual(self.drive(2., DH, (99., 0.), left_blinker=False), LaneChangeState.off)
    self.assertEqual(log.LaneChangeState.off, DH.lane_change_state)
