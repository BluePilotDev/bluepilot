"""BluePilot: wait for room ahead in the target lane before a lane change (bp_desire_helper.BPTargetLaneGap).

The 10:57 case is the F-150 Lightning's BlueCruise drive, from the raw front radar: a car in the left lane 4-5 m ahead at
our speed held the lane change; it went once that car was 10 m ahead and pulling away at 1.9 m/s.
"""
from types import SimpleNamespace as NS

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.bluepilot.selfdrive.controls.bp_desire_helper import BPGapSlowdown, BPTargetLaneGap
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

  def test_beyond_10_m_only_a_car_we_are_gaining_on_holds_it(self):
    g = gap()
    g.set_lane_nudge(nudge(right=(15., -1.7)))  # the 3:50 PM drive: a slower car 15 m ahead in the right lane
    self.assertTrue(g.blocked(RIGHT))
    g.set_lane_nudge(nudge(right=(12., 0.7)))  # keeping pace, a little faster: room enough, as BlueCruise went at 10 m
    self.assertFalse(g.blocked(RIGHT))
    g.set_lane_nudge(nudge(right=(21., -1.0)))  # past the slow distance: the blind spot takes it from here
    self.assertFalse(g.blocked(RIGHT))

  def test_a_nudge_overrides_it(self):
    g = gap()
    g.set_lane_nudge(nudge(right=(7., -0.5)))
    self.assertTrue(g.blocked(RIGHT))
    self.assertFalse(g.blocked(RIGHT, torque_applied=True))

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
  def drive(self, seconds, DH, ahead, left_blinker=True, nudge_left=False, left_blindspot=False):
    for _ in range(round(seconds / DT_MDL)):
      DH._bp_gap.set_lane_nudge(nudge(left=ahead))
      cs = NS(vEgo=V_EGO, leftBlinker=left_blinker, rightBlinker=False, steeringPressed=nudge_left,
              steeringTorque=1.0 if nudge_left else 0., brakePressed=False, leftBlindspot=left_blindspot, rightBlindspot=False)
      DH.update(cs, True, 0.9 if DH.lane_change_state == LaneChangeState.laneChangeStarting else 0.)
    return DH.lane_change_state

  def helper(self, gap_check: bool, timer=AutoLaneChangeMode.NUDGELESS):
    params = Params()
    params.put("AutoLaneChangeTimer", timer)
    params.put_bool("AutoLaneChangeBsmDelay", False)
    params.put_bool("BPLaneChangeBlinkerHold", False)
    params.put_bool("BPLaneChangeGapCheck", gap_check)
    return DesireHelper()

  def test_a_car_at_the_front_corner_holds_the_lane_change_until_it_pulls_ahead(self):
    DH = self.helper(gap_check=True)
    self.drive(DT_MDL, DH, (99., 0.), left_blinker=False)
    self.assertEqual(self.drive(3., DH, (4.5, 0.)), LaneChangeState.preLaneChange)  # the blind spot is clear
    self.assertEqual(self.drive(0.5, DH, (12., 2.0)), LaneChangeState.laneChangeStarting)

  def test_the_drivers_nudge_goes_but_not_into_a_blind_spot(self):
    DH = self.helper(gap_check=True, timer=AutoLaneChangeMode.NUDGE)
    self.drive(DT_MDL, DH, (99., 0.), left_blinker=False)
    self.assertEqual(self.drive(1., DH, (6., 0.)), LaneChangeState.preLaneChange)
    self.assertEqual(self.drive(0.3, DH, (6., 0.), nudge_left=True, left_blindspot=True), LaneChangeState.preLaneChange)
    self.drive(0.2, DH, (6., 0.))  # let go, then a new nudge
    self.assertEqual(self.drive(0.1, DH, (6., 0.), nudge_left=True), LaneChangeState.laneChangeStarting)

  def test_off_it_goes_on_the_blind_spot_alone(self):
    DH = self.helper(gap_check=False)
    self.drive(DT_MDL, DH, (99., 0.), left_blinker=False)
    self.assertEqual(self.drive(0.5, DH, (4.5, 0.)), LaneChangeState.laneChangeStarting)

  def test_it_never_starts_a_lane_change_by_itself(self):
    DH = self.helper(gap_check=True)
    self.assertEqual(self.drive(2., DH, (99., 0.), left_blinker=False), LaneChangeState.off)
    self.assertEqual(log.LaneChangeState.off, DH.lane_change_state)


class TestBPGapSlowdown(OpenpilotTestCase):
  V_SET = 30.  # m/s

  def slowdown(self, on=True):
    params = Params()
    params.put_bool("BPLaneChangeGapCheck", True)
    params.put_bool("BPLaneChangeGapSlowdown", on)
    return BPGapSlowdown()

  def run_wait(self, s, seconds, ahead, v_ego=28., gas=False, state=log.LaneChangeState.preLaneChange, direction=LEFT,
               v_cruise=None, button=False):
    out = None
    for _ in range(round(seconds / DT_MDL)):
      out = s.update(state, direction, nudge(left=ahead), v_ego, gas, self.V_SET if v_cruise is None else v_cruise,
                     DT_MDL, button)
    return out

  def test_a_car_keeping_pace_beside_the_front_corner_eases_us_off(self):
    s = self.slowdown()
    v = self.run_wait(s, 1., (5., 0.), v_ego=self.V_SET)
    self.assertTrue(s.active)
    self.assertAlmostEqual(v, self.V_SET - BPGapSlowdown.SLOWER_THAN_CAR)  # 3 mph below that car

  def test_never_more_than_5_mph_below_the_set_speed(self):
    s = self.slowdown()
    self.assertAlmostEqual(self.run_wait(s, 1., (5., -3.)), self.V_SET - BPGapSlowdown.MAX_DROP)

  def test_no_help_needed_room_or_a_car_already_pulling_away(self):
    for ahead in ((5., 1.5), (12., 0.5), (99., 0.)):
      with self.subTest(ahead=ahead):
        s = self.slowdown()
        self.assertEqual(self.run_wait(s, 1., ahead), self.V_SET)
        self.assertFalse(s.active)

  def test_the_gas_or_15_s_ends_it_for_that_wait(self):
    s = self.slowdown()
    self.run_wait(s, 1., (5., 0.))
    self.assertEqual(self.run_wait(s, DT_MDL, (5., 0.), gas=True), self.V_SET)
    self.assertEqual(self.run_wait(s, 1., (5., 0.)), self.V_SET)  # still off after the gas is released
    s = self.slowdown()
    self.assertLess(self.run_wait(s, 14., (5., 0.)), self.V_SET)
    self.assertEqual(self.run_wait(s, 1.5, (5., 0.)), self.V_SET)

  def test_only_while_a_lane_change_waits(self):
    for state in (log.LaneChangeState.off, log.LaneChangeState.laneChangeStarting):
      s = self.slowdown()
      self.assertEqual(self.run_wait(s, 1., (5., 0.), state=state), self.V_SET)
    s = self.slowdown()
    self.assertLess(self.run_wait(s, 1., (5., 0.)), self.V_SET)
    self.assertEqual(self.run_wait(s, DT_MDL, (5., 0.), state=log.LaneChangeState.laneChangeStarting), self.V_SET)

  def test_once_the_car_pulls_away_it_keeps_easing_until_the_gap_check_is_happy(self):
    s = self.slowdown()
    self.run_wait(s, 1., (6., 0.))
    self.assertLess(self.run_wait(s, DT_MDL, (8., 1.3)), self.V_SET)  # opening now, but still under 10 m
    self.assertEqual(self.run_wait(s, DT_MDL, (10.5, 1.3)), self.V_SET)

  def test_with_the_cars_own_cruise_the_set_speed_comes_back(self):
    # Intelligent Cruise Button Management follows the target, so the car's set speed drops with it
    s = self.slowdown()
    self.run_wait(s, 3., (6., 0.), v_cruise=self.V_SET)
    lowered = self.V_SET - BPGapSlowdown.MAX_DROP
    self.assertEqual(self.run_wait(s, 1., (6., 0.), v_cruise=lowered), s.v_target)  # still from the driver's set speed
    after = self.run_wait(s, DT_MDL, (99., 0.), state=log.LaneChangeState.laneChangeStarting, v_cruise=lowered)
    self.assertEqual(after, self.V_SET)  # pressing it back up
    self.assertEqual(self.run_wait(s, 2., (99., 0.), state=log.LaneChangeState.off, v_cruise=lowered + 1.), self.V_SET)
    self.assertEqual(self.run_wait(s, DT_MDL, (99., 0.), state=log.LaneChangeState.off, v_cruise=self.V_SET), self.V_SET)
    self.assertIsNone(s.v_set)  # back: done

  def test_a_cruise_button_leaves_the_set_speed_to_the_driver(self):
    s = self.slowdown()
    self.run_wait(s, 2., (6., 0.))
    lowered = self.V_SET - 2.
    self.assertEqual(self.run_wait(s, DT_MDL, (6., 0.), v_cruise=lowered, button=True), lowered)
    self.assertEqual(self.run_wait(s, 1., (6., 0.), v_cruise=lowered), lowered)  # no easing or setting back this wait
    self.assertIsNone(s.v_set)

  def test_setting_back_gives_up_after_20_s(self):
    s = self.slowdown()
    self.run_wait(s, 1., (6., 0.))
    lowered = self.V_SET - 2.
    self.assertEqual(self.run_wait(s, 19., (99., 0.), state=log.LaneChangeState.off, v_cruise=lowered), self.V_SET)
    self.assertEqual(self.run_wait(s, 1.5, (99., 0.), state=log.LaneChangeState.off, v_cruise=lowered), lowered)

  def test_off_by_default_and_needs_the_gap_check(self):
    s = self.slowdown(on=False)
    self.assertEqual(self.run_wait(s, 1., (5., 0.)), self.V_SET)
    params = Params()
    params.remove("BPLaneChangeGapSlowdown")
    params.put_bool("BPLaneChangeGapCheck", True)
    self.assertEqual(self.run_wait(BPGapSlowdown(), 1., (5., 0.)), self.V_SET)
    params.put_bool("BPLaneChangeGapSlowdown", True)
    params.put_bool("BPLaneChangeGapCheck", False)
    self.assertEqual(self.run_wait(BPGapSlowdown(), 1., (5., 0.)), self.V_SET)
