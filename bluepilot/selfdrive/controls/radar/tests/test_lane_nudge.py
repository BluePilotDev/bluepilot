"""BluePilot: in-lane nudge policy (lane_nudge.py)."""
import unittest
from typing import Any
import numpy as np

from openpilot.bluepilot.selfdrive.controls.radar.lane_nudge import (LaneNudge, Inputs, SideTrack, Gate, Side, State, BODY_WIDTH,
                                                                      CAP_LARGE, CAP_CAR, CAR_WIDTH, ROOM_MARGIN, DT)

X = 192.0 * (np.arange(33) / 32) ** 2
V = 29.0


def truck(side='right', gap=0.3, d0=2.0, length=16.0, v_rel=-2.0, lane_w=3.6, tid=100):
  """Returns along a trailer side in the next lane: near edge GAP past our line, one return every 3 m, and the
  last one (the rear) near the trailer center, like the real radar."""
  s = 1.0 if side == 'right' else -1.0
  ds = np.arange(d0, d0 + length + 0.1, 3.0)
  pts = []
  for i, d in enumerate(ds):
    y_model = s * (lane_w / 2 + gap + (1.0 if i == len(ds) - 1 else 0.1))
    yn_model = s * (lane_w / 2 + gap)
    pts.append(SideTrack(tid + i, float(d), -y_model, v_rel, -yn_model, 0.0, 50))
  return pts


def car(side='right', d=10.0, gap=0.3, lane_w=3.6, tid=500, v_rel=-2.0):
  s = 1.0 if side == 'right' else -1.0
  return [SideTrack(tid, d, -s * (lane_w / 2 + gap + 0.9), v_rel, -s * (lane_w / 2 + gap), 0.0, 50),
          SideTrack(tid + 1, d + 3.0, -s * (lane_w / 2 + gap + 0.9), v_rel, -s * (lane_w / 2 + gap), 0.0, 50)]


def inp(tracks=(), lane_w=3.6, **kw):
  base: dict[str, Any] = {'v_ego': V, 'tracks': list(tracks), 'line_x': X, 'left_line': np.full(33, -lane_w / 2),
          'right_line': np.full(33, lane_w / 2), 'left_edge': np.full(33, -lane_w / 2 - 3.6),
          'right_edge': np.full(33, lane_w / 2 + 3.6), 'line_probs': (0.9, 0.9), 'plan_x': X, 'plan_y': np.zeros(33),
          'desired_curvature': 0.0, 'left_blindspot': False, 'right_blindspot': False, 'left_blinker': False,
          'right_blinker': False, 'steering_pressed': False, 'lat_active': True, 'lane_change': False, 'blendful_trust': 0.95, 'radar_ok': True}
  base.update(kw)
  return Inputs(**base)


def run(p, seconds, **kw):
  return [p.update(inp(**kw)) for _ in range(int(round(seconds / DT)))]


def ghost(side='right', gap=0.5, beyond_edge=1.0, lane_w=3.6, tid=700):
  """A barrier reflection: long and moving, but BEYOND_EDGE outside the road edge (edge = lane_w/2 + 3.6 in inp())."""
  s = 1.0 if side == 'right' else -1.0
  y = lane_w / 2 + 3.6 + beyond_edge
  return [SideTrack(tid + i, 2.0 + 3.0 * i, -s * y, -2.0, -s * y, 0.0, 50) for i in range(6)]


class TestLaneNudge(unittest.TestCase):
  def test_truck_on_the_right_moves_us_left(self):
    p = LaneNudge()
    out = run(p, 6.0, tracks=truck('right', gap=0.3))
    assert out[5].offset == 0.0
    assert out[-1].offset > 0.2 and out[-1].threat_side == Side.RIGHT and out[-1].large_right
    assert max(np.diff([o.offset for o in out])) <= 0.10 * DT + 1e-9

  def test_truck_on_the_left_moves_us_right(self):
    out = run(LaneNudge(), 6.0, tracks=truck('left', gap=0.3))
    assert out[-1].offset < -0.2 and out[-1].threat_side == Side.LEFT

  def test_line_hugging_car_nudges_less_than_a_truck(self):
    out = run(LaneNudge(), 6.0, tracks=car('right', gap=0.1))[-1]
    assert 0.1 < out.offset <= CAP_CAR + 1e-9 and out.threat_side == Side.RIGHT and not out.large_right
    assert run(LaneNudge(), 6.0, tracks=car('left', gap=0.1))[-1].offset < -0.1

  def test_centered_cars_and_distant_trucks_do_not_nudge(self):
    assert run(LaneNudge(), 6.0, tracks=car('right', gap=0.85))[-1].offset == 0.0
    assert run(LaneNudge(), 6.0, tracks=truck('right', gap=2.4))[-1].offset == 0.0
    # a truck centered in the next lane reads about 1.7 m: the radar sees the middle of it, not its near side
    assert run(LaneNudge(), 6.0, tracks=truck('right', gap=1.7))[-1].offset > 0.1
    assert run(LaneNudge(), 6.0, tracks=truck('right', gap=1.0))[-1].offset > 0.1
    assert run(LaneNudge(), 6.0, tracks=car('right', gap=1.0))[-1].offset == 0.0

  def test_stationary_and_oncoming_are_ignored(self):
    assert run(LaneNudge(), 6.0, tracks=truck('right', gap=0.2, v_rel=-V))[-1].offset == 0.0
    assert run(LaneNudge(), 6.0, tracks=truck('left', gap=0.2, v_rel=-2 * V))[-1].offset == 0.0

  def test_lead_truck_in_our_lane_is_ignored(self):
    lead = [SideTrack(900 + i, 15.0 + 3 * i, -0.8, -2.0, -1.5, 0.0, 50) for i in range(6)]
    assert run(LaneNudge(), 6.0, tracks=lead)[-1].offset == 0.0

  def test_blocked_when_the_other_side_is_occupied(self):
    # the car on the left is in its lane and no threat itself (0.9 m past the line; with BODY_WIDTH that reads 0.825 m)
    out = run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3) + car('left', gap=0.9))
    assert out[-1].offset == 0.0 and out[-1].state == State.BLOCKED
    out = run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3), left_blindspot=True)
    assert out[-1].offset == 0.0

  def test_blind_spot_holds_after_the_radar_loses_it_then_releases(self):
    p = LaneNudge()
    peak = run(p, 6.0, tracks=truck('right', gap=0.3))[-1].offset
    held = run(p, 5.0, tracks=[], right_blindspot=True)
    assert held[-1].state == State.HOLD and abs(held[-1].offset - peak) < 1e-6
    rel = run(p, 8.0, tracks=[], right_blindspot=False)
    assert rel[int(0.9 / DT)].offset == peak
    assert rel[-1].offset == 0.0
    assert min(np.diff([o.offset for o in rel])) >= -0.07 * DT - 1e-9

  def test_gates(self):
    p = LaneNudge()
    run(p, 6.0, tracks=truck('right', gap=0.3))
    out = run(p, 6.0, tracks=truck('right', gap=0.3), right_blinker=True)
    assert out[0].gate == Gate.BLINKER and out[-1].offset == 0.0
    for kw in ({'lat_active': False}, {'v_ego': 15.0}, {'lane_change': True}, {'line_probs': (0.2, 0.9)},
               {'blendful_trust': 0.1}, {'steering_pressed': True}, {'desired_curvature': 2.3 / V ** 2}):
      assert run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3), **kw)[-1].offset == 0.0, kw

  def test_no_nudge_while_the_radars_side_is_not_known(self):
    p = LaneNudge()
    o = run(p, 6.0, tracks=truck('right'), radar_ok=False)[-1]
    assert o.offset == 0.0 and o.gate == Gate.RADAR
    o = run(p, 6.0, tracks=truck('right'))[-1]  # known from here on: the nudge starts
    assert o.offset > 0.1

  def test_lines_that_read_the_lane_narrow_do_not_hide_a_truck(self):
    """A truck whose side is 2.5 m from our centerline, 0.7 m past the line of a 3.6 m lane. The model reads the lane
    as 2.9 m: measured from its line the gap would be 1.05 m more than half a lane, past the trigger. The clearance
    is the same whatever the lines say, and the nudge is the same."""
    def side(lane_w):
      return [SideTrack(100 + i, 2.0 + 3.0 * i, -2.6, -2.0, -2.5, 0.0, 50) for i in range(6)]
    true = run(LaneNudge(), 6.0, tracks=side(3.6))
    narrow = run(LaneNudge(), 6.0, tracks=side(2.9), lane_w=2.9)
    assert true[-1].threat_side == narrow[-1].threat_side == Side.RIGHT
    self.assertAlmostEqual(true[0].gap_right, narrow[0].gap_right, places=6)  # before any nudge
    self.assertAlmostEqual(true[0].gap_right, 0.7 - (BODY_WIDTH - CAR_WIDTH) / 2, places=6)
    assert true[-1].offset > 0.2 and narrow[-1].offset > 0.2

  def test_the_cars_own_move_does_not_release_the_nudge(self):
    """The car follows the offset, so the truck's radar position moves away by as much. The nudge must hold steady,
    not let go and come back."""
    p = LaneNudge()
    offs = []
    for _ in range(int(12.0 / DT)):
      moved = p.offset  # the car is where the nudge asked (left-positive), so a truck on the right is that much further
      tracks = [SideTrack(100 + i, 2.0 + 3.0 * i, -(3.2 + moved), -2.0, -(3.1 + moved), 0.0, 50) for i in range(6)]
      offs.append(p.update(inp(tracks=tracks)).offset)
    settled = np.array(offs[int(6.0 / DT):])
    assert settled.min() > 0.05, settled.min()
    self.assertLess(settled.max() - settled.min(), 1e-6)

  def test_clearance_is_measured_from_the_cars_path_in_a_curve(self):
    """The same truck beside the same lane, straight and in a curve to the right (1 m/s^2): the same gap."""
    k = 1.0 / V ** 2
    bend = k * (X ** 2) / 2
    def side(curve):
      return [SideTrack(100 + i, d, -(2.6 + curve * (d + 1.52) ** 2 / 2), -2.0, -(2.5 + curve * (d + 1.52) ** 2 / 2), 0.0, 50)
              for i, d in enumerate(np.arange(2.0, 18.0, 3.0))]
    straight = run(LaneNudge(), 6.0, tracks=side(0.0))[-1]
    curved = run(LaneNudge(), 6.0, tracks=side(k), desired_curvature=k, left_line=-1.8 + bend, right_line=1.8 + bend,
                 left_edge=-5.4 + bend, right_edge=5.4 + bend)[-1]
    self.assertAlmostEqual(curved.gap_right, straight.gap_right, places=3)
    self.assertAlmostEqual(curved.offset, straight.offset, places=3)

  def test_clearance_is_to_a_full_size_trucks_body(self):
    """Every car is taken to be BODY_WIDTH wide: a vehicle's side 3.3 m from our centerline is 1.5 m past a 3.6 m
    lane's line for the car the thresholds were tuned on, and reads half the difference in width less."""
    tracks = [SideTrack(100 + i, 2.0 + 3.0 * i, -3.4, -2.0, -3.3, 0.0, 50) for i in range(6)]
    out = run(LaneNudge(), 6.0, tracks=tracks)
    self.assertAlmostEqual(out[0].gap_right, 1.5 - (BODY_WIDTH - CAR_WIDTH) / 2, places=6)
    assert out[-1].offset > 0.0

  def test_narrow_lane_limits_the_nudge(self):
    lane_w = 3.0
    out = run(LaneNudge(), 8.0, tracks=truck('right', gap=0.0, lane_w=lane_w), lane_w=lane_w)
    room = (lane_w - CAR_WIDTH) / 2 - ROOM_MARGIN
    assert abs(out[-1].offset - min(room, CAP_LARGE)) < 1e-3

  def test_a_lane_read_narrower_than_2_8_m_still_nudges(self):
    """The large models read a highway lane as 2.7 m. That is no reason to stop: the room limit keeps the move small."""
    out = run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3, lane_w=2.7), lane_w=2.7)[-1]
    assert out.gate == Gate.OK and 0.05 < out.offset < 0.15

  def test_a_car_cutting_in_ahead_does_not_nudge(self):
    """A car from the next lane crossing our line 20 m ahead: its center is on the line. One alongside, seen at its
    corner, still counts."""
    def cut_in(d):
      p = LaneNudge()
      run(p, 3.0, tracks=car('right', d=d, gap=0.85))  # in the next lane first, so its tracks are known
      on_line = [SideTrack(500 + i, d + 3.0 * i, -1.9, -2.0, -1.0, 0.0, 50) for i in range(2)]
      return run(p, 4.0, tracks=on_line)[-1]
    assert cut_in(20.0).offset == 0.0 and cut_in(20.0).gap_right == 99.0
    assert cut_in(2.0).offset > 0.1

  def test_a_barrier_beside_the_road_limits_the_move_toward_it(self):
    """Standing returns on the left (the side a truck on the right moves us to), M from our centerline."""
    def barrier(m, v_rel=-V):
      return [SideTrack(900 + i, 5.0 + 8.0 * i, m, v_rel, m, 0.0, 50) for i in range(3)]
    def left(m, **kw):
      return run(LaneNudge(), 8.0, tracks=truck('right', gap=0.3) + barrier(m, **kw))[-1]
    free = run(LaneNudge(), 8.0, tracks=truck('right', gap=0.3))[-1].offset
    assert left(1.6).offset == 0.0 and abs(left(1.6).wall_left - 1.6) < 1e-6  # on the line: no move
    assert abs(left(1.8).offset - (1.8 - BODY_WIDTH / 2 - 0.6)) < 1e-3        # 0.6 m is kept to it
    assert left(3.0).offset == free                                           # a guardrail past the shoulder
    assert left(0.5).offset == free                                           # in our path: a bridge, not a wall
    assert left(1.6, v_rel=-V + 5.0).offset == free                           # moving: a vehicle, not a wall
    # a barrier on the right does not limit a move to the left
    assert run(LaneNudge(), 8.0, tracks=truck('right', gap=1.2) + barrier(-1.6))[-1].offset == \
           run(LaneNudge(), 8.0, tracks=truck('right', gap=1.2))[-1].offset

  def test_a_barrier_counts_through_a_gap_in_its_returns(self):
    p = LaneNudge()
    run(p, 1.0, tracks=[SideTrack(900 + i, 10.0 + 8.0 * i, 1.6, -V, 1.6, 0.0, 50) for i in range(2)])
    assert run(p, 4.0, tracks=truck('right', gap=0.3))[-1].offset == 0.0  # seen within the last 5 s
    assert run(p, 6.0, tracks=truck('right', gap=0.3))[-1].offset > 0.2

  def test_one_thing_standing_alone_is_not_a_barrier(self):
    def left(tracks):
      return run(LaneNudge(), 8.0, tracks=truck('right', gap=0.3) + tracks)[-1]
    free = run(LaneNudge(), 8.0, tracks=truck('right', gap=0.3))[-1].offset
    alone = [SideTrack(900, 10.0, 1.3, -V, 1.3, 0.0, 50)]
    assert left(alone).offset == free and left(alone).wall_left == 99.0
    # as part of a barrier it counts: the nearest track of the row is the limit
    out = left(alone + [SideTrack(901 + i, 5.0 + 8.0 * i, 1.8, -V, 1.8, 0.0, 50) for i in range(3)])
    assert abs(out.wall_left - 1.3) < 1e-6 and out.offset == 0.0

  def test_a_barrier_stays_while_one_track_of_it_is_left(self):
    p = LaneNudge()
    run(p, 1.0, tracks=[SideTrack(900 + i, 10.0 + 8.0 * i, 1.6, -V, 1.6, 0.0, 50) for i in range(2)])
    out = run(p, 12.0, tracks=truck('right', gap=0.3) + [SideTrack(950, 10.0, 1.6, -V, 1.6, 0.0, 50)])[-1]
    assert out.offset == 0.0 and abs(out.wall_left - 1.6) < 1e-6

  def test_model_shift_does_not_reduce_the_nudge(self):
    p = LaneNudge()
    run(p, 3.0)
    out = run(p, 8.0, tracks=truck('right', gap=0.0), plan_y=np.full(33, -0.2))
    assert abs(out[-1].offset - CAP_LARGE) < 1e-3

  def test_guardrail_ghosts_are_ignored(self):
    assert run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3))[-1].offset > 0.2
    near_edge = {'right_edge': np.full(33, 1.8 + 0.3)}
    assert run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3), **near_edge)[-1].offset > 0.2
    out = run(LaneNudge(), 6.0, tracks=ghost('right', beyond_edge=0.7))
    assert out[-1].offset == 0.0 and out[-1].gap_right == 99.0

  def test_ghost_on_the_far_side_does_not_block(self):
    out = run(LaneNudge(), 6.0, tracks=truck('left', gap=0.3) + ghost('right', beyond_edge=0.7))
    assert out[-1].offset < -0.2

  def test_unsure_road_edge_keeps_the_return(self):
    edge = {'right_edge': np.full(33, 1.8 + 0.2), 'edge_stds': (0.1, 2.0)}
    assert run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3), **edge)[-1].offset > 0.2

  def test_model_following_the_car_does_not_cancel_the_nudge(self):
    p = LaneNudge()
    run(p, 3.0)
    off = 0.0
    for _ in range(int(8.0 / DT)):
      off = p.update(inp(tracks=truck('right', gap=0.0), plan_y=np.full(33, -off))).offset
    assert off > CAP_LARGE - 0.02

  def test_moderate_curve_keeps_the_nudge(self):
    out = run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3), desired_curvature=1.5 / V ** 2)
    assert out[-1].offset > 0.2
    out = run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3), desired_curvature=2.3 / V ** 2)
    assert out[-1].offset == 0.0


if __name__ == "__main__":
  unittest.main()
