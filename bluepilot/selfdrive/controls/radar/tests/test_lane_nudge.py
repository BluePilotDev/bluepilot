"""BluePilot: in-lane nudge policy (lane_nudge.py)."""
import unittest
from typing import Any
import numpy as np

from openpilot.bluepilot.selfdrive.controls.radar.lane_nudge import (LaneNudge, Inputs, STATE_BLOCKED, STATE_HOLD, GATE_BLINKER, GATE_RADAR,
                                                                      CAP_LARGE, CAP_CAR, CAR_WIDTH, ROOM_MARGIN, DT)
from openpilot.bluepilot.selfdrive.controls.radar.mrr_tracker import SideTrack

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
          'right_blinker': False, 'steering_pressed': False, 'lat_active': True, 'lane_change': False, 'blendful_trust': 0.95}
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
    assert out[-1].offset > 0.2 and out[-1].threat_side == 2 and out[-1].large_right
    assert max(np.diff([o.offset for o in out])) <= 0.10 * DT + 1e-9

  def test_truck_on_the_left_moves_us_right(self):
    out = run(LaneNudge(), 6.0, tracks=truck('left', gap=0.3))
    assert out[-1].offset < -0.2 and out[-1].threat_side == 1

  def test_line_hugging_car_nudges_less_than_a_truck(self):
    out = run(LaneNudge(), 6.0, tracks=car('right', gap=0.1))[-1]
    assert 0.1 < out.offset <= CAP_CAR + 1e-9 and out.threat_side == 2 and not out.large_right
    assert run(LaneNudge(), 6.0, tracks=car('left', gap=0.1))[-1].offset < -0.1

  def test_centered_cars_and_distant_trucks_do_not_nudge(self):
    assert run(LaneNudge(), 6.0, tracks=car('right', gap=0.85))[-1].offset == 0.0
    assert run(LaneNudge(), 6.0, tracks=truck('right', gap=1.7))[-1].offset == 0.0
    assert run(LaneNudge(), 6.0, tracks=truck('right', gap=1.0))[-1].offset > 0.1
    assert run(LaneNudge(), 6.0, tracks=car('right', gap=1.0))[-1].offset == 0.0

  def test_stationary_and_oncoming_are_ignored(self):
    assert run(LaneNudge(), 6.0, tracks=truck('right', gap=0.2, v_rel=-V))[-1].offset == 0.0
    assert run(LaneNudge(), 6.0, tracks=truck('left', gap=0.2, v_rel=-2 * V))[-1].offset == 0.0

  def test_lead_truck_in_our_lane_is_ignored(self):
    lead = [SideTrack(900 + i, 15.0 + 3 * i, -0.8, -2.0, -1.5, 0.0, 50) for i in range(6)]
    assert run(LaneNudge(), 6.0, tracks=lead)[-1].offset == 0.0

  def test_blocked_when_the_other_side_is_occupied(self):
    out = run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3) + car('left', gap=0.8))
    assert out[-1].offset == 0.0 and out[-1].state == STATE_BLOCKED
    out = run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3), left_blindspot=True)
    assert out[-1].offset == 0.0

  def test_blind_spot_holds_after_the_radar_loses_it_then_releases(self):
    p = LaneNudge()
    peak = run(p, 6.0, tracks=truck('right', gap=0.3))[-1].offset
    held = run(p, 5.0, tracks=[], right_blindspot=True)
    assert held[-1].state == STATE_HOLD and abs(held[-1].offset - peak) < 1e-6
    rel = run(p, 8.0, tracks=[], right_blindspot=False)
    assert rel[int(0.9 / DT)].offset == peak
    assert rel[-1].offset == 0.0
    assert min(np.diff([o.offset for o in rel])) >= -0.07 * DT - 1e-9

  def test_gates(self):
    p = LaneNudge()
    run(p, 6.0, tracks=truck('right', gap=0.3))
    out = run(p, 6.0, tracks=truck('right', gap=0.3), right_blinker=True)
    assert out[0].gate == GATE_BLINKER and out[-1].offset == 0.0
    for kw in ({'lat_active': False}, {'v_ego': 15.0}, {'lane_change': True}, {'line_probs': (0.2, 0.9)},
               {'blendful_trust': 0.1}, {'steering_pressed': True}, {'desired_curvature': 2.3 / V ** 2}):
      assert run(LaneNudge(), 6.0, tracks=truck('right', gap=0.3), **kw)[-1].offset == 0.0, kw

  def test_no_nudge_while_the_radars_side_is_not_known(self):
    p = LaneNudge()
    o = run(p, 6.0, tracks=truck('right'), radar_ok=False)[-1]
    assert o.offset == 0.0 and o.gate == GATE_RADAR
    o = run(p, 6.0, tracks=truck('right'))[-1]  # known from here on: the nudge starts
    assert o.offset > 0.1

  def test_narrow_lane_limits_the_nudge(self):
    lane_w = 3.0
    out = run(LaneNudge(), 8.0, tracks=truck('right', gap=0.0, lane_w=lane_w), lane_w=lane_w)
    room = (lane_w - CAR_WIDTH) / 2 - ROOM_MARGIN
    assert abs(out[-1].offset - min(room, CAP_LARGE)) < 1e-3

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
