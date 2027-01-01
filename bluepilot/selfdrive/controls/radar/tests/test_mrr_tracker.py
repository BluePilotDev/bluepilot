"""BluePilot: the in-lane nudge's side tracker (mrr_tracker.py) on the CAN FD radar's frames, read through opendbc's
RadarFrontEnd: the range rate unfolded, the side as this platform's left / right, nothing before the side is known."""
import unittest
import math

import numpy as np
from opendbc.can.packer import CANPacker
from opendbc.car.ford.values import CAR, RADAR
from opendbc.sunnypilot.car.ford.bluepilot import radar_canfd as rc

from openpilot.bluepilot.selfdrive.controls.radar.mrr_tracker import MrrTracker, RAW_ID_BASE

BUS = 1
SPAN = 35.5742  # m/s, a Doppler coverage the radar sends (0x1A3): the range rate comes folded into [-23, SPAN - 23)
packer = CANPacker(RADAR.DELPHI_MRR_CANFD)
SLOTS = [(i, j) for i in range(1, rc.N_FRAMES + 1) for j in range(1, (rc.SLOTS if i < rc.N_FRAMES else 2) + 1)]
F150 = CAR.FORD_F_150_MK14         # Ford's records: a positive raw azimuth is to the left
ESCAPE = CAR.FORD_ESCAPE_MK4_5     # ...to the right
EXPEDITION = CAR.FORD_EXPEDITION_MK4  # no record: the side is learned on the drive


SPANS = (30.95, 36.71, 29.82, 35.58)  # m/s, the spans the radar cycles through from scan to scan


def fold(rate, span=SPAN):
  """A true range rate as the radar sends it."""
  return (rate + 23.0) % span - 23.0


def scan_frames(dets, scan_index, nanos, span=SPAN):
  """dets: [(d, y, true range rate)], y left-positive on an F-150 -> one scan's frames: the 22 detection frames, then
  the 0x1A0 header (the scan index) and 0x1A3 (the span), which ends the scan."""
  vals = {i: {} for i in range(1, rc.N_FRAMES + 1)}
  for (i, j) in SLOTS:
    vals[i][f"CAN_DET_VALID_LEVEL_{i:02d}_{j:02d}"] = 0
  for (i, j), (d, y, rr) in zip(SLOTS, dets, strict=False):
    k = f"{i:02d}_{j:02d}"
    vals[i].update({f"CAN_DET_VALID_LEVEL_{k}": 1, f"CAN_DET_RANGE_{k}": math.hypot(d, y),
                    f"CAN_DET_AZIMUTH_{k}": math.atan2(y, d), f"CAN_DET_RANGE_RATE_{k}": fold(rr, span)})
  frames = [packer.make_can_msg(f"MRR_Detection_{i:03d}", BUS, vals[i]) for i in range(1, rc.N_FRAMES + 1)]
  frames.append(packer.make_can_msg("MRR_Header_InformationDetections", BUS, {"CAN_SCAN_INDEX": scan_index}))
  frames.append(packer.make_can_msg("MRR_Header_SensorCoverage", BUS, {"CAN_DOPPLER_COVERAGE": span}))
  return [(nanos, [(a, d, b) for a, d, b in frames])]


def run(tr, scans, v_ego, **kw):
  out = []
  for n, dets in enumerate(scans):
    assert tr.update(scan_frames(dets, n + 1, int(n * 5e7)), v_ego, **kw)
    tr.cycle()
    out.append(list(tr.tracks))
  return out


class TestMrrTracker(unittest.TestCase):
  def test_parse_round_trip(self):
    tr = MrrTracker(BUS, F150)
    tr.update(scan_frames([(60.0, 1.2, -5.0), (30.0, -2.0, -5.0)], 1, 0), 5.0)
    assert tr.last_scan is not None
    dets = tr.detections(tr.last_scan)
    got = sorted(map(tuple, np.round(dets[:, :3], 1)))
    assert got == [(30.0, -2.0, -5.0), (60.0, 1.2, -5.0)]
    assert dets.shape[1] == 4

  def test_stopped_car_is_confirmed_and_keeps_its_id_through_dropouts(self):
    rng = np.random.default_rng(0)
    scans = []
    for n in range(60):
      d = 130.0 - 15.0 * 0.05 * n
      car = [] if n % 3 == 2 else [(d + rng.normal(0, 0.2), 0.3 + rng.normal(0, 0.1), -15.0)]
      scans.append(car)
    out = run(MrrTracker(BUS, F150), scans, 15.0)
    assert not out[3]
    ids = {t.trackId for frame in out[10:] for t in frame}
    assert len(ids) == 1 and min(ids) >= RAW_ID_BASE
    last = out[-1][0]
    assert abs(last.vRel + 15.0) < 0.3 and abs(last.dRel - (130.0 - 15.0 * 0.05 * 59)) < 1.5

  def test_one_scan_clutter_is_never_reported(self):
    rng = np.random.default_rng(1)
    scans = [[(rng.uniform(5, 150), rng.uniform(-10, 10), rng.uniform(-20, 10)) for _ in range(40)] for _ in range(40)]
    out = run(MrrTracker(BUS, F150), scans, 20.0)
    assert sum(len(f) for f in out) == 0

  def test_two_cars_side_by_side_are_two_tracks(self):
    scans = [[(50.0 - 0.1 * n, 0.0, -2.0), (50.0 - 0.1 * n, 3.6, -2.0)] for n in range(20)]
    out = run(MrrTracker(BUS, F150), scans, 20.0)
    assert len(out[-1]) == 2
    assert sorted(round(t.yRel) for t in out[-1]) == [0, 4]

  def test_detections_of_one_car_merge_into_one_track(self):
    scans = [[(40.0, 0.0, -1.0), (41.5, 0.6, -1.1), (40.8, -0.7, -0.9)] for _ in range(15)]
    out = run(MrrTracker(BUS, F150), scans, 20.0)
    assert len(out[-1]) == 1

  def test_a_standing_object_at_highway_speed_is_tracked_as_standing(self):
    """At 30 m/s a guard rail post closes at 30 m/s, past the folded window: the radar sends about +5.6 m/s, which
    read as sent is a vehicle pulling away. Unfolded it is standing, and the nudge's speed filter drops it."""
    v_ego = 30.0
    scans = [[(40.0 - v_ego * 0.05 * n, 3.0, -v_ego * math.cos(math.atan2(3.0, 40.0 - v_ego * 0.05 * n)))] for n in range(14)]
    assert fold(-v_ego) > 5.0
    out = run(MrrTracker(BUS, F150), scans, v_ego)
    assert out[-1], "the post is tracked"
    assert all(abs(t.vRel + v_ego) < 2.0 for t in out[-1])

  def test_the_side_is_the_platforms(self):
    """A truck on the left of an F-150 and the same frames on an Escape, whose radar counts the other way."""
    scans = [[(12.0, 3.6, 0.0)] for _ in range(15)]
    left = run(MrrTracker(BUS, F150), scans, 25.0)[-1]
    right = run(MrrTracker(BUS, ESCAPE), scans, 25.0)[-1]
    assert len(left) == 1 and len(right) == 1
    assert left[0].yRel > 3.0 and right[0].yRel < -3.0

  def test_no_tracks_until_the_side_is_known(self):
    tr = MrrTracker(BUS, EXPEDITION)
    out = run(tr, [[(12.0, 3.6, 0.0)] for _ in range(15)], 25.0)
    assert not tr.ready
    assert sum(len(f) for f in out) == 0

  def test_no_tracks_in_reverse_and_none_carried_over(self):
    tr = MrrTracker(BUS, F150)
    scans = [[(12.0, 3.6, 0.0)] for _ in range(15)]
    assert run(tr, scans, 25.0)[-1] and tr.ready
    assert tr.update(scan_frames(scans[0], 16, 0), 0.0, reverse=True)
    assert not tr.ready and not tr.tracks and not tr.side_tracks

  def test_a_silent_radar_drops_its_tracks(self):
    """The radar stops sending beside a truck: other CAN still arrives, no scan ends. The truck's track must not stand
    there for the nudge to hold on to."""
    tr = MrrTracker(BUS, F150)
    scans = [[(12.0, 3.6, 0.0)] for _ in range(15)]
    assert run(tr, scans, 25.0)[-1] and tr.ready and tr.side_tracks
    for n in range(MrrTracker.SILENT_CYCLES):
      assert tr.ready, n  # a late scan or two is not silence
      assert not tr.update([(0, [(0x415, b"\x00" * 8, 0)])], 25.0)
      tr.cycle()
    assert not tr.ready and not tr.tracks and not tr.side_tracks
    assert run(tr, scans, 25.0)[-1] and tr.ready  # it sends again: tracks again

  def test_not_ready_before_the_first_scan(self):
    tr = MrrTracker(BUS, F150)
    assert not tr.ready
    tr.cycle()
    assert not tr.ready

  def test_a_dropped_scan_is_predicted_over_its_real_gap(self):
    tr = MrrTracker(BUS, F150)
    d = lambda n: 80.0 - 10.0 * 0.05 * n  # noqa: E731
    for n in range(12):
      tr.update(scan_frames([(d(n), 0.0, -10.0)], n + 1, 0), 10.0)
    tid = tr.tracks[0].trackId
    tr.update(scan_frames([(d(14), 0.0, -10.0)], 15, 0), 10.0)  # scans 13 and 14 never came
    assert tr.last_scan is not None and tr.last_scan.dt == 3 * 0.05
    assert [t.trackId for t in tr.tracks] == [tid]
    assert abs(tr.tracks[0].dRel - d(14)) < 0.3


if __name__ == "__main__":
  unittest.main()
