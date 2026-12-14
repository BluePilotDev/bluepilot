#!/usr/bin/env python3
"""Replay the in-lane nudge over logged routes, as radard_bp runs it.
usage: python -m bluepilot.tools.radar.nudge_replay OUT_DIR ROUTE_DIR [ROUTE_DIR ...] [--jobs 8]"""
import argparse
import glob
import os
from multiprocessing import Pool

import numpy as np

from openpilot.bluepilot.selfdrive.controls.radar.mrr_tracker import MrrTracker
from openpilot.bluepilot.selfdrive.controls.radar.lane_nudge import LaneNudge, car_width, inputs_from_msgs

BUS = 1
COLS = ('t', 'v', 'offset', 'target', 'side', 'state', 'gate', 'gap_l', 'gap_r', 'large_l', 'large_r', 'room',
        'lbs', 'rbs', 'lat', 'seg')


def seg_paths(route):
  segs = glob.glob(f'{route}/*--*/rlog.zst')
  return sorted(segs, key=lambda p: int(p.split('--')[-1].split('/')[0]))


def replay_route(args):
  route, out_dir = args
  from openpilot.tools.lib.logreader import LogReader
  rid = route.rstrip('/').split('_')[-1]
  out = os.path.join(out_dir, rid + '.npz')
  if os.path.exists(out):
    return rid, 'cached'
  tracker = None  # built at carParams: the platform gives the radar's left / right
  policy = LaneNudge()
  latest = {}
  rows = []
  t0 = None
  for p in seg_paths(route):
    segn = int(p.split('--')[-1].split('/')[0])
    try:
      for m in LogReader(p):
        try:
          w = m.which()
        except Exception:
          continue
        if t0 is None:
          t0 = m.logMonoTime
        if w == 'carParams' and tracker is None:
          tracker = MrrTracker(BUS, str(m.carParams.carFingerprint))
          policy.car_width = car_width(m.carParams.carFingerprint)
        elif w == 'can' and tracker is not None and 'carState' in latest:
          cs = latest['carState']
          tracker.update([(m.logMonoTime, [(c.address, bytes(c.dat), c.src) for c in m.can if c.src == BUS])],
                         cs.vEgo, cs.yawRate, str(cs.gearShifter) == 'reverse')
        elif w in ('carState', 'carControl', 'modelDataV2SP'):
          latest[w] = getattr(m, w)
        elif w == 'modelV2' and 'carState' in latest and tracker is not None:
          latest['modelV2'] = m.modelV2
          tracker.cycle()
          inp = inputs_from_msgs(latest['carState'], latest.get('carControl'), m.modelV2, latest.get('modelDataV2SP'),
                                 tracker.side_tracks, tracker.ready)
          o = policy.update(inp)
          cs = latest['carState']
          rows.append(((m.logMonoTime - t0) / 1e9, cs.vEgo, o.offset, o.target, o.threat_side, o.state, o.gate, o.gap_left,
                       o.gap_right, o.large_left, o.large_right, o.room, cs.leftBlindspot, cs.rightBlindspot,
                       inp.lat_active, segn))
    except Exception as e:
      print(rid, segn, repr(e)[:100], flush=True)
  arr = np.array(rows, dtype=np.float64).reshape(-1, len(COLS))
  np.savez_compressed(out, rows=arr)
  return rid, f'{len(arr)} frames'


def events(rows, min_offset=0.05):
  """Contiguous stretches with |offset| > min_offset -> list of (start_idx, end_idx, side, peak)."""
  on = np.abs(rows[:, 2]) > min_offset
  ev = []
  i = 0
  while i < len(on):
    if on[i]:
      j = i
      while j < len(on) and on[j]:
        j += 1
      seg = rows[i:j]
      ev.append((i, j, int(np.sign(seg[np.argmax(np.abs(seg[:, 2])), 2])), float(np.max(np.abs(seg[:, 2])))))
      i = j
    else:
      i += 1
  return ev


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument('out')
  ap.add_argument('routes', nargs='+')
  ap.add_argument('--jobs', type=int, default=8)
  a = ap.parse_args()
  os.makedirs(a.out, exist_ok=True)
  with Pool(a.jobs) as p:
    for rid, msg in p.imap_unordered(replay_route, [(r, a.out) for r in a.routes]):
      print(rid, msg, flush=True)


if __name__ == '__main__':
  main()
