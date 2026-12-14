#!/usr/bin/env python3
"""Extract MRR detections and model context per route segment for the nudge.
usage: python -m bluepilot.tools.radar.nudge_extract ROUTE_DIR OUT_DIR [--jobs 24] [--min-speed 15]"""
import argparse
import glob
import os
from multiprocessing import Pool

import numpy as np

from openpilot.bluepilot.selfdrive.controls.radar.mrr_tracker import (FIRST_ADDR, N_MSGS, FRAME_BYTES, MrrDecoder,
                                                                       MrrTracker, _FIELDS, EXTRA_FIELDS)


BUS = 1
MOVING_ABS = 3.0
MAX_Y = 9.0
BOUNDARY = range(0x4E0, 0x4E8)


def seg_paths(route):
  segs = glob.glob(f'{route}/*--*/rlog.zst')
  return sorted(segs, key=lambda p: int(p.split('--')[-1].split('/')[0]))


def extract(args):
  path, out_dir, min_speed = args
  from openpilot.tools.lib.logreader import LogReader
  name = path.split('/')[-2]
  out = os.path.join(out_dir, name + '.npz')
  if os.path.exists(out):
    return name, 'cached'
  dec = MrrDecoder(_FIELDS + EXTRA_FIELDS)
  frames = np.zeros((N_MSGS, FRAME_BYTES), dtype=np.uint8)
  trigger = FIRST_ADDR + N_MSGS - 1
  v_ego = 0.0
  dets, rows, lines, boundary = [], [], [], 0
  tracker = MrrTracker(BUS)
  tracks = []
  cs = cc = mdsp = None
  t0 = None
  try:
    for m in LogReader(path):
      try:
        w = m.which()
      except Exception:
        continue
      t = m.logMonoTime
      if t0 is None:
        t0 = t
      if w == 'carState':
        cs = m.carState
        v_ego = cs.vEgo
      elif w == 'carControl':
        cc = m.carControl
      elif w == 'modelDataV2SP':
        mdsp = m.modelDataV2SP
      elif w == 'can':
        for c in m.can:
          if c.src == BUS and 0 <= c.address - FIRST_ADDR < N_MSGS:
            k = c.address - FIRST_ADDR
            frames[k, :] = 0
            dat = bytes(c.dat)
            frames[k, :len(dat)] = np.frombuffer(dat, dtype=np.uint8)[:FRAME_BYTES]
            if tracker.update([(t, [(c.address, dat, c.src)])]):
              if v_ego > min_speed:
                for s in tracker.side_tracks:
                  if abs(v_ego + s.vRel) > MOVING_ABS and abs(s.yRel) < MAX_Y and s.dRel < 80:
                    tracks.append(((t - t0) / 1e9, s.trackId, s.dRel, s.yRel, s.yNear, s.vRel, s.amp, s.age))
            if c.address == trigger and v_ego > min_speed:
              v = dec.decode(frames)
              ok = (v['VALID_LEVEL'] > 0) & (v['SCAN_INDEX_2LSB'] == v['SCAN_INDEX_2LSB'][0])
              r, az, rr, amp = v['RANGE'][ok], v['AZIMUTH'][ok], v['RANGE_RATE'][ok], v['AMPLITUDE'][ok]
              d, y = np.cos(az) * r, np.sin(az) * r
              v_abs = v_ego + rr / np.maximum(np.cos(az), 0.3)
              keep = (np.abs(v_abs) > MOVING_ABS) & (np.abs(y) < MAX_Y) & (d > 0.5) & (d < 80)
              n = int(keep.sum())
              if n:
                dets.append(np.stack([np.full(n, (t - t0) / 1e9), d[keep], y[keep], rr[keep], amp[keep], v_abs[keep]], 1))
          elif c.address in BOUNDARY and v_ego > 5 and any(c.dat):
            boundary += 1
      elif w == 'modelV2' and cs is not None and v_ego > min_speed:
        md = m.modelV2
        ll = np.array([list(l.y) for l in md.laneLines] + [list(e.y) for e in md.roadEdges], dtype=np.float32)
        if ll.shape != (6, 33):
          continue
        pos_y = np.array(md.position.y, dtype=np.float32)
        if len(pos_y) != 33:
          continue
        lcs = int(md.meta.laneChangeState.raw) if hasattr(md.meta.laneChangeState, 'raw') else int(md.meta.laneChangeState)
        rows.append([(t - t0) / 1e9, v_ego, float(cs.leftBlindspot), float(cs.rightBlindspot), float(cs.leftBlinker),
                     float(cs.rightBlinker), float(cs.steeringPressed), float(cc.latActive) if cc is not None else 0.0, lcs,
                     *list(md.laneLineProbs), *list(md.laneLineStds)[:4],
                     float(mdsp.blendfulTrust) if mdsp is not None else -1.0,
                     float(mdsp.blendfulCurvature) if mdsp is not None else 0.0,
                     float(md.action.desiredCurvature)])
        lines.append(np.concatenate([ll, pos_y[None]], 0))
  except Exception as e:
    if not rows:
      return name, f'error {e!r}'
  np.savez_compressed(out, dets=np.concatenate(dets).astype(np.float32) if dets else np.zeros((0, 6), np.float32),
                      rows=np.array(rows, dtype=np.float64).reshape(-1, len(ROW_COLS)), lines=np.array(lines, dtype=np.float32).reshape(-1, 7, 33),
                      boundary=boundary, tracks=np.array(tracks, dtype=np.float64).reshape(-1, 8))
  return name, f'{len(rows)} frames, {sum(len(x) for x in dets)} moving dets, boundary {boundary}'


ROW_COLS = ('t', 'v', 'lbs', 'rbs', 'lblink', 'rblink', 'steer', 'lat', 'lcs',
            'p0', 'p1', 'p2', 'p3', 's0', 's1', 's2', 's3', 'trust', 'bcurv', 'dcurv')


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument('route')
  ap.add_argument('out')
  ap.add_argument('--jobs', type=int, default=24)
  ap.add_argument('--min-speed', type=float, default=15.0)
  a = ap.parse_args()
  os.makedirs(a.out, exist_ok=True)
  with Pool(a.jobs) as p:
    for name, msg in p.imap_unordered(extract, [(s, a.out, a.min_speed) for s in seg_paths(a.route)]):
      print(name, msg, flush=True)


if __name__ == '__main__':
  main()
