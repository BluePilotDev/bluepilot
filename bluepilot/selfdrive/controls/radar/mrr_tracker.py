"""Side tracks for the in-lane nudge from the CAN FD front radar (the Delphi MRR on the radar bus of a CAN-FD Ford).

opendbc's RadarFrontEnd (opendbc/sunnypilot/car/ford/bluepilot/radar_canfd.py) turns the radar's frames into each scan's
detections: the range rate unfolded, the side as the car's left / right on this platform, nothing in Reverse or from a
frozen scan. Ford Radar Leads reads the radar through the same front end. This file groups those detections into
objects and tracks them, keeping what the nudge needs of each: its return nearest our centerline."""
from dataclasses import dataclass

import numpy as np

from opendbc.sunnypilot.car.ford.bluepilot.radar_canfd import DT_SCAN, RadarFrontEnd, Scan
from openpilot.bluepilot.selfdrive.controls.radar.lane_nudge import SideTrack

RAW_ID_BASE = 1_000_000


@dataclass
class RawTrack:
  """What radard needs from a radar point (duck-types structs.RadarData.RadarPoint)."""
  trackId: int
  dRel: float
  yRel: float
  vRel: float
  measured: bool = True


class MrrTracker:
  DT = DT_SCAN
  MAX_Y = 12.0
  MIN_D, MAX_D = 1.0, 200.0
  MERGE_D, MERGE_Y, MERGE_V = 2.5, 1.5, 1.0
  GATE_D, GATE_D_FRAC, GATE_Y, GATE_V = 3.0, 0.03, 1.5, 1.5
  ALPHA_D, ALPHA_Y, ALPHA_V = 0.5, 0.3, 0.3
  ALPHA_AMP = 0.2
  CONFIRM_HITS, CONFIRM_WINDOW = 6, 10
  MAX_MISSES = 10
  SILENT_CYCLES = 10  # policy frames (20 Hz) without a scan before the radar counts as silent: 0.5 s

  # one row per track: everything the tracker keeps of it, so a track is dropped or added in one place
  TRACK = np.dtype([('d', 'f8'), ('y', 'f8'), ('v', 'f8'),      # m ahead, m left-positive, m/s relative
                    ('id', 'i8'),
                    ('hits', '?', (CONFIRM_WINDOW,)),            # whether each of the last scans saw it
                    ('misses', 'i8'), ('confirmed', '?'),
                    ('y_near', 'f8'), ('amp', 'f8'), ('age', 'i8')])  # nearest return to our centerline, dBsm, scans

  def __init__(self, bus: int, platform: str | None = None):
    self.bus = bus
    # the radar's frames into detections; platform (CP.carFingerprint) gives the side's sign where Ford's records have
    # it, and the front end learns it on the drive where they don't
    self.front = RadarFrontEnd(platform, amplitude=True)
    self.last_scan: Scan | None = None  # the latest scan's detections (the tools read them)
    self.next_id = RAW_ID_BASE
    self.scanned = False  # a scan ended since the last cycle()
    self.quiet = self.SILENT_CYCLES  # cycles in a row without a scan (none has come yet)
    self.silent = True  # no scan for SILENT_CYCLES cycles, or none yet: no tracks
    self.clear()

  def clear(self) -> None:
    """Drop every track. trackIds are never reused."""
    self.t = np.zeros(0, dtype=self.TRACK)
    self.tracks: list[RawTrack] = []
    self.side_tracks: list[SideTrack] = []

  @property
  def ready(self) -> bool:
    """The radar's detections can be used: it is sending scans, its side is known and it is not in Reverse or frozen.
    False: no tracks."""
    return not self.silent and self.front.orientation is not None and not self.front.unavailable

  def cycle(self) -> None:
    """Call once per policy frame (20 Hz), after that frame's CAN went through update(). A radar that stops sending
    ends no scan, so update() alone would leave the last tracks standing beside the car: after SILENT_CYCLES frames
    without a scan the tracks are dropped and ready is False, until a scan comes again."""
    self.quiet = 0 if self.scanned else self.quiet + 1
    self.scanned = False
    if self.quiet < self.SILENT_CYCLES:
      self.silent = False
    elif not self.silent:
      self.silent = True
      self.clear()

  def detections(self, scan: Scan) -> np.ndarray:
    """(N, 4) [d, y, rangeRate, amplitude] of a scan's detections inside the field kept."""
    d, y = scan.d, scan.y
    keep = (d > self.MIN_D) & (d < self.MAX_D) & (np.abs(y) < self.MAX_Y)
    if not keep.any():
      return np.zeros((0, 4))
    amp = scan.amplitude if scan.amplitude is not None else np.zeros(len(d))
    return np.stack([d[keep], y[keep], scan.rate[keep], amp[keep]], axis=1)

  def objects(self, dets: np.ndarray) -> np.ndarray:
    if len(dets) == 0:
      return np.zeros((0, 5))
    md, my, mv = self.MERGE_D, self.MERGE_Y, self.MERGE_V
    objs: list[list[float]] = []
    for d, y, v, a in sorted(dets.tolist()):
      for o in objs:
        if abs(d - o[4]) < md and abs(y - o[5]) < my and abs(v - o[6]) < mv:
          o[0] += d
          o[1] += y
          o[2] += v
          o[3] += 1
          o[4], o[5], o[6] = o[0] / o[3], o[1] / o[3], o[2] / o[3]
          if abs(y) < abs(o[7]):
            o[7] = y
          o[8] = max(o[8], a)
          break
      else:
        objs.append([d, y, v, 1, d, y, v, y, a])
    return np.array([o[4:9] for o in objs]).reshape(-1, 5)

  def step(self, objs: np.ndarray, dt: float = DT) -> None:
    """One scan's objects, (N, 5) [d, y, v, y_near, amplitude] from objects(), into the tracks."""
    t = self.t
    nt = len(t)
    t['d'] += t['v'] * dt  # predict over dt: the real gap, longer after a dropped scan
    t['age'] += 1
    assigned_obj = np.full(nt, -1)
    if nt and len(objs):
      gd = self.GATE_D + self.GATE_D_FRAC * np.abs(t['d'][:, None])
      ed = np.abs(objs[None, :, 0] - t['d'][:, None]) / gd
      ey = np.abs(objs[None, :, 1] - t['y'][:, None]) / self.GATE_Y
      ev = np.abs(objs[None, :, 2] - t['v'][:, None]) / self.GATE_V
      ok = (ed < 1) & (ey < 1) & (ev < 1)
      cost = np.where(ok, ed ** 2 + ey ** 2 + ev ** 2, np.inf)
      ti, oi = np.nonzero(ok)
      order = np.argsort(cost[ti, oi])
      used_obj = np.zeros(len(objs), dtype=bool)
      for k in order:
        i, o = ti[k], oi[k]
        if assigned_obj[i] < 0 and not used_obj[o]:
          assigned_obj[i] = o
          used_obj[o] = True
    hit = assigned_obj >= 0
    if hit.any():
      z = objs[assigned_obj[hit]]
      for name, col, alpha in (('d', 0, self.ALPHA_D), ('y', 1, self.ALPHA_Y), ('v', 2, self.ALPHA_V),
                               ('y_near', 3, self.ALPHA_Y), ('amp', 4, self.ALPHA_AMP)):
        t[name][hit] += alpha * (z[:, col] - t[name][hit])
    t['hits'] = np.concatenate([t['hits'][:, 1:], hit[:, None]], axis=1)
    t['misses'] = np.where(hit, 0, t['misses'] + 1)
    t['confirmed'] |= t['hits'].sum(axis=1) >= self.CONFIRM_HITS
    t = t[t['misses'] < self.MAX_MISSES]

    new = np.ones(len(objs), dtype=bool)
    new[assigned_obj[hit]] = False
    k = int(new.sum())
    if k:
      born = np.zeros(k, dtype=self.TRACK)
      o = objs[new]
      born['d'], born['y'], born['v'], born['y_near'], born['amp'] = o[:, 0], o[:, 1], o[:, 2], o[:, 3], o[:, 4]
      born['id'] = np.arange(self.next_id, self.next_id + k)
      born['hits'][:, -1] = True
      t = np.concatenate([t, born])
      self.next_id += k
    self.t = t

  def update(self, can_packets, v_ego: float = 0.0, yaw_rate: float | None = None, reverse: bool = False) -> bool:
    """CAN batches in; True when a scan ended. v_ego m/s, yaw_rate rad/s left-positive and reverse are the car's, for
    the unfold, the side check and the Reverse guard."""
    scan_done = False
    for _, frames in can_packets:
      for addr, dat, src in frames:
        if src != self.bus or not self.front.frame(addr, dat):
          continue
        scan_done = self.scanned = True
        self.last_scan = self.front.scan(v_ego, yaw_rate, reverse)
        if self.last_scan is None:  # the side isn't known, Reverse, or a frozen scan: no tracks carry over
          self.clear()
        else:
          self.step(self.objects(self.detections(self.last_scan)), self.last_scan.dt)
    if not scan_done:
      return False
    seen = self.t[self.t['confirmed']]
    self.tracks = [RawTrack(int(r['id']), float(r['d']), float(r['y']), float(r['v'])) for r in seen]
    self.side_tracks = [SideTrack(int(r['id']), float(r['d']), float(r['y']), float(r['v']), float(r['y_near']), float(r['amp']),
                                  int(r['age'])) for r in seen]
    return True
