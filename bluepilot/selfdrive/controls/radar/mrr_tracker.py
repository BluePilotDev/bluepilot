"""Side tracks for the in-lane nudge from the CAN FD front radar (the Delphi MRR on the radar bus of a CAN-FD Ford).

opendbc's RadarFrontEnd (opendbc/sunnypilot/car/ford/bluepilot/radar_canfd.py) turns the radar's frames into each scan's
detections: the range rate unfolded, the side as the car's left / right on this platform, nothing in Reverse or from a
frozen scan. Ford Radar Leads reads the radar through the same front end. This file groups those detections into
objects and tracks them, keeping what the nudge needs of each: its return nearest our centerline."""
from dataclasses import dataclass

import numpy as np

from opendbc.sunnypilot.car.ford.bluepilot.radar_canfd import DT_SCAN, RadarFrontEnd, Scan

RAW_ID_BASE = 1_000_000


@dataclass
class SideTrack:
  """A confirmed track plus what the nudge needs. y is left-positive; y_near is the detection nearest our centerline."""
  trackId: int
  dRel: float
  yRel: float
  vRel: float
  yNear: float
  amp: float
  age: int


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

  def __init__(self, bus: int, platform: str | None = None):
    self.bus = bus
    # the radar's frames into detections; platform (CP.carFingerprint) gives the side's sign where Ford's records have
    # it, and the front end learns it on the drive where they don't
    self.front = RadarFrontEnd(platform, amplitude=True)
    self.last_scan: Scan | None = None  # the latest scan's detections (the tools read them)
    self.next_id = RAW_ID_BASE
    self.clear()

  def clear(self) -> None:
    """Drop every track. trackIds are never reused."""
    self.state = np.zeros((0, 3))
    self.ids = np.zeros(0, dtype=np.int64)
    self.hits = np.zeros((0, self.CONFIRM_WINDOW), dtype=bool)
    self.misses = np.zeros(0, dtype=np.int64)
    self.confirmed = np.zeros(0, dtype=bool)
    self.extra = np.zeros((0, 3))
    self.tracks: list[RawTrack] = []
    self.side_tracks: list[SideTrack] = []

  @property
  def ready(self) -> bool:
    """The radar's detections can be used: its side is known and it is not in Reverse or frozen. False: no tracks."""
    return self.front.orientation is not None and not self.front.unavailable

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
    if dets.shape[1] == 3:
      dets = np.column_stack([dets, np.zeros(len(dets))])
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
    nt = len(self.state)
    pred = self.state.copy()
    pred[:, 0] += pred[:, 2] * dt  # dt: the real gap, longer after a dropped scan
    assigned_obj = np.full(nt, -1)
    if nt and len(objs):
      gd = self.GATE_D + self.GATE_D_FRAC * np.abs(pred[:, 0:1])
      ed = np.abs(objs[None, :, 0] - pred[:, 0:1]) / gd
      ey = np.abs(objs[None, :, 1] - pred[:, 1:2]) / self.GATE_Y
      ev = np.abs(objs[None, :, 2] - pred[:, 2:3]) / self.GATE_V
      ok = (ed < 1) & (ey < 1) & (ev < 1)
      cost = np.where(ok, ed ** 2 + ey ** 2 + ev ** 2, np.inf)
      ti, oi = np.nonzero(ok)
      order = np.argsort(cost[ti, oi])
      used_obj = np.zeros(len(objs), dtype=bool)
      for k in order:
        t, o = ti[k], oi[k]
        if assigned_obj[t] < 0 and not used_obj[o]:
          assigned_obj[t] = o
          used_obj[o] = True
    hit = assigned_obj >= 0
    new_state = pred
    extra = self.extra.copy()
    extra[:, 2] += 1
    if hit.any():
      z = objs[assigned_obj[hit]]
      p = pred[hit]
      new_state[hit, 0] = p[:, 0] + self.ALPHA_D * (z[:, 0] - p[:, 0])
      new_state[hit, 1] = p[:, 1] + self.ALPHA_Y * (z[:, 1] - p[:, 1])
      new_state[hit, 2] = p[:, 2] + self.ALPHA_V * (z[:, 2] - p[:, 2])
      if z.shape[1] >= 5:
        e = extra[hit]
        extra[hit, 0] = e[:, 0] + self.ALPHA_Y * (z[:, 3] - e[:, 0])
        extra[hit, 1] = e[:, 1] + self.ALPHA_AMP * (z[:, 4] - e[:, 1])
    self.extra = extra
    self.hits = np.concatenate([self.hits[:, 1:], hit[:, None]], axis=1) if nt else self.hits
    self.misses = np.where(hit, 0, self.misses + 1)
    self.state = new_state
    self.confirmed |= self.hits.sum(axis=1) >= self.CONFIRM_HITS
    alive = self.misses < self.MAX_MISSES
    self.state, self.ids, self.hits = self.state[alive], self.ids[alive], self.hits[alive]
    self.misses, self.confirmed = self.misses[alive], self.confirmed[alive]
    self.extra = self.extra[alive]
    new = np.ones(len(objs), dtype=bool)
    if nt and len(objs):
      new[assigned_obj[assigned_obj >= 0]] = False
    k = int(new.sum())
    if k:
      first = np.zeros((k, self.CONFIRM_WINDOW), dtype=bool)
      first[:, -1] = True
      self.state = np.concatenate([self.state, objs[new][:, :3]])
      self.ids = np.concatenate([self.ids, np.arange(self.next_id, self.next_id + k)])
      self.hits = np.concatenate([self.hits, first])
      self.misses = np.concatenate([self.misses, np.zeros(k, dtype=np.int64)])
      self.confirmed = np.concatenate([self.confirmed, np.zeros(k, dtype=bool)])
      o = objs[new]
      ex = np.zeros((k, 3))
      if o.shape[1] >= 5:
        ex[:, 0], ex[:, 1] = o[:, 3], o[:, 4]
      else:
        ex[:, 0] = o[:, 1]
      self.extra = np.concatenate([self.extra, ex])
      self.next_id += k

  def update(self, can_packets, v_ego: float = 0.0, yaw_rate: float | None = None, reverse: bool = False) -> bool:
    """CAN batches in; True when a scan ended. v_ego m/s, yaw_rate rad/s left-positive and reverse are the car's, for
    the unfold, the side check and the Reverse guard."""
    scan_done = False
    for _, frames in can_packets:
      for addr, dat, src in frames:
        if src != self.bus or not self.front.frame(addr, dat):
          continue
        scan_done = True
        self.last_scan = self.front.scan(v_ego, yaw_rate, reverse)
        if self.last_scan is None:  # the side isn't known, Reverse, or a frozen scan: no tracks carry over
          self.clear()
        else:
          self.step(self.objects(self.detections(self.last_scan)), self.last_scan.dt)
    if not scan_done:
      return False
    self.tracks = [RawTrack(int(i), float(s[0]), float(s[1]), float(s[2]))
                   for i, s, c in zip(self.ids, self.state, self.confirmed, strict=True) if c]
    self.side_tracks = [SideTrack(int(i), float(s[0]), float(s[1]), float(s[2]), float(e[0]), float(e[1]), int(e[2]))
                        for i, s, e, c in zip(self.ids, self.state, self.extra, self.confirmed, strict=True) if c]
    return True
