"""In-lane nudge policy: move toward the clear side of the lane when a long vehicle, or any vehicle hugging the line,
is in the next lane. Pure logic on plain values. Radar yRel is left-positive, model y is right-positive; the
offset is left-positive meters.

What sets a nudge off is the vehicle's clearance to the car, from the radar alone (see _vehicles). The lane lines say
which side a vehicle is on and whether it is in the next lane; they do not measure how close it is. The model's
lines can read a lane narrower than it is, and a gap measured from them to a radar position then comes out too large.

Two frames meet here, and each is converted once:
  - the radar's tracks (left-positive) go into the model's frame (right-positive) in to_model_y(), where the policy
    compares them with the lane lines;
  - the offset (left-positive, as laneNudgeBP and the cluster icon carry it) goes into the model's frame in Blendful,
    where it moves the lane-center target.
tests/test_nudge_direction.py runs the radar's frames through the tracker, this policy and Blendful, and checks which
way the car moves."""
from dataclasses import dataclass, field
from enum import IntEnum

import numpy as np

RADAR_TO_CAMERA = 1.52

MIN_V_ABS = 5.0
MIN_V_ABS_FRAC = 0.3
MAX_D = 35.0
EDGE_MARGIN = 0.3  # m; barrier reflections of traffic show up as moving targets just beyond the road edge
EDGE_MAX_STD = 1.0
CHAIN_GAP = 7.0
CHAIN_DV = 1.5
CHAIN_DCG = 1.0
LARGE_LEN = 8.0  # m chain length; trucks 9.7-31 m, cars 3.1-5.4 m
NEAR_D = 25.0
PULL_AWAY_V = 1.0

# The radar places a vehicle we are catching up to at the middle of its returns, not at its near side: a truck centered
# in the next lane reads 1.4-1.9 m here, about a metre more than its side is. 2.2 m takes in every truck in the next
# lane; how far the car moves still scales with how near it reads
TRIGGER_LARGE = 2.2
# A car pulling ahead of us is seen at its near side, and one centered in the next lane then reads 0.4-0.85 m.
# 0.3 m is a car about half a metre nearer than that
TRIGGER_CAR = 0.3
MIN_CENTER_GAP = 0.4  # m past our line; keeps a lead in our own lane, seen at its corner, from counting
# m. A vehicle that was in the next lane still counts with its center nearer our line than MIN_CENTER_GAP only this
# close: alongside, the radar sees just its corner. Further ahead it is a vehicle crossing the line (cutting in, or a
# lead moving over), which is not one to move away from
ALONGSIDE_D = 6.0
RELEASE_MARGIN = 0.3
ON_FRAMES = 20
RELEASE_S = 1.0
MAX_HOLD_S = 20.0

NUDGE_MAX = 0.40  # m, the most the nudge ever asks for; Blendful clamps what it is given to this same constant
CAP_LARGE = NUDGE_MAX
CAP_CAR = 0.20
FULL_GAP = 1.3
FULL_GAP_CAR = -0.2
CAR_WIDTH = 1.88  # m, the car the thresholds were tuned on (the room limit uses it for every car)
# m, the body every car is taken to have when a vehicle's clearance to it is measured: a full-size truck's (F-150,
# Expedition, Super Duty) without mirrors, the widest of the platforms. The car database carries no width; a narrower
# car gets up to 7.5 cm more margin
BODY_WIDTH = 2.03
# m, the lane width the gap thresholds were tuned in. A vehicle's clearance to the car is turned into the gap to our
# line it would be for a car centered in a lane this wide, so TRIGGER_* and FULL_GAP* keep their meaning
REF_LANE_W = 3.6
ROOM_MARGIN = 0.30
ROOM_MARGIN_EDGE = 0.45
# Something standing beside the road on the side the car would move to (a concrete barrier on the line, barrels): the
# radar sees it, and the room ends WALL_MARGIN short of it. The model can't be asked: next to a barrier 1.6 m from the
# car's centerline it read the road edge 0.6-1.0 m further out, and was sure of it. A barrier gives a return on 40-80%
# of frames with gaps to 2.5 s, so the last WALL_HOLD_S count. One thing standing alone is not a wall: a single track
# 1.3 m to the left, in the open lane beside the car, held the room at zero for 5 s. A barrier is a row of tracks
# (3-4 at a time, replaced as the car passes them), so it takes WALL_TRACKS tracks to start one. Once started it is
# the nearest track, and it stays while any track is left: counting the second nearest, or dropping the wall where the
# returns thin out to one track, opened the room beside a barrier on the line for up to 3 s at a time
WALL_V = 2.0        # m/s over the ground, at most
WALL_D = 25.0       # m ahead
WALL_LAT = (1.0, 4.5)  # m from the car's path: nearer is in the car's way (a bridge, a sign overhead), further is no limit
WALL_MARGIN = 0.6   # m between the body and it
WALL_HOLD_S = 5.0
WALL_TRACKS = 2
SPEED_BP, SPEED_V = (20.1, 22.4), (0.0, 1.0)
CURVE_BP, CURVE_V = (1.6, 2.2), (1.0, 0.0)  # m/s^2; fades only near the PSCM ceiling
RATE_UP, RATE_DOWN = 0.10, 0.07
DT = 0.05

MIN_LINE_PROB = 0.5
MIN_TRUST = 0.5
# m. No lower limit: the large models read a highway lane up to 0.8 m narrower than it is, and a floor at 2.8 m shut the
# nudge off for a quarter of the time a truck was alongside. A lane that is narrow leaves no room (see room below)
LANE_W_MAX = 4.5
STEER_HOLDOFF_S = 2.0



class Side(IntEnum):
  """Where the vehicle is (laneNudgeBP.threatSide). The car moves the other way."""
  NONE = 0
  LEFT = 1
  RIGHT = 2


class State(IntEnum):
  """laneNudgeBP.state"""
  IDLE = 0
  NUDGE = 1    # the radar sees the vehicle now
  HOLD = 2     # the blind-spot flag holds it after the radar lost the vehicle
  BLOCKED = 3  # the other side is occupied


class Gate(IntEnum):
  """laneNudgeBP.gate: why the nudge is not allowed (OK: it is)."""
  OK = 0
  SPEED = 1
  LAT = 2
  LANE_CHANGE = 3
  BLINKER = 4
  DRIVER = 5
  LINES = 6
  CURVE = 7
  NO_MODEL = 8
  RADAR = 9  # the radar's side is not known, or the car is in Reverse, or the scan is frozen


SIDES = (Side.LEFT, Side.RIGHT)


@dataclass
class SideTrack:
  """A confirmed radar track plus what the nudge needs (MrrTracker fills it). y is left-positive; yNear is the
  detection nearest our centerline."""
  trackId: int
  dRel: float
  yRel: float
  vRel: float
  yNear: float
  amp: float
  age: int


def to_model_y(y_radar: float) -> float:
  """A radar y (left-positive) in the model's frame (right-positive), the frame of the lane lines."""
  return -y_radar


@dataclass
class Inputs:
  """One 20 Hz frame of everything the policy reads (plain values, filled from cereal by radard_bp)."""
  v_ego: float
  tracks: list[SideTrack]
  line_x: np.ndarray
  left_line: np.ndarray
  right_line: np.ndarray
  left_edge: np.ndarray
  right_edge: np.ndarray
  line_probs: tuple[float, float]
  plan_x: np.ndarray
  plan_y: np.ndarray
  desired_curvature: float
  left_blindspot: bool
  right_blindspot: bool
  left_blinker: bool
  right_blinker: bool
  steering_pressed: bool
  lat_active: bool
  lane_change: bool
  blendful_trust: float
  # the radar's left / right is known on this car and it is not in Reverse or frozen (MrrTracker.ready). False: no nudge,
  # since a side read the wrong way round would move the car toward the vehicle. No default: every caller says
  radar_ok: bool
  edge_stds: tuple[float, float] = (0.0, 0.0)


def inputs_from_msgs(cs, cc, md, mdsp, tracks: list[SideTrack], radar_ok: bool) -> Inputs:
  """Inputs from cereal readers (carState, carControl, modelV2, modelDataV2SP); cc / mdsp may be None."""
  def arr(v):
    return np.asarray(list(v), dtype=float)
  ll = md.laneLines
  re = md.roadEdges
  probs = list(md.laneLineProbs)
  have = len(ll) >= 3 and len(re) >= 2 and len(probs) >= 3
  lane_change = md.meta.laneChangeState != 'off'  # a capnp enum reads as its name
  return Inputs(
    v_ego=float(cs.vEgo), tracks=list(tracks),
    line_x=arr(ll[1].x) if have else np.zeros(0), left_line=arr(ll[1].y) if have else np.zeros(0),
    right_line=arr(ll[2].y) if have else np.zeros(0),
    left_edge=arr(re[0].y) if have else np.zeros(0), right_edge=arr(re[1].y) if have else np.zeros(0),
    line_probs=(float(probs[1]), float(probs[2])) if have else (0.0, 0.0),
    plan_x=arr(md.position.x), plan_y=arr(md.position.y), desired_curvature=float(md.action.desiredCurvature),
    left_blindspot=bool(cs.leftBlindspot), right_blindspot=bool(cs.rightBlindspot),
    left_blinker=bool(cs.leftBlinker), right_blinker=bool(cs.rightBlinker),
    steering_pressed=bool(cs.steeringPressed), lat_active=bool(cc.latActive) if cc is not None else False,
    lane_change=lane_change, blendful_trust=float(mdsp.blendfulTrust) if mdsp is not None else 0.0,
    edge_stds=(float(list(md.roadEdgeStds)[0]), float(list(md.roadEdgeStds)[1])) if len(md.roadEdgeStds) >= 2 else (9.0, 9.0),
    radar_ok=radar_ok)


@dataclass
class SideState:
  threat_frames: int = 0
  last_threat_t: float = -1e9
  last_hold_t: float = -1e9
  gap: float = 99.0
  large: bool = False
  occupied: bool = False


@dataclass
class Output:
  offset: float = 0.0  # left-positive m, rate-limited
  target: float = 0.0
  threat_side: Side = Side.NONE
  state: State = State.IDLE
  gate: Gate = Gate.OK
  gap_left: float = 99.0
  gap_right: float = 99.0
  large_left: bool = False
  large_right: bool = False
  room: float = 0.0
  wall_left: float = 99.0   # m from the car's path to the nearest standing thing on that side (99 = none); not published
  wall_right: float = 99.0


@dataclass
class LaneNudge:
  t: float = 0.0
  sides: dict = field(default_factory=lambda: {Side.LEFT: SideState(), Side.RIGHT: SideState()})
  large_ids: dict = field(default_factory=dict)
  adjacent_ids: dict = field(default_factory=dict)
  active_side: Side = Side.NONE
  peak: float = 0.0
  offset: float = 0.0
  steer_t: float = -1e9
  walls: dict = field(default_factory=lambda: {Side.LEFT: [], Side.RIGHT: []})  # (t, m, trackId) of the last WALL_HOLD_S
  wall_on: dict = field(default_factory=lambda: {Side.LEFT: False, Side.RIGHT: False})
  out: Output = field(default_factory=Output)

  @staticmethod
  def _vehicles(inp: Inputs, large_ids: dict, adjacent_ids: dict, t: float, offset: float = 0.0):
    """Group tracks into vehicles per side -> {side: [(gap, large, d_min, v_rel)]} and band occupancy.

    gap is the vehicle's clearance to the car, written as a gap to our line (see REF_LANE_W):
      - sideways from where the car will be when it is alongside (the planned curvature), not from straight ahead;
      - from the car's body (BODY_WIDTH);
      - less what the nudge has already moved the car away (offset, left-positive m). Without that the car's own
        move would open the clearance, release the nudge, and the car would drift back and set it off again."""
    per_side = {Side.LEFT: [], Side.RIGHT: []}
    occupied = {Side.LEFT: False, Side.RIGHT: False}
    v_min = max(MIN_V_ABS, MIN_V_ABS_FRAC * inp.v_ego)
    pts = {Side.LEFT: [], Side.RIGHT: []}
    for tr in inp.tracks:
      if not (0.0 <= tr.dRel <= MAX_D) or inp.v_ego + tr.vRel < v_min:
        continue
      x = tr.dRel + RADAR_TO_CAMERA
      ll = float(np.interp(x, inp.line_x, inp.left_line))
      rl = float(np.interp(x, inp.line_x, inp.right_line))
      lw = rl - ll
      y, yn = to_model_y(tr.yRel), to_model_y(tr.yNear)
      if y > (ll + rl) / 2:
        side, cg, away = Side.RIGHT, y - rl, offset
      else:
        side, cg, away = Side.LEFT, ll - y, -offset
      path = inp.desired_curvature * x ** 2 / 2  # the car's sideways position when it gets to x (model frame)
      ng = abs(yn - path) - BODY_WIDTH / 2 - max(away, 0.0) - (REF_LANE_W - CAR_WIDTH) / 2
      if not (-0.3 <= cg <= lw + 0.5):
        continue
      if side == Side.RIGHT and inp.edge_stds[1] < EDGE_MAX_STD and len(inp.right_edge) == len(inp.line_x):
        if y - float(np.interp(x, inp.line_x, inp.right_edge)) > EDGE_MARGIN:
          continue
      if side == Side.LEFT and inp.edge_stds[0] < EDGE_MAX_STD and len(inp.left_edge) == len(inp.line_x):
        if float(np.interp(x, inp.line_x, inp.left_edge)) - y > EDGE_MARGIN:
          continue
      pts[side].append((tr.dRel, cg, ng, inp.v_ego + tr.vRel, tr.vRel, tr.trackId))
      if cg <= lw:
        occupied[side] = True
    for side, P in pts.items():
      if not P:
        continue
      P.sort()
      chains, cur = [], [P[0]]
      for p in P[1:]:
        q = cur[-1]
        if p[0] - q[0] < CHAIN_GAP and abs(p[3] - q[3]) < CHAIN_DV and abs(p[1] - q[1]) < CHAIN_DCG:
          cur.append(p)
        else:
          chains.append(cur)
          cur = [p]
      chains.append(cur)
      for c in chains:
        d_min, d_max = c[0][0], c[-1][0]
        ids = [p[5] for p in c]
        large = d_max - d_min >= LARGE_LEN
        if large:
          for i in ids:
            large_ids[i] = t
        large = large or any(i in large_ids for i in ids)
        if max(p[1] for p in c) >= MIN_CENTER_GAP:
          for i in ids:
            adjacent_ids[i] = t
        elif d_min > ALONGSIDE_D or not any(i in adjacent_ids for i in ids):
          continue
        near = [p[2] for p in c if p[0] <= NEAR_D]
        gap = min(near) if near else 99.0
        v_rel = float(np.median([p[4] for p in c]))
        per_side[side].append((gap, large, d_min, v_rel))
    return per_side, occupied

  def _walls(self, inp: Inputs, t: float) -> dict:
    """Nearest standing return beside the car's path on each side over the last WALL_HOLD_S, once WALL_TRACKS tracks
    have made a wall of it -> {side: m} (99: none)."""
    for tr in inp.tracks:
      if abs(inp.v_ego + tr.vRel) > WALL_V or not (0.0 <= tr.dRel <= WALL_D):
        continue
      x = tr.dRel + RADAR_TO_CAMERA
      lat = to_model_y(tr.yNear) - inp.desired_curvature * x ** 2 / 2
      if WALL_LAT[0] <= abs(lat) <= WALL_LAT[1]:
        self.walls[Side.RIGHT if lat > 0 else Side.LEFT].append((t, abs(lat), tr.trackId))
    out = {}
    for side in SIDES:
      self.walls[side] = [w for w in self.walls[side] if t - w[0] < WALL_HOLD_S]
      nearest: dict = {}
      for _, m, tid in self.walls[side]:
        nearest[tid] = min(m, nearest.get(tid, 99.0))
      self.wall_on[side] = len(nearest) >= WALL_TRACKS or (self.wall_on[side] and len(nearest) > 0)
      out[side] = min(nearest.values()) if self.wall_on[side] else 99.0
    return out

  def update(self, inp: Inputs) -> Output:
    self.t += DT
    t = self.t
    o = Output()
    if inp.steering_pressed:
      self.steer_t = t
    if len(self.large_ids) + len(self.adjacent_ids) > 400 or int(round(t / DT)) % 100 == 0:
      self.large_ids = {k: v for k, v in self.large_ids.items() if t - v < 30.0}
      self.adjacent_ids = {k: v for k, v in self.adjacent_ids.items() if t - v < 30.0}

    have_model = len(inp.left_line) == len(inp.line_x) and len(inp.right_line) == len(inp.line_x) and len(inp.line_x) > 0
    per_side: dict = {side: [] for side in SIDES}
    occupied = dict.fromkeys(SIDES, False)
    if have_model:
      per_side, occupied = self._vehicles(inp, self.large_ids, self.adjacent_ids, t, self.offset)

    walls = self._walls(inp, t)
    o.wall_left, o.wall_right = walls[Side.LEFT], walls[Side.RIGHT]

    for side in SIDES:
      s = self.sides[side]
      s.occupied = occupied[side]
      s.gap, s.large = 99.0, False
      threat = False
      for gap, large, d_min, v_rel in per_side[side]:
        if d_min > 0.5 and v_rel > PULL_AWAY_V:
          continue
        trig = TRIGGER_LARGE if large else TRIGGER_CAR
        if side == self.active_side:
          trig += RELEASE_MARGIN
        if gap < s.gap:
          s.gap, s.large = gap, large
        if gap < trig:
          threat = True
      s.threat_frames = s.threat_frames + 1 if threat else 0
      if threat and (s.threat_frames >= ON_FRAMES or side == self.active_side):
        s.last_threat_t = t
    o.gap_left, o.gap_right = self.sides[Side.LEFT].gap, self.sides[Side.RIGHT].gap
    o.large_left, o.large_right = self.sides[Side.LEFT].large, self.sides[Side.RIGHT].large

    lw0 = float(inp.right_line[0] - inp.left_line[0]) if have_model else 0.0
    lat_accel = abs(inp.desired_curvature) * inp.v_ego ** 2
    if not have_model:
      gate = Gate.NO_MODEL
    elif inp.v_ego < SPEED_BP[0]:
      gate = Gate.SPEED
    elif not inp.lat_active:
      gate = Gate.LAT
    elif inp.lane_change:
      gate = Gate.LANE_CHANGE
    elif inp.left_blinker or inp.right_blinker:
      gate = Gate.BLINKER
    elif t - self.steer_t < STEER_HOLDOFF_S:
      gate = Gate.DRIVER
    elif min(inp.line_probs) < MIN_LINE_PROB or inp.blendful_trust < MIN_TRUST or lw0 > LANE_W_MAX:
      gate = Gate.LINES
    elif lat_accel >= CURVE_BP[1]:
      gate = Gate.CURVE
    elif not inp.radar_ok:
      gate = Gate.RADAR
    else:
      gate = Gate.OK
    o.gate = gate

    def held(side):
      s = self.sides[side]
      bs = inp.left_blindspot if side == Side.LEFT else inp.right_blindspot
      if bs and side == self.active_side and t - s.last_threat_t < MAX_HOLD_S:
        s.last_hold_t = t
      return t - s.last_threat_t < RELEASE_S or t - s.last_hold_t < RELEASE_S
    threatened = [side for side in SIDES if held(side)]
    target = 0.0
    state = State.IDLE
    if len(threatened) == 1 and gate == Gate.OK:
      side = threatened[0]
      other = Side.RIGHT if side == Side.LEFT else Side.LEFT
      other_bs = inp.right_blindspot if other == Side.RIGHT else inp.left_blindspot
      if self.sides[other].occupied or other_bs:
        state = State.BLOCKED
      else:
        s = self.sides[side]
        radar_now = t - s.last_threat_t < 2 * DT
        state = State.NUDGE if radar_now else State.HOLD
        direction = 1.0 if side == Side.RIGHT else -1.0  # away from the vehicle; the offset is left-positive
        raw = 0.0
        if radar_now:
          if s.large:
            raw = CAP_LARGE * float(np.clip((TRIGGER_LARGE - s.gap) / (TRIGGER_LARGE - FULL_GAP), 0.0, 1.0))
          else:
            raw = CAP_CAR * float(np.clip((TRIGGER_CAR - s.gap) / (TRIGGER_CAR - FULL_GAP_CAR), 0.0, 1.0))
        if side == self.active_side or abs(self.offset) < 1e-3:
          raw = max(raw, self.peak)
        amount = raw * float(np.interp(inp.v_ego, SPEED_BP, SPEED_V)) * float(np.interp(lat_accel, CURVE_BP, CURVE_V))
        # no correction for the model's own shift: Blendful steers to an absolute spot, so it would cancel the nudge
        if direction > 0:
          far_gap = float(inp.left_line[0] - inp.left_edge[0])
        else:
          far_gap = float(inp.right_edge[0] - inp.right_line[0])
        margin = ROOM_MARGIN_EDGE if far_gap < 1.0 else ROOM_MARGIN
        room = max(0.0, (lw0 - CAR_WIDTH) / 2 - margin)
        room = min(room, max(0.0, walls[other] - BODY_WIDTH / 2 - WALL_MARGIN))
        o.room = room
        amount = float(np.clip(amount, 0.0, room))
        if side != self.active_side and abs(self.offset) > 1e-3:
          amount = 0.0
        else:
          self.active_side = side
          self.peak = raw
        target = direction * amount
        o.threat_side = side
    if target == 0.0 and abs(self.offset) < 1e-3:
      self.active_side = Side.NONE
      self.peak = 0.0
    if state in (State.IDLE, State.BLOCKED) or gate != Gate.OK:
      self.peak = 0.0

    up = abs(target) > abs(self.offset) and np.sign(target) == np.sign(self.offset or target)
    step = (RATE_UP if up else RATE_DOWN) * DT
    self.offset = float(np.clip(target, self.offset - step, self.offset + step))
    if abs(self.offset) < 1e-4:
      self.offset = 0.0
    o.offset, o.target, o.state = self.offset, target, state
    self.out = o
    return o
