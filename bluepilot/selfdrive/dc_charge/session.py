"""
BluePilot: the DC charge session logic, without I/O so the tests can drive it.

- Trigger: when a session starts (WATCH, onroad, from the `can` socket).
- EndRules (OBD mode) and CanEndRules (CAN mode): when a session ends. Time-based, so they do not depend on the poll rate.
- ChargeState: what the screen shows: the values of the last poll, session min / max, the power since plug-in, the
  energy added, what limits the power now and the time to 80 %.
"""
import enum
import itertools
import math
from collections import deque

from openpilot.bluepilot.selfdrive.dc_charge.dids import AC_TYPES, DC_ACTIVE


class Debounce:
  """How long a condition has held, on the caller's clock."""

  def __init__(self):
    self.since: float | None = None

  def update(self, cond: bool, now: float) -> float:
    if not cond:
      self.since = None
      return 0.0
    if self.since is None:
      self.since = now
    return now - self.since

  def held(self, now: float) -> float:
    """The time held so far, without a new reading (a failed read keeps the count)."""
    return 0.0 if self.since is None else now - self.since

  def reset(self) -> None:
    self.since = None


# ---------- start ----------

DC_DISP = 8          # 0x440 ChrgStat_D2_Dsply: ChargingDCFastChange
AC_DISP = 7          # 0x440 ChrgStat_D2_Dsply: ChargingAC
DC_RQ_OFF = 65532    # 0x449 DC max current request, raw: NotDcCharging
PLUG_S = 3.0         # the plug active and DC asked, in Park, this long
ARM_S = 5.0          # DC status 8 in Park this long (the fallback for a truck turned on while it already charges)


def decode_watch_frame(address: int, dat: bytes) -> tuple[str, int | bool] | None:
  """The three bus 0 signals WATCH reads. ("disp", 0x440 ChrgStat_D2_Dsply), ("plug", 0x368 PlgActvArb_B_Dsply) or
  ("dc_asked", 0x449: the truck asks for DC current), else None.

  0x368 Cluster_HEV_Data5 bit 51 (data[6] bit 3): 1 about 13 s after a plug-in, 0 with the plug out; it stayed 0 at a stop
  with the door open. 0x449 data[2:4]: 65532 until the DC handshake (about 5 s after the plug bit); an AC charger leaves
  it at 65532. 0x440 data[0] >> 4, 1 Hz: 8 while DC charging."""
  if address == 0x440 and len(dat) >= 1:
    return "disp", dat[0] >> 4
  if address == 0x368 and len(dat) >= 7:
    return "plug", (dat[6] >> 3) & 1
  if address == 0x449 and len(dat) >= 4:
    return "dc_asked", ((dat[2] << 8) | dat[3]) != DC_RQ_OFF
  return None


class TriggerState(enum.Enum):
  ARMED = "armed"                # both starts allowed
  DONE = "done"                  # a session ran for this charge: nothing starts until the plug comes out
  DONE_DC_IDLE = "done, idle"    # ... or the DC status left 8 (then a new DC charge on the same plug may start)


class Trigger:
  """One step per WATCH check. A session starts on the plug and a DC request in Park ("plug"), or on DC status 8 in Park
  ("dc"). One charge starts one session."""

  def __init__(self):
    self.state = TriggerState.ARMED
    self.plug_held, self.dc_held = Debounce(), Debounce()

  def step(self, now: float, parked: bool, disp, plug, dc_asked) -> str | None:
    """parked: Park, stopped, not engaged. disp, plug, dc_asked: the decode_watch_frame values, None when not seen."""
    if plug == 0:
      self.state = TriggerState.ARMED
    elif self.state is TriggerState.DONE and disp is not None and disp != DC_DISP:
      self.state = TriggerState.DONE_DC_IDLE
    if not parked:
      self.plug_held.reset()
      self.dc_held.reset()
      return None
    if plug is not None:
      plugged = plug == 1 and dc_asked is True and disp != AC_DISP and self.state is TriggerState.ARMED
      if self.plug_held.update(plugged, now) >= PLUG_S:
        return "plug"
    if disp is not None:
      dc = disp == DC_DISP and self.state is not TriggerState.DONE
      if self.dc_held.update(dc, now) >= ARM_S:
        return "dc"
    return None

  def session_done(self) -> None:
    self.state = TriggerState.DONE
    self.plug_held.reset()
    self.dc_held.reset()


# ---------- end ----------

MAX_S = 4 * 3600
PLUG_OUT_S = 6.0     # the charger type NONE this long (twice as long before the type was ever known after a plug-in)
AC_S = 6.0
IDLE_S = 60.0
SILENT_S = 15.0
TRUCK_OFF_S = 30.0   # CAN mode: offroad this long (after an OBD session the device needs a few s to go onroad again)


class EndRules:
  """OBD mode, one step per poll: why the session ends, or None. A failed read of the DC status is not "not charging"."""

  def __init__(self, kind: str):
    self.kind = kind
    self.typed = False      # the charger type was something other than NONE (after a plug-in that can take a few s)
    self.none, self.ac, self.idle, self.silent = Debounce(), Debounce(), Debounce(), Debounce()

  def step(self, row: dict, failed: set[str], now: float, elapsed_s: float) -> str | None:
    """row: the decoded values of one poll. failed: the names whose read failed in this poll."""
    gear, evse, status = row.get("gear"), row.get("evseType"), row.get("dcStatus")
    self.typed = self.typed or evse not in (None, "NONE")
    plug_out_s = PLUG_OUT_S if self.typed or self.kind == "dc" else 2 * PLUG_OUT_S
    idle_s = self.idle.held(now) if "dcStatus" in failed else self.idle.update(status not in DC_ACTIVE, now)
    rules = (
      (gear not in (None, "PARK"), f"gear {gear}"),
      (self.none.update(evse == "NONE", now) >= plug_out_s, "plug out"),
      (self.ac.update(evse in AC_TYPES, now) >= AC_S, f"AC charger ({evse})"),
      (idle_s >= IDLE_S, f"DC status {status} for 60 s"),
      (self.silent.update({"evseType", "dcStatus"} <= failed, now) >= SILENT_S, "charge module silent"),
      (elapsed_s > MAX_S, "max time"),
    )
    return next((reason for hit, reason in rules if hit), None)


class CanEndRules:
  """CAN mode, one step per poll: the device offroad for TRUCK_OFF_S (truck off), the gear out of Park, the plug out
  (0x368), not DC charging (0x440) for 60 s, or MAX_S."""

  def __init__(self):
    self.off, self.plug_out, self.idle = Debounce(), Debounce(), Debounce()

  def step(self, started: bool, gear: str | None, plug, status: str | None, now: float, elapsed_s: float) -> str | None:
    rules = (
      (self.off.update(not started, now) >= TRUCK_OFF_S, "truck off"),
      (gear not in (None, "park"), f"gear {gear}"),
      (self.plug_out.update(plug == 0, now) >= PLUG_OUT_S, "plug out"),
      (self.idle.update(status is not None and status != "CHARGING", now) >= IDLE_S, f"DC status {status} for 60 s"),
      (elapsed_s > MAX_S, "max time"),
    )
    return next((reason for hit, reason in rules if hit), None)


# ---------- what limits the power ----------

# The truck asks for (about) its 500 A at full power; the station limits when the truck asks for the station's max current,
# or the pack gets much less than the truck asks; then the truck's own limits: pins, pack hot, pack cold (under the
# warm-pack request curve), else the SOC curve.
FULL_A, PIN_C, PACK_C, COLD_C, STATION = 480.0, 79.0, 44.5, 25.0, 0.85
WARM_REQ_A = ((64, 500.0), (81, 305.0), (101, 152.0))    # displayed SOC below -> request of a warm pack, A
LIMIT_HOLD = 2           # a new limit shows after this many polls in a row (no flicker at a boundary)


def num(v) -> float | None:
  return v if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) else None


def warm_request(soc: float) -> float:
  return next(a for top, a in WARM_REQ_A if soc < top) if soc < WARM_REQ_A[-1][0] else WARM_REQ_A[-1][1]


def limit_of(row: dict) -> str:
  req, cur, st_max = num(row.get("currentRequested")), num(row.get("packCurrent")), num(row.get("stationMaxCurrent"))
  if req is None or req <= 5 or cur is None or abs(cur) < 20:
    return "unknown"
  cur = abs(cur)
  pins = [x for x in (num(row.get("pinTemp1")), num(row.get("pinTemp3"))) if x is not None]
  tmax, tmin, soc = num(row.get("packTempMax")), num(row.get("packTempMin")), num(row.get("socDisplayed"))
  if req >= FULL_A:
    return "full"
  if (st_max is not None and st_max < FULL_A and req >= st_max - 10) or cur < req * STATION:
    return "station"
  if pins and max(pins) >= PIN_C:
    return "pins"
  if tmax is not None and tmax >= PACK_C:
    return "packHot"
  if tmin is not None and tmin < COLD_C and soc is not None and req < STATION * warm_request(soc):
    return "packCold"
  return "socCurve"


# ---------- the screen state ----------

ETA_SOC = 80.0
HIST_MAX = 600           # power points kept for the graph (every second one dropped when full)


class ChargeState:
  def __init__(self, t0: float):
    self.t0 = t0
    self.row: dict = {}
    self.t_poll: float | None = None
    self.mm: dict[str, list[float]] = {}
    self.hist: list[tuple[float, float, str]] = []      # (s since start, kW into the pack, limit shown)
    self.soc_hist: deque[tuple[float, float]] = deque(maxlen=2000)
    self.limit, self._cand, self._n = "unknown", None, 0
    self.obd = False     # the OBD-II port answered in this session (pins, station and truck limits)

  # min / max kept for these
  MM = ("powerKw", "socDisplayed", "packTempMax", "coolantInletTemp", "heaterKw", "cellMvMin", "cellMvMax")

  def update(self, row: dict, t: float) -> None:
    r = dict(row)
    v, a = num(r.get("packVoltage")), num(r.get("packCurrent"))
    r["powerKw"] = round(-v * a / 1000, 2) if v is not None and a is not None else None
    for k in self.MM:
      x = num(r.get(k))
      if x is not None:
        lo, hi = self.mm.get(k, [x, x])
        self.mm[k] = [min(lo, x), max(hi, x)]
    k = limit_of(r)
    if k == self.limit:
      self._cand, self._n = None, 0
    elif k == self._cand:
      self._n += 1
    else:
      self._cand, self._n = k, 1
    if (self._cand is not None and self._n >= LIMIT_HOLD) or self.limit == "unknown":
      self.limit, self._cand, self._n = k, None, 0
    if r["powerKw"] is not None:
      self.hist.append((round(t - self.t0, 1), r["powerKw"], self.limit))
      if len(self.hist) > HIST_MAX:
        self.hist = self.hist[::2]
    soc = num(r.get("socDisplayed"))
    if soc is not None:
      self.soc_hist.append((t, soc))
    self.row, self.t_poll = r, t

  def summary(self, now: float) -> dict:
    """The session values of the message (DcChargeBP), by field name."""
    return {
      "elapsedS": now - self.t0,
      "pollAgeS": None if self.t_poll is None else now - self.t_poll,
      "powerKwMax": (self.mm.get("powerKw") or [None, None])[1],
      "powerKwAvg": self.avg_kw(),
      "socStart": (self.mm.get("socDisplayed") or [None])[0],
      "packTempMaxSession": (self.mm.get("packTempMax") or [None, None])[1],
      "energyAddedKwh": self.energy_added(),
      "etaTargetPercent": ETA_SOC,
      "etaMinutes": self.eta_min(),
    }

  def energy_added(self, since: float | None = None) -> float | None:
    """kWh into the pack since plug-in (or since `since`, s from the start): trapezoids of the power, no negative power."""
    pts = [(ts, max(0.0, kw)) for ts, kw, _ in self.hist if since is None or ts >= since]
    if len(pts) < 2:
      return None
    return sum((tb - ta) * (pa + pb) / 2 for (ta, pa), (tb, pb) in itertools.pairwise(pts)) / 3600

  def avg_kw(self) -> float | None:
    """Time-weighted power from the first point above 5 kW (the ramp before it is the handshake)."""
    pts = [(ts, kw) for ts, kw, _ in self.hist]
    i = next((k for k, (_, kw) in enumerate(pts) if kw > 5), None)
    if i is None or pts[-1][0] - pts[i][0] < 30:
      return None
    pts = pts[i:]
    e = sum((tb - ta) * (pa + pb) / 2 for (ta, pa), (tb, pb) in itertools.pairwise(pts))
    return e / (pts[-1][0] - pts[0][0])

  def eta_min(self, target: float = ETA_SOC) -> float | None:
    """Minutes to `target` % displayed SOC, or None. An estimate: kWh per % from the last 3 % gained (else the pack's
    energy left / SOC); the power falls on at its rate of the last 3 min, at most the power now and the warm-pack request
    curve x the pack voltage, at least 10 kW."""
    soc, kw, v = num(self.row.get("socDisplayed")), num(self.row.get("powerKw")), num(self.row.get("packVoltage"))
    if soc is None or kw is None or kw < 5 or v is None or target <= soc or not self.hist or self.t_poll is None:
      return None
    now = self.hist[-1][0]
    back = next(((t, x) for t, x in reversed(self.soc_hist) if soc - x >= 3), None)
    per_pct = None
    if back is not None:
      e = self.energy_added(since=back[0] - self.t0)
      per_pct = e / (soc - back[1]) if e else None
    if not per_pct:
      energy = num(self.row.get("energyKwh"))
      per_pct = energy / soc if energy and soc > 5 else None
    if not per_pct:
      return None
    old = [p for ts, p, _ in self.hist if now - 200 <= ts <= now - 160]
    slope = min(0.0, (kw - sum(old) / len(old)) / 3) if old else 0.0      # kW per min, falling only
    mins, s = 0.0, soc
    while s < target and mins < 240:
      p = max(10.0, min(kw + slope * mins, warm_request(s) * v / 1000))
      s += p * 0.25 / 60 / per_pct
      mins += 0.25
    return mins
