"""
BluePilot: the DC charge session logic, without I/O so the tests can drive it.

- Trigger: when a session starts (WATCH, onroad, from the `can` socket).
- EndRules: when a session ends (one step per poll).
- ChargeState: what the screen shows: the values of the last poll, session min / max, the power since plug-in, the
  energy added, what limits the power now and the time to 80 %.
"""
import itertools
import math
from collections import deque

from openpilot.bluepilot.selfdrive.dc_charge.dids import AC_TYPES, DC_ACTIVE

# ---------- start ----------

DC_DISP = 8          # 0x440 ChrgStat_D2_Dsply: ChargingDCFastChange
AC_DISP = 7          # 0x440 ChrgStat_D2_Dsply: ChargingAC
DC_RQ_OFF = 65532    # 0x449 DC max current request, raw: NotDcCharging
PLUG_N = 2           # checks in a row with the plug active and DC asked, in Park
ARM_S = 5.0          # s of DC status 8 in Park (the fallback for a truck turned on while it already charges)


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


class Trigger:
  """One step per WATCH check. A session starts on the plug and a DC request in Park ("plug"), or on DC status 8 for
  ARM_S in Park ("dc"). After a session it re-arms only on a plug-out or a DC status other than 8, so one charge
  starts one session."""

  def __init__(self):
    self.armed = self.plug_armed = True
    self.since: float | None = None
    self.plugged = 0

  def step(self, now: float, parked: bool, disp, plug, dc_asked) -> str | None:
    """parked: Park, stopped, not engaged. disp, plug, dc_asked: the decode_watch_frame values, None when not seen."""
    if disp is not None and disp != DC_DISP:
      self.armed = True
    if plug == 0:
      self.plug_armed, self.plugged = True, 0
    if not parked:
      self.since, self.plugged = None, 0
      return None
    if plug == 1 and self.plug_armed and dc_asked is True and disp != AC_DISP:
      self.plugged += 1
      if self.plugged >= PLUG_N:
        self.plugged = 0
        return "plug"
    elif plug == 1:
      self.plugged = 0                    # plugged in without a DC request: an AC charger, or not yet
    if self.armed and disp == DC_DISP:
      self.since = self.since if self.since is not None else now
      if now - self.since >= ARM_S:
        self.since = None
        return "dc"
    elif disp is not None:
      self.since = None
    return None

  def session_done(self):
    self.armed = self.plug_armed = False
    self.since, self.plugged = None, 0


# ---------- end ----------

MAX_S = 4 * 3600


class EndRules:
  """One step per poll; returns why the session ends, or None. A failed read of the DC status is not "not charging"."""

  def __init__(self, poll_s: float, kind: str):
    self.poll_s, self.kind = poll_s, kind
    self.plug_out = self.idle = self.silent = self.ac = 0
    self.typed = False      # the charger type was something other than NONE (after a plug-in that can take a few s)

  def polls(self, seconds: float) -> int:
    return max(3, round(seconds / max(1.0, self.poll_s)))

  def step(self, row: dict, failed: set[str], elapsed_s: float) -> str | None:
    """row: the decoded values of one poll. failed: the names whose read failed in this poll."""
    gear, evse, status = row.get("gear"), row.get("evseType"), row.get("dcStatus")
    if gear not in (None, "PARK"):
      return f"gear {gear}"
    self.plug_out = self.plug_out + 1 if evse == "NONE" else 0
    self.typed = self.typed or evse not in (None, "NONE")
    self.ac = self.ac + 1 if evse in AC_TYPES else 0
    if "dcStatus" not in failed:
      self.idle = self.idle + 1 if status not in DC_ACTIVE else 0
    self.silent = self.silent + 1 if {"evseType", "dcStatus"} <= failed else 0
    if self.plug_out >= (3 if self.typed or self.kind == "dc" else 6):
      return "plug out"
    if self.ac >= 3:
      return f"AC charger ({evse})"
    if self.idle >= self.polls(60):
      return f"DC status {status} for 60 s"
    if self.silent >= self.polls(15):
      return "charge module silent"
    if elapsed_s > MAX_S:
      return "max time"
    return None


class CanEndRules:
  """CAN mode, one step per poll: the truck turned off, the gear out of Park, the plug out (0x368) for 3 polls, not DC
  charging (0x440) for 60 s, or MAX_S."""

  def __init__(self, poll_s: float):
    self.poll_s = poll_s
    self.plug_out = self.idle = 0

  def step(self, started: bool, gear: str | None, plug, status: str | None, elapsed_s: float) -> str | None:
    if not started:
      return "truck off"
    if gear not in (None, "park"):
      return f"gear {gear}"
    self.plug_out = self.plug_out + 1 if plug == 0 else 0
    self.idle = self.idle + 1 if status is not None and status != "CHARGING" else 0
    if self.plug_out >= 3:
      return "plug out"
    if self.idle >= max(3, round(60 / max(1.0, self.poll_s))):
      return f"DC status {status} for 60 s"
    if elapsed_s > MAX_S:
      return "max time"
    return None


# ---------- what limits the power ----------

# The truck asks for (about) its 500 A at full power; the station limits when the truck asks for the station's max current,
# or the pack gets much less than the truck asks; then the truck's own limits: pins, pack hot, pack cold (under the
# warm-pack request curve), else the SOC curve.
FULL_A, PIN_C, PACK_C, COLD_C, STATION = 480.0, 79.0, 44.5, 25.0, 0.85
WARM_REQ_A = ((64, 500.0), (81, 305.0), (101, 152.0))    # displayed SOC below -> request of a warm pack, A
LIMITS = ("unknown", "full", "station", "pins", "packHot", "packCold", "socCurve")   # the DcChargeBP.Limit names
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
