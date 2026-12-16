"""
BluePilot: the DC charge session for the F-150 Lightning charge screen (process bp_dc_charge, while BPDcChargeMode is
not off). The screen shows the power, the SOC, the cell and pack temperatures and, with comma power, the charge-port pin
temperatures, the station's limits and what limits the power. Those last ones are not on the bus the comma sees; the
charge module answers them on the OBD-II port only (can_signals.py).

WATCH (onroad; this process only listens). Every CHECK_S with the truck in Park, stopped and not engaged, it reads up to
WINDOW_S of the `can` socket for 0x440, 0x368 and 0x449 (session.decode_watch_frame), and session.Trigger decides.

CAN mode (BPDcChargeMode 1). The device stays onroad. The session reads the bus 0 values in can_signals.py and sends
dcChargeBP once a second, until session.CanEndRules ends it (gear out of Park, plug out, not DC charging for 60 s, truck
off).

OBD mode (BPDcChargeMode 2, needs comma power). It writes a deadline to BPDcChargeSession (gate.py) and renews it while
the session runs. hardwared keeps the device offroad while the deadline holds, and pandad keeps the OBD-II port on:
ELM327 with OBD multiplexing (panda bus 1 on the OBD-II port). The harness relay stays closed in that mode, so the car's
own systems work as they do without a comma. Once card has stopped and pandaStates shows that mode, it reads the DIDs in
dids.POLL every POLL_S through sendcan and can, with UDS service 0x22 only (read, never write), adds the bus 0 values it
sees meanwhile, and sends dcChargeBP once a second. session.EndRules ends it (gear out of Park, plug out, ...). Then it
removes the deadline and the device goes onroad again; the car is fingerprinted again, as at any start. If the OBD-II
port gives no answer at all in the first NO_OBD_POLLS polls (no comma power), the device goes onroad again and the rest
of the charge runs in CAN mode. The truck cannot drive while the connector is plugged in.
"""
import math
import time
from typing import TYPE_CHECKING

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

from openpilot.bluepilot.selfdrive.dc_charge import gate
from openpilot.bluepilot.selfdrive.dc_charge.can_signals import CanValues
from openpilot.bluepilot.selfdrive.dc_charge.dids import MODULES, POLL
from openpilot.bluepilot.selfdrive.dc_charge.dids import decode as decode_signal
from openpilot.bluepilot.selfdrive.dc_charge.session import ETA_SOC, CanEndRules, ChargeState, EndRules, Trigger, decode_watch_frame, num

if TYPE_CHECKING:
  from opendbc.car.uds import CanClient

CHECK_S = 3.0          # WATCH: s between checks
WINDOW_S = 3.0         # WATCH: s of `can` read per check (0x440 is 1 Hz)
POLL_S = 2.0           # SESSION: s between polls
READY_S = 20.0         # SESSION: s to wait for the device offroad and the OBD-II port on
RENEW_S = 10.0         # SESSION: renew the deadline this often (gate.SESSION_HOLD_S holds)
OBD_BUS = 1            # panda bus 1: the OBD-II port with OBD multiplexing
READ_TIMEOUT_S = 0.3
NO_OBD_POLLS = 3       # OBD mode: no answer at all in this many first polls: no comma power, go on in CAN mode
NO_OBD = "no answer on the OBD-II port"
PENDING_TIMEOUT_S = 2.0


class CanSockets:
  """can_send / can_recv for opendbc's CanClient, over pandad's sendcan and can sockets."""

  def __init__(self, sendcan, logcan, bus0: CanValues | None = None):
    self.sendcan, self.logcan, self.bus0 = sendcan, logcan, bus0

  def can_send(self, addr: int, dat: bytes, bus: int) -> None:
    from opendbc.car.can_definitions import CanData
    from openpilot.selfdrive.pandad import can_list_to_can_capnp
    self.sendcan.send(can_list_to_can_capnp([CanData(addr, dat, bus)], msgtype='sendcan'))

  def can_recv(self) -> list[tuple[int, bytes, int]]:
    frames = [(c.address, bytes(c.dat), c.src) for e in messaging.drain_sock(self.logcan) for c in e.can]
    if self.bus0 is not None:        # the bus 0 values pass through here too
      for f in frames:
        self.bus0.feed(*f)
    return frames


def read_did(isotp, did: int) -> bytes:
  """ReadDataByIdentifier that waits for the reply to THIS request. Another tester on the same module (a scan tool on a
  splitter) gets replies the module sends at the same time; opendbc's client would take the first one and fail, so a reply
  for another identifier is skipped."""
  from opendbc.car.uds import MessageTimeoutError, NegativeResponseError
  req = bytes([0x22]) + did.to_bytes(2, "big")
  isotp.send(req)
  end = time.monotonic() + READ_TIMEOUT_S
  while True:
    left = end - time.monotonic()
    if left <= 0:
      raise MessageTimeoutError("timeout waiting for response")
    resp, _ = isotp.recv(left)
    if not resp:
      continue
    if resp[0] == 0x62 and resp[1:3] == req[1:3]:
      return resp[3:]
    if resp[0] == 0x7F and len(resp) > 2 and resp[1] == 0x22:
      if resp[2] == 0x78:            # response pending: the module answers later
        end = time.monotonic() + PENDING_TIMEOUT_S
        continue
      raise NegativeResponseError(f"read {did:04X} - NRC 0x{resp[2]:02x}", 0x22, resp[2])


def poll(clients: "dict[int, CanClient]") -> tuple[dict, set[str]]:
  """One read of each DID: (values by name, the names whose read failed)."""
  from opendbc.car.uds import IsoTpMessage
  row: dict = {}
  failed: set[str] = set()
  for d in POLL:
    try:
      data = read_did(IsoTpMessage(clients[d.tx], timeout=READ_TIMEOUT_S), d.did)
      for sig in d.signals:
        row[sig.name] = decode_signal(sig, data)
    except Exception:   # a timeout, a negative response or a short reply: this value is not read this time
      failed.update(sig.name for sig in d.signals)
    time.sleep(0.01)
  return row, failed


def nan(v) -> float:
  x = num(v)
  return math.nan if x is None else float(x)


def to_message(state: ChargeState | None, now: float):
  msg = messaging.new_message('dcChargeBP', valid=True)
  out = msg.dcChargeBP
  if state is None:
    return msg
  r, mm = state.row, state.mm
  out.active = True
  out.obd = state.obd
  out.elapsedS = now - state.t0
  out.pollAgeS = math.nan if state.t_poll is None else now - state.t_poll
  out.dcStatus = str(r.get("dcStatus") or "")
  for name in ("powerKw", "socDisplayed", "energyKwh", "packVoltage", "packCurrent", "currentRequested", "truckMaxCurrent",
               "powerLimitKw", "stationMaxCurrent", "stationMaxVoltage", "chargerOutputPercent", "pinTemp1", "pinTemp3",
               "packTempMin", "packTempAvg", "packTempMax", "coolantInletTemp", "heaterKw", "cellMvMin", "cellMvMax", "coolantTemp"):
    setattr(out, name, nan(r.get(name)))
  out.powerKwMax = nan((mm.get("powerKw") or [None, None])[1])
  out.powerKwAvg = nan(state.avg_kw())
  out.socStart = nan((mm.get("socDisplayed") or [None])[0])
  out.packTempMaxSession = nan((mm.get("packTempMax") or [None, None])[1])
  out.energyAddedKwh = nan(state.energy_added())
  out.etaTargetPercent = ETA_SOC
  out.etaMinutes = nan(state.eta_min())
  out.limit = state.limit
  out.historyS = [h[0] for h in state.hist]
  out.historyKw = [h[1] for h in state.hist]
  out.historyLimit = [h[2] for h in state.hist]
  return msg


def renew(params: Params) -> float:
  params.put(gate.SESSION, gate.boot_time() + gate.SESSION_HOLD_S)
  return time.monotonic()


def obd_ready(sm: messaging.SubMaster) -> bool:
  """Offroad, card stopped, and the panda in ELM327 mode with OBD multiplexing (safety param 0)."""
  if sm['deviceState'].started or not sm.seen['pandaStates'] or not sm.seen['managerState']:
    return False
  if any(p.name == "card" and p.running for p in sm['managerState'].processes):
    return False
  ps = sm['pandaStates']
  return len(ps) > 0 and str(ps[0].safetyModel) == "elm327" and ps[0].safetyParam == 0


def run_session(kind: str, params: Params, pm: messaging.PubMaster) -> str:
  from opendbc.car.uds import CanClient
  t0 = renew(params)
  last_renew = t0
  sm = messaging.SubMaster(['deviceState', 'pandaStates', 'managerState'])
  while not obd_ready(sm):
    if time.monotonic() - t0 > READY_S:
      return "the OBD-II port did not come on"
    sm.update(100)
  # sendcan has one publisher at a time: card's while onroad, this one only while card is stopped
  sendcan, logcan = messaging.pub_sock('sendcan'), messaging.sub_sock('can', timeout=20)
  try:
    bus0 = CanValues()
    sockets = CanSockets(sendcan, logcan, bus0)
    clients = {tx: CanClient(sockets.can_send, sockets.can_recv, tx, rx, OBD_BUS) for tx, rx in MODULES.items()}
    state = ChargeState(t0)
    rules = EndRules(POLL_S, kind)
    polls = 0
    while True:
      t_poll = time.monotonic()
      if t_poll - last_renew >= RENEW_S:
        last_renew = renew(params)
      row, failed = poll(clients)
      polls += 1
      state.obd = state.obd or len(row) > 0
      if not state.obd and polls >= NO_OBD_POLLS:
        return NO_OBD
      now = time.monotonic()
      state.update({**bus0.row(), **{k: v for k, v in row.items() if v is not None}}, now)
      why = rules.step(row, failed, now - t0)
      if why is None and gate.mode(params) != gate.MODE_OBD:
        why = "changed in the settings"
      if why is not None:
        return why
      while (left := POLL_S - (time.monotonic() - t_poll)) > 0:
        pm.send('dcChargeBP', to_message(state, time.monotonic()))
        time.sleep(min(1.0, left))
  finally:
    del sendcan, logcan


def run_can_session(kind: str, params: Params, pm: messaging.PubMaster) -> str:
  """CAN mode: the device stays onroad; bus 0 values only."""
  t0 = time.monotonic()
  sm = messaging.SubMaster(['carState', 'deviceState'])
  logcan = messaging.sub_sock('can', timeout=100)
  try:
    bus0 = CanValues()
    state = ChargeState(t0)
    rules = CanEndRules(POLL_S)
    plug = None
    t_poll = 0.0
    while True:
      sm.update(0)
      for e in messaging.drain_sock(logcan, wait_for_one=True):
        for c in e.can:
          dat = bytes(c.dat)
          bus0.feed(c.address, dat, c.src)
          if c.src == 0 and c.address == 0x368:
            plug = (decode_watch_frame(c.address, dat) or (None, None))[1]
      now = time.monotonic()
      if now - t_poll >= POLL_S:
        t_poll = now
        row = bus0.row()
        state.update(row, now)
        gear = str(sm['carState'].gearShifter) if sm.seen['carState'] else None
        why = rules.step(sm['deviceState'].started, gear, plug, row.get("dcStatus"), now - t0)
        if why is None and gate.mode(params) == gate.MODE_OFF:
          why = "turned off in the settings"
        if why is not None:
          return why
        pm.send('dcChargeBP', to_message(state, now))
      time.sleep(0.25)
  finally:
    del logcan


def read_watch_window(logcan) -> tuple:
  """The first 0x440, 0x368 and 0x449 values on bus 0 within WINDOW_S (stale frames dropped first)."""
  messaging.drain_sock(logcan)
  seen: dict = {}
  end = time.monotonic() + WINDOW_S
  while time.monotonic() < end and len(seen) < 3:
    for e in messaging.drain_sock(logcan, wait_for_one=True):
      for c in e.can:
        if c.src == 0:
          v = decode_watch_frame(c.address, bytes(c.dat))
          if v is not None and v[0] not in seen:
            seen[v[0]] = v[1]
  return seen.get("disp"), seen.get("plug"), seen.get("dc_asked")


def main():
  params = Params()
  params.remove(gate.SESSION)          # a deadline an earlier run left behind
  sm = messaging.SubMaster(['carState', 'selfdriveState', 'deviceState'])
  pm = messaging.PubMaster(['dcChargeBP'])
  logcan = messaging.sub_sock('can', timeout=200)
  trigger = Trigger()
  while True:
    sm.update(0)
    if not sm['deviceState'].started or not sm.seen['carState']:
      time.sleep(CHECK_S)
      continue
    cs, ss = sm['carState'], sm['selfdriveState']
    parked = str(cs.gearShifter) == "park" and cs.vEgo < 0.1 and not ss.enabled
    disp, plug, dc_asked = read_watch_window(logcan) if parked else (None, None, None)
    kind = trigger.step(time.monotonic(), parked, disp, plug, dc_asked)
    if kind is None:
      time.sleep(CHECK_S)
      continue
    mode = gate.mode(params)
    cloudlog.event("bp_dc_charge session start", kind=kind, mode=mode)
    why = "error"
    try:
      if mode == gate.MODE_OBD:
        try:
          why = run_session(kind, params, pm)
        finally:
          params.remove(gate.SESSION)
      if mode == gate.MODE_CAN or why == NO_OBD:
        if why == NO_OBD:
          cloudlog.event("bp_dc_charge no OBD-II answer: CAN mode for this charge")
        why = run_can_session(kind, params, pm)
    except Exception as e:   # any error ends the session; the device must go onroad again
      why = f"error {type(e).__name__}: {e}"
      cloudlog.exception("bp_dc_charge session error")
    finally:
      params.remove(gate.SESSION)
      pm.send('dcChargeBP', to_message(None, time.monotonic()))
    cloudlog.event("bp_dc_charge session end", reason=why)
    trigger.session_done()
    sm = messaging.SubMaster(['carState', 'selfdriveState', 'deviceState'])   # fresh: no carState from before the session


if __name__ == "__main__":
  main()
