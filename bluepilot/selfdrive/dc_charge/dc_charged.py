"""
BluePilot: the DC charge session for the F-150 Lightning charge screen (process bp_dc_charge, while BPDcChargeMode is
not off). The screen shows the power, the SOC, the cell and module temperatures and, with comma power, the charge-port
pin temperatures, the station's limits and what limits the power. Those last ones are not on the bus the comma harness
sees; the charge module answers them on the OBD-II port only (can_signals.py).

WATCH (onroad; this process only listens). Every CHECK_S with the truck in Park, stopped and not engaged, it reads up to
WINDOW_S of the `can` socket for 0x440, 0x368 and 0x449 (session.decode_watch_frame), and session.Trigger decides.

CAN mode (BPDcChargeMode 1). The device stays onroad. The session reads the bus 0 values in can_signals.py until
session.CanEndRules ends it (gear out of Park, plug out, not DC charging for 60 s, truck off).

OBD mode (BPDcChargeMode 2, needs the optional comma power). dcChargeBP goes out with holdOffroad set: hardwared keeps
the device offroad and pandad keeps the OBD-II port on (ELM327 with OBD multiplexing; the harness relay stays closed, so
the car's own systems work as they do without a comma) while that message is alive. Once card has stopped and
pandaStates shows that mode, the session reads the DIDs in dids.POLL every POLL_S through sendcan and can, with UDS
service 0x22 only (read, never write), and adds the bus 0 values that pass by meanwhile. session.EndRules ends it (gear
out of Park, plug out, ...); then the device goes onroad again, and the car is fingerprinted again as at any start. If
the OBD-II port gives no answer at all in the first NO_OBD_POLLS polls (no comma power), the rest of the charge runs in
CAN mode. If this process dies, dcChargeBP stops and the device goes onroad again within 10 s (SubMaster alive). The
truck cannot drive while the connector is plugged in.

A publisher thread sends dcChargeBP once a second whatever the main thread does, so a slow poll leaves no gap.
"""
import math
import threading
import time

from opendbc.car.can_definitions import CanData
from opendbc.car.uds import CanClient, InvalidSubAddressError, IsoTpMessage, MessageTimeoutError, NegativeResponseError

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.pandad import can_list_to_can_capnp

from openpilot.bluepilot.selfdrive.dc_charge import gate
from openpilot.bluepilot.selfdrive.dc_charge.can_signals import CanValues
from openpilot.bluepilot.selfdrive.dc_charge.dids import MODULES, POLL
from openpilot.bluepilot.selfdrive.dc_charge.dids import decode as decode_signal
from openpilot.bluepilot.selfdrive.dc_charge.message import FLOAT_FIELDS     # a ChargeState row or summary key fills each
from openpilot.bluepilot.selfdrive.dc_charge.session import CanEndRules, ChargeState, EndRules, Trigger, decode_watch_frame, num

CHECK_S = 3.0          # WATCH: s between checks
WINDOW_S = 3.0         # WATCH: s of `can` read per check (0x440 is 1 Hz)
POLL_S = 2.0           # SESSION: s between polls
READY_S = 20.0         # OBD: s to wait for card stopped and the OBD-II port on
OBD_BUS = 1            # panda bus 1: the OBD-II port with OBD multiplexing
READ_TIMEOUT_S = 0.3
PENDING_TIMEOUT_S = 2.0
NO_OBD_POLLS = 3       # OBD: no answer at all in this many first polls: no comma power, go on in CAN mode
NO_OBD = "no answer on the OBD-II port"



class CanSockets:
  """can_send / can_recv for opendbc's CanClient, over pandad's sendcan and can sockets."""

  def __init__(self, sendcan, logcan, bus0: CanValues | None = None):
    self.sendcan, self.logcan, self.bus0 = sendcan, logcan, bus0

  def can_send(self, addr: int, dat: bytes, bus: int) -> None:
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


def poll(clients: dict[int, CanClient]) -> tuple[dict, set[str]]:
  """One read of each DID: (values by name, the names whose read failed). A timeout, a negative response or a broken
  ISO-TP frame is a failed read; any other error is a bug and ends the session."""
  row: dict = {}
  failed: set[str] = set()
  for d in POLL:
    try:
      data = read_did(IsoTpMessage(clients[d.tx], timeout=READ_TIMEOUT_S), d.did)
      for sig in d.signals:
        row[sig.name] = decode_signal(sig, data)
    except (MessageTimeoutError, NegativeResponseError, InvalidSubAddressError):
      failed.update(sig.name for sig in d.signals)
    except Exception as e:
      if not str(e).startswith("isotp"):     # opendbc raises a bare Exception for a broken ISO-TP frame
        raise
      failed.update(sig.name for sig in d.signals)
    time.sleep(0.01)
  return row, failed


def nan(v) -> float:
  x = num(v)
  return math.nan if x is None else float(x)


def to_message(state: ChargeState | None, now: float, hold_offroad: bool = False):
  msg = messaging.new_message('dcChargeBP', valid=True)
  out = msg.dcChargeBP
  if state is None:
    return msg
  out.active = True
  out.holdOffroad = hold_offroad
  out.obd = state.obd
  out.dcStatus = str(state.row.get("dcStatus") or "")
  out.limit = state.limit
  values = {**state.row, **state.summary(now)}
  for name in FLOAT_FIELDS:
    setattr(out, name, nan(values.get(name)))
  points = out.init('history', len(state.hist))
  for p, (t, kw, limit) in zip(points, state.hist, strict=True):
    p.t, p.powerKw, p.limit = t, kw, limit
  return msg


class Publisher:
  """Sends dcChargeBP once a second from its own thread while a session runs, and one message with active false at the
  end. The main thread changes the state only under `lock`."""

  def __init__(self):
    self.pm = messaging.PubMaster(['dcChargeBP'])
    self.lock = threading.Lock()
    self.state: ChargeState | None = None
    self.hold_offroad = False
    self._stop = threading.Event()
    self._thread: threading.Thread | None = None

  def begin(self, state: ChargeState, hold_offroad: bool) -> None:
    with self.lock:
      self.state, self.hold_offroad = state, hold_offroad
    self._send()
    if self._thread is None:
      self._stop.clear()
      self._thread = threading.Thread(target=self._run, name="bp_dc_charge_pub", daemon=True)
      self._thread.start()

  def end(self) -> None:
    self._stop.set()
    if self._thread is not None:
      self._thread.join()
      self._thread = None
    with self.lock:
      self.state, self.hold_offroad = None, False
    self._send()

  def _send(self) -> None:
    with self.lock:
      msg = to_message(self.state, time.monotonic(), self.hold_offroad)
    self.pm.send('dcChargeBP', msg)

  def _run(self) -> None:
    while not self._stop.wait(1.0):
      self._send()


def obd_ready(sm: messaging.SubMaster) -> bool:
  """Offroad, card stopped (the manager stops it when the device goes offroad), and the panda in ELM327 mode with OBD
  multiplexing (safety param 0)."""
  if sm['deviceState'].started or not sm.seen['pandaStates'] or not sm.seen['managerState']:
    return False
  if any(p.name == "card" and p.running for p in sm['managerState'].processes):
    return False
  ps = sm['pandaStates']
  return len(ps) > 0 and str(ps[0].safetyModel) == "elm327" and ps[0].safetyParam == 0


def run_obd_session(kind: str, params: Params, pub: Publisher) -> str:
  t0 = time.monotonic()
  state = ChargeState(t0)
  pub.begin(state, hold_offroad=True)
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
    rules = EndRules(kind)
    polls = 0
    while True:
      t_poll = time.monotonic()
      row, failed = poll(clients)
      polls += 1
      now = time.monotonic()
      with pub.lock:
        state.obd = state.obd or len(row) > 0
        if not state.obd and polls >= NO_OBD_POLLS:
          return NO_OBD
        state.update({**bus0.row(), **{k: v for k, v in row.items() if v is not None}}, now)
      why = rules.step(row, failed, now, now - t0)
      if why is None and gate.mode(params) != gate.MODE_OBD:
        why = "changed in the settings"
      if why is not None:
        return why
      time.sleep(max(0.0, POLL_S - (time.monotonic() - t_poll)))
  finally:
    del sendcan, logcan


def run_can_session(params: Params, pub: Publisher) -> str:
  """CAN mode: the device stays onroad; bus 0 values only."""
  t0 = time.monotonic()
  state = ChargeState(t0)
  pub.begin(state, hold_offroad=False)
  sm = messaging.SubMaster(['carState', 'deviceState'])
  logcan = messaging.sub_sock('can', timeout=100)
  try:
    bus0 = CanValues()
    rules = CanEndRules()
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
        with pub.lock:
          state.update(row, now)
        gear = str(sm['carState'].gearShifter) if sm.seen['carState'] else None
        why = rules.step(sm['deviceState'].started, gear, plug, row.get("dcStatus"), now, now - t0)
        if why is None and gate.mode(params) == gate.MODE_OFF:
          why = "turned off in the settings"
        if why is not None:
          return why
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


def run_session(kind: str, params: Params, pub: Publisher) -> str:
  mode = gate.mode(params)
  why = ""
  if mode == gate.MODE_OBD:
    why = run_obd_session(kind, params, pub)
    if why == NO_OBD:
      cloudlog.event("bp_dc_charge no OBD-II answer: CAN mode for this charge")
  if mode == gate.MODE_CAN or why == NO_OBD:
    why = run_can_session(params, pub)
  return why


def main():
  params = Params()
  pub = Publisher()
  sm = messaging.SubMaster(['carState', 'selfdriveState', 'deviceState'])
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
    cloudlog.event("bp_dc_charge session start", kind=kind, mode=gate.mode(params))
    try:
      why = run_session(kind, params, pub)
    except Exception as e:   # the session ends on any error, and the device must go onroad again: report it and go on
      why = f"error {type(e).__name__}: {e}"
      cloudlog.exception("bp_dc_charge session error")
    finally:
      pub.end()
    cloudlog.event("bp_dc_charge session end", reason=why)
    trigger.session_done()
    sm = messaging.SubMaster(['carState', 'selfdriveState', 'deviceState'])   # fresh: no carState from before the session


if __name__ == "__main__":
  main()
