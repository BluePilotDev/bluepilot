"""One short, authenticated Bluetooth discovery at a time. The worker owns all of its cereal sockets."""
from collections.abc import Callable
import json
import threading
import time

from bluepilot.system.bluetooth import can_capture, dbc_brand, dbc_lookup
from bluepilot.system.bluetooth.can_signals import Matcher

PREPARE, POLL, STOP, BEGIN, DEFINITIONS = 13, 14, 15, 16, 17
TRACE, VERIFY = 18, 19
PASSIVE, RECHECK = 20, 21
PREPARE_EVENTS, PASSIVE_EVENT = 22, 23
OPERATIONS = (PREPARE, POLL, STOP, BEGIN, DEFINITIONS, TRACE, VERIFY, PASSIVE, RECHECK, PREPARE_EVENTS, PASSIVE_EVENT)
STATE = ["carState", "selfdriveState", "selfdriveStateSP", "carControl"]
LEASE = 1.5
MAX_SECONDS = 120
PREPARE_SECONDS = 60  # leave time for all four rounds and the results within MAX_SECONDS
MAX_AGE_NS = 200_000_000
_OWNER = threading.Lock()


def refusal(sm, now_ns: int) -> str | None:
  """Onroad is an ignition profile. Independently require fresh Park, standstill and no assistance."""
  if any(not sm.seen[s] or not sm.valid[s] or not sm.alive[s] or
         not 0 <= now_ns - sm.logMonoTime[s] < MAX_AGE_NS for s in STATE):
    return "stale"
  car, drive, mads, control = sm["carState"], sm["selfdriveState"], sm["selfdriveStateSP"].mads, sm["carControl"]
  if not car.canValid or car.canTimeout:
    return "stale"
  if str(car.gearShifter) != "park" or not car.standstill or car.vEgoRaw != 0 or not abs(car.vEgo) < .01:
    return "park"
  if (drive.enabled or drive.active or mads.enabled or mads.active or str(mads.state) != "disabled" or
      control.enabled or control.latActive or control.longActive or car.cruiseState.enabled):
    return "engaged"
  return None


class Capture:
  def __init__(self, identifier: int, authorized: Callable[[], bool], header: tuple[int, int, int] | None = None,
               events: bool = False, references: can_capture.References = ()):
    self.identifier = identifier
    self.events = events
    self.references = references
    self.header = header
    self.passive: can_capture.PassiveReplay | None = None
    self.definitions = dbc_lookup.Lookup()
    self.brand: str | None = None
    self.vehicle: str | None = None
    self.traces: dict = {}
    self.replay: can_capture.ReplayWindow | None = None
    self.authorized = authorized
    self.stop = threading.Event()
    self.toggle: bool | None = None
    self.deadline = time.monotonic() + LEASE
    self.state = (time.monotonic(), {"phase": "checking"})
    self.thread = threading.Thread(target=self._run, daemon=True, name="can-discovery")

  def _publish(self, state: dict) -> None:
    self.state = (time.monotonic(), state)

  def poll(self, begin: bool | None = None) -> dict:
    now = time.monotonic()
    stamp, state = self.state
    if "error" in state:
      return state
    if self.stop.is_set() or now >= self.deadline or now - stamp > .4:
      self.stop.set()
      return {"error": "expired"}
    self.deadline = now + LEASE
    if begin is not None:
      if state["phase"] != "ready" or self.toggle is not None:
        return {"error": "not_ready"}
      self.toggle = begin
      return {"phase": "starting"}
    if self.toggle is not None and state["phase"] == "ready":
      return {"phase": "starting"}
    return state

  def _run(self) -> None:
    if not _OWNER.acquire(blocking=False):
      self._publish({"error": "busy"})
      return
    try:
      self._listen()
    except ValueError as error:
      self._publish({"error": str(error) if str(error) in ("can_gap", "capacity") else "unavailable"})
    except Exception:
      # Never send exception text, frame contents or vehicle identifiers to the phone or logs.
      self._publish({"error": "unavailable"})
    finally:
      self.stop.set()
      _OWNER.release()

  def _listen(self) -> None:
    from openpilot.cereal import messaging

    sm = messaging.SubMaster(STATE, frequency=50)
    opened = time.monotonic()
    next_auth = opened
    ready = False
    source = None
    matcher = None
    result = None
    while not self.stop.is_set():
      now = time.monotonic()
      expires = self.replay.expires if self.replay else opened + MAX_SECONDS
      if now >= self.deadline or (not self.header and now >= expires):
        self._publish({"error": "expired"})
        return
      if now >= next_auth:
        if not self.authorized():
          self._publish({"error": "disabled"})
          return
        if self.vehicle and self.vehicle != can_capture.current_vehicle():
          self._publish({"error": "stale"})
          return
        next_auth = now + .2

      sm.update(0)
      reason = refusal(sm, time.monotonic_ns())
      if reason:
        if not ready and reason == "stale" and now - opened < 1:
          self._publish({"phase": "checking"})
          self.stop.wait(.02)
          continue
        self._publish({"error": reason})
        return
      ready = True
      if self.header:
        if self.passive is None or source is None:
          self.vehicle = can_capture.current_vehicle()
          if not self.vehicle:
            self._publish({"error": "vehicle"})
            return
          source = messaging.sub_sock("can", conflate=False)
          self.passive = can_capture.PassiveReplay(self.header, time.monotonic_ns(), self.references)
        for _ in range(32):
          batch = messaging.recv_one_or_none(source)
          if batch is None:
            break
          error = self.passive.observe(batch, time.monotonic_ns())
          del batch
          if error:
            self._publish({"error": error})
            return
        error = self.passive.failure(time.monotonic_ns())
        if error:
          self._publish({"error": error})
          return
        evidence = {"references": self.references, "eventSeen": self.passive.event_seen} if self.references else {}
        self._publish({"phase": "matched" if self.passive.window else "observing", "header": self.header, "vehicle": self.vehicle,
                       **evidence})
      elif result is not None:
        if self.replay and source is not None:
          for _ in range(32):
            batch = messaging.recv_one_or_none(source)
            if batch is None:
              break
            self.replay.observe(batch, time.monotonic_ns())
            del batch
          selected = self.replay.selected
          if selected and not self.replay.current(selected, time.monotonic_ns()):
            self._publish({"error": "signal_lost"})
            return
        self._publish(result)
      elif self.toggle is None:
        if now - opened >= PREPARE_SECONDS:
          self._publish({"error": "expired"})
          return
        self._publish({"phase": "ready"})
      else:
        if matcher is None or source is None:
          self.vehicle = can_capture.current_vehicle()
          source = messaging.sub_sock("can", conflate=False)
          matcher = Matcher(self.toggle, time.monotonic_ns(), events=self.events)
        # A bounded drain cannot starve the vehicle and session checks, even on a backed-up socket.
        for _ in range(32):
          batch = messaging.recv_one_or_none(source)
          if batch is None:
            break
          if not 0 <= time.monotonic_ns() - batch.logMonoTime < MAX_AGE_NS:
            raise ValueError("can_gap")
          if matcher.ingest(batch):
            del batch
            result = matcher.result()
            if self.vehicle:
              self.traces = can_capture.traces(matcher, result)
            matcher = None
            if self.traces:
              self.replay = can_capture.ReplayWindow(self.traces, time.monotonic())
            else:
              source = None
            break
        if matcher is not None:
          now_ns = time.monotonic_ns()
          if now_ns - matcher.last_ns > MAX_AGE_NS:
            raise ValueError("can_gap")
          ms = (now_ns - matcher.start_ns) // 1_000_000
          if ms < matcher.duration:
            self._publish(matcher.cue(ms))
      self.stop.wait(.02)


class Discovery:
  def __init__(self, authorized: Callable[[], bool]):
    self.authorized = authorized
    self.capture: Capture | None = None

  def close(self) -> None:
    if self.capture is not None:
      self.capture.stop.set()
      self.capture = None

  def command(self, operation: int, argument: int, data: bytes = b"") -> bytes:
    identifier = argument >> 1 if operation in (BEGIN, VERIFY) else argument
    if operation == RECHECK:
      capture = self.capture
      state = self._handle(POLL, identifier, False)
      if capture and capture.passive and state.get("phase") == "matched":
        if not capture.vehicle or capture.vehicle != can_capture.current_vehicle():
          self.close()
          state = {"error": "vehicle"}
        else:
          error = capture.passive.verify(time.monotonic_ns())
          if error or capture.stop.is_set():
            state = {"error": error or "expired"}
          else:
            state = {**state, "phase": "verified"}
      elif "error" not in state:
        state = {"error": "not_ready"}
    elif operation in (TRACE, VERIFY):
      # Phone supplies only the run ID. No arbitrary bus, address or bit reads.
      capture = self.capture
      state = self._handle(POLL, identifier, False)
      if capture is not None and state.get("phase") == "done":
        if not capture.traces or not capture.vehicle or capture.vehicle != can_capture.current_vehicle():
          state = {"vehicle": None}
        elif operation == TRACE:
          state = {"vehicle": capture.vehicle, **capture.traces}
        else:
          kind = "pulses" if argument & 1 else "matches"
          error = capture.replay.verify(kind, time.monotonic_ns()) if capture.replay else "no_match"
          state = {"error": error} if error else {"vehicle": capture.vehicle, "kind": kind, "row": capture.traces[kind][:5]}
          if not error and len(capture.traces[kind]) == 7:
            state["references"] = capture.traces[kind][6]
      elif "error" not in state:
        state = {"error": "not_ready"}
    else:
      state = self._handle(operation, identifier, bool(argument & 1), data)
    return json.dumps({"v": 1, "id": identifier, **state}, separators=(",", ":")).encode()

  def definitions(self, identifier: int, offset: int) -> bytes:
    # Only the completed run supplies addresses. Recheck its authorization and vehicle status for every page.
    capture = self.capture
    state = self._handle(POLL, identifier, False)
    if capture is None or state.get("phase") != "done":
      return dbc_lookup.failure(identifier, offset)
    targets = frozenset((row[1], row[2]) for row in state["matches"] + state["pulses"])
    if capture.brand is None:
      capture.brand = dbc_brand.current()
    return capture.definitions.page(identifier, offset, capture.brand, targets)

  def _handle(self, operation: int, identifier: int, toggle: bool, data: bytes = b"") -> dict:
    if not 0 < identifier <= 0x7fffff:
      return {"error": "invalid"}
    if operation == STOP:
      if self.capture is not None and self.capture.identifier == identifier:
        self.close()
      return {"phase": "stopped"}
    if not self.authorized():
      self.close()
      return {"error": "disabled"}
    if operation in (PREPARE, PREPARE_EVENTS, PASSIVE, PASSIVE_EVENT):
      if self.capture is not None and not self.capture.stop.is_set():
        return {"error": "busy"}
      header = can_capture.passive_header(data[:6]) if operation in (PASSIVE, PASSIVE_EVENT) else None
      references = can_capture.event_references(data) if operation == PASSIVE_EVENT else ()
      if (operation == PASSIVE and (not header or len(data) != 6)) or (operation == PASSIVE_EVENT and not references):
        return {"error": "invalid"}
      self.capture = Capture(identifier, self.authorized, header, operation == PREPARE_EVENTS, references)
      self.capture.thread.start()
      return {"phase": "checking"}
    if self.capture is None or identifier != self.capture.identifier or operation not in (BEGIN, POLL):
      return {"error": "expired"}
    return self.capture.poll(toggle if operation == BEGIN else None)
