"""One short, authenticated Bluetooth discovery at a time. The worker owns all of its cereal sockets."""
from collections.abc import Callable
import json
import threading
import time

from bluepilot.system.bluetooth import dbc_brand, dbc_lookup
from bluepilot.system.bluetooth.can_signals import Matcher

PREPARE, POLL, STOP, BEGIN, DEFINITIONS = 13, 14, 15, 16, 17
OPERATIONS = (PREPARE, POLL, STOP, BEGIN, DEFINITIONS)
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
  def __init__(self, identifier: int, authorized: Callable[[], bool]):
    self.identifier = identifier
    self.definitions = dbc_lookup.Lookup()
    self.brand: str | None = None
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
      if now >= self.deadline or now - opened >= MAX_SECONDS:
        self._publish({"error": "expired"})
        return
      if now >= next_auth:
        if not self.authorized():
          self._publish({"error": "disabled"})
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
      if result is not None:
        self._publish(result)
      elif self.toggle is None:
        if now - opened >= PREPARE_SECONDS:
          self._publish({"error": "expired"})
          return
        self._publish({"phase": "ready"})
      else:
        if matcher is None or source is None:
          source = messaging.sub_sock("can", conflate=False)
          matcher = Matcher(self.toggle, time.monotonic_ns())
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
            matcher = source = None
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

  def command(self, operation: int, argument: int) -> bytes:
    identifier = argument >> 1 if operation == BEGIN else argument
    state = self._handle(operation, identifier, bool(argument & 1))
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

  def _handle(self, operation: int, identifier: int, toggle: bool) -> dict:
    if not 0 < identifier <= 0x7fffff:
      return {"error": "invalid"}
    if operation == STOP:
      if self.capture is not None and self.capture.identifier == identifier:
        self.close()
      return {"phase": "stopped"}
    if not self.authorized():
      self.close()
      return {"error": "disabled"}
    if operation == PREPARE:
      if self.capture is not None and not self.capture.stop.is_set():
        return {"error": "busy"}
      self.capture = Capture(identifier, self.authorized)
      self.capture.thread.start()
      return {"phase": "checking"}
    if self.capture is None or identifier != self.capture.identifier or operation not in (BEGIN, POLL):
      return {"error": "expired"}
    return self.capture.poll(toggle if operation == BEGIN else None)
