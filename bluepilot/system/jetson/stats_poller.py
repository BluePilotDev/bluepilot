"""
bp_jetson_stats: the Jetson's health while parked, for the JetLink menus. manager runs it offroad only while a menu
shows the stats (stats.should_run), and stops it once nobody is looking.

Every SAMPLE_PERIOD_S it borrows the link from JetLink's owner the way a provisioning run does
(jetlink.comma.lending), says hello, asks the server for its state (STATE_REQ: the host's sensors, the engine's state,
frames served), and gives the link straight back. It never borrows while the owner says the link cannot be lent to
it: no Jetson on the USB link, the Jetson asleep (a borrow would wake it), or a provisioning run holding the link. The
owner lends to one borrower at a time, so each loan is held for one exchange, a second or two at most, and anything
that asks for the link in that time waits for it rather than failing.

Wake (the Big Model panel's button, stats.request_wake) is the one exception to the asleep rule: the next sample
borrows anyway, with WAKE_TIMEOUT_S to wait. The owner sees the borrow, presents the gadget again and the bind wakes the
Jetson; it lends once the host is back. The record says 'waking' meanwhile. Later samples find it awake, and each loan
restarts the owner's idle hold, so it stays awake while the panel is open and sleeps a minute after.

What it found goes to stats.RECORD for the menus, with the reason when there is no fresh sample.
"""
import time
from collections.abc import Callable

from openpilot.bluepilot.system.jetson import stats

SAMPLE_PERIOD_S = 2.0
# bounds for one exchange: the owner's answer, the hello, the state
BORROW_TIMEOUT_S = 2.0
# a Wake's borrow: the Jetson takes about 8 s to wake, then the owner binds the gadget and the host enumerates
WAKE_TIMEOUT_S = 30.0
LINK_DEADLINE_S = 2.0
POLL_S = 0.2
# the server's hello fields worth showing: what the Jetson is and runs
SERVER_FIELDS = ('device', 'backend', 'runtime_version', 'trt_version', 'protocol')
# the state's fields that are not the host's sensors
STATE_FIELDS = ('engine_state', 'detail', 'loaded', 'frames_served')


class JetLinkParts:
  """The JetLink pieces the poller uses, imported once. Raises ImportError without a usable JetLink checkout."""

  def __init__(self):
    from openpilot.bluepilot import jetlink_adapter
    if isinstance(jetlink_adapter.hooks(), jetlink_adapter._Off):
      raise ImportError("no usable JetLink")
    from jetlink.comma import gadget, lending
    from jetlink.openpilot import link
    self.gadget = gadget
    self.lending = lending
    self.link = link

  def owner(self) -> tuple[dict | None, bool]:
    record = self.gadget.owner_status()
    return record, record is not None and self.gadget.owner_alive(record)

  def borrow(self, timeout: float = BORROW_TIMEOUT_S):
    return self.lending.borrow(stats.PROCESS, timeout=timeout)

  def connect(self, log, loan):
    return self.link.connect(log, loan, deadline=LINK_DEADLINE_S, name=stats.PROCESS, wait=BORROW_TIMEOUT_S)


def split_state(state: dict) -> tuple[dict, dict]:
  """The STATE answer as (the host's sensors, the engine's fields)."""
  host = {k: v for k, v in state.items() if k not in STATE_FIELDS}
  engine = {k: state[k] for k in STATE_FIELDS if k in state}
  return host, engine


class Poller:
  def __init__(self, parts=None, log=None, write: Callable[[dict], None] = stats.write_record,
               clock: Callable[[], float] = time.monotonic, wake_requested: Callable[[], bool] = stats.wake_requested,
               clear_wake: Callable[[], None] = stats.clear_wake):
    self._parts = parts
    self._log = log
    self._write = write
    self._clock = clock
    self._wake_requested = wake_requested
    self._clear_wake = clear_wake
    self._last: dict | None = None

  def _logger(self):
    if self._log is None:
      from openpilot.common.swaglog import cloudlog
      self._log = cloudlog
    return self._log

  def _get_parts(self):
    if self._parts is None:
      self._parts = JetLinkParts()
    return self._parts

  def exchange(self, parts, borrow_timeout: float = BORROW_TIMEOUT_S) -> dict:
    """One loan: hello, state, and the link given back whatever happened."""
    loan = parts.borrow(borrow_timeout)
    if loan is None:
      raise LookupError('lent')
    client = None
    try:
      client = parts.connect(self._logger(), loan)
      hello = client.hello(timeout=LINK_DEADLINE_S)
      t0 = time.perf_counter()
      state = client.state(timeout=LINK_DEADLINE_S)
      round_trip_ms = (time.perf_counter() - t0) * 1e3
    finally:
      if client is not None:
        try:
          client.close()
        except Exception:
          pass
      loan.close()
    host, engine = split_state(state if isinstance(state, dict) else {})
    server = {k: hello[k] for k in SERVER_FIELDS if isinstance(hello, dict) and k in hello}
    return {'host': host, 'engine': engine, 'server': server, 'round_trip_ms': round(round_trip_ms, 1)}

  def sample(self) -> dict:
    """One record: a fresh sample, or why there is none, with the last good sample kept for the menus."""
    now = self._clock()
    try:
      parts = self._get_parts()
    except Exception:
      return {'ok': False, 'reason': 'no_jetlink', 'at': now}
    try:
      owner, alive = parts.owner()
      reason = stats.blocker(owner, alive)
    except Exception:
      reason = 'no_owner'
    timeout = BORROW_TIMEOUT_S
    if reason == 'asleep' and self._wake_requested():
      self._clear_wake()
      self._logger().warning(f"{stats.PROCESS}: waking the Jetson")
      try:
        self._write({'ok': False, 'reason': 'waking', 'at': now, 'sample': self._last})
      except OSError:
        pass
      reason, timeout = None, WAKE_TIMEOUT_S
    if reason is None:
      try:
        sample = self.exchange(parts, timeout)
        # stamped when it ends: a wake's exchange can outlast the readers' freshness window
        now = self._clock()
        self._last = {**sample, 'at': now}
        return {'ok': True, 'reason': None, 'at': now, 'sample': self._last}
      except LookupError:
        # not lent in time: something else has the link, or for a wake the Jetson never came back
        reason = 'lent' if timeout == BORROW_TIMEOUT_S else 'failed'
      except Exception as e:
        self._logger().warning(f"{stats.PROCESS}: no state from the Jetson: {e}")
        reason = 'failed'
      now = self._clock()
    return {'ok': False, 'reason': reason, 'at': now, 'sample': self._last}

  def run(self, should_stop: Callable[[], bool] = lambda: False, sleep: Callable[[float], None] = time.sleep) -> None:
    next_at = 0.0
    while not should_stop():
      if self._clock() >= next_at:
        record = self.sample()
        try:
          self._write(record)
        except OSError:
          pass
        next_at = self._clock() + SAMPLE_PERIOD_S
      sleep(POLL_S)


def main() -> None:
  try:
    Poller().run()
  except KeyboardInterrupt:
    pass   # manager's stop, between exchanges or in one: the loan's socket closes with the process


if __name__ == "__main__":
  main()
