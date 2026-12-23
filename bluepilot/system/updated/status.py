"""
BluePilot: what the updater is doing, for the Software panel and the home's Software card.

The stock updater (openpilot/system/updated/updated.py) says only a state word (UpdaterState: idle, checking...,
downloading..., finalizing update...) and a failure count. BluePilot's wrapper (updated_bp.py) adds two params:

- BPUpdaterStatus (cleared at each manager start): the phase it is in with its progress, the last check's result
  against origin, the last failure's reason, and its pid, so the UI can tell an updater that isn't running.
- BPUpdaterHistory (persistent): what happened, newest last, HISTORY_LEN at most: an update found, downloaded,
  installed, a failure and the recovery after it, a local build kept, a leftover updater stopped, an AGNOS download.

Both are JSON. Writers are the updater only; the UI reads them on a timer, never per frame.
"""
import time
from dataclasses import dataclass, field

STATUS_PARAM = "BPUpdaterStatus"
HISTORY_PARAM = "BPUpdaterHistory"
HISTORY_LEN = 40
WRITE_INTERVAL = 1.0  # s between progress writes; anything else is written at once
PROGRESS_FIELDS = {"detail", "percent", "done_bytes", "rate"}

# phases, in the order an update goes through them
IDLE = "idle"                # between attempts: next_check says when the next one is
PREPARING = "preparing"      # the staging area (an overlay over this build) is made or checked
CHECKING = "checking"        # git ls-remote: what origin has
DOWNLOADING = "downloading"  # git fetch
APPLYING = "applying"        # checkout, submodules
LFS = "lfs"                  # the checkout's large files
AGNOS = "agnos"              # the OS update the new build needs, written to the other slot
FINALIZING = "finalizing"    # the copy that is swapped in at the next start
WORK_PHASES = (PREPARING, CHECKING, DOWNLOADING, APPLYING, LFS, AGNOS, FINALIZING)

# the last check's result
UP_TO_DATE = "up_to_date"
AVAILABLE = "available"      # origin has something else for the target branch
SWITCH = "switch"            # another branch picked
KEPT_LOCAL = "kept_local"    # origin's commit is older than this build, which wasn't installed from origin
DIVERGED = "diverged"        # both have commits the other lacks: the update replaces the local ones
FAILED = "failed"
OFFLINE = "offline"          # origin couldn't be reached (no internet): not a failure
NOT_ON_ORIGIN = "not_on_origin"  # origin answered without the target branch: nothing to update from, not a failure

# history entries
FOUND = "found"
DOWNLOADED = "downloaded"
INSTALLED = "installed"
FAILURE = "failure"
RECOVERED = "recovered"
LOCAL = "local"
ORPHAN = "orphan"
REPAIRED = "repaired"        # files in the checkout another user owned were given back to the updater
AGNOS_EVENT = "agnos"

VALID_TIME = 1_700_000_000  # before this the clock wasn't set (2023-11): the UI says "time unknown"


def wall_time() -> float:
  """The wall clock: the status's and history's times are shown as dates and kept across reboots, not durations."""
  return time.time()  # noqa: TID251


@dataclass
class Status:
  pid: int = 0
  started: float = 0.0
  phase: str = IDLE
  phase_since: float = 0.0
  detail: str = ""
  percent: float | None = None
  done_bytes: int | None = None
  rate: float | None = None           # bytes/s
  next_check: float = 0.0             # while idle: when the next attempt starts (0: unknown)
  check: dict = field(default_factory=dict)  # at, result, branch, local, remote, ahead, behind, online; offline: reason
  error: dict = field(default_factory=dict)  # at, text, reason (updated_bp.failure_reason)
  failures: int = 0
  agnos: dict = field(default_factory=dict)  # from, to, part, index, count

  def to_dict(self) -> dict:
    return dict(self.__dict__)

  @staticmethod
  def from_dict(d) -> "Status":
    """Known keys of the right kind; anything else keeps its default (a param from another version)."""
    s = Status()
    for k, v in (d.items() if isinstance(d, dict) else ()):
      if k not in s.__dict__:
        continue
      default = getattr(s, k)
      number = isinstance(v, (int, float)) and not isinstance(v, bool)
      if (isinstance(default, dict) and isinstance(v, dict)) or (isinstance(default, str) and isinstance(v, str)) or \
         (k in ("percent", "done_bytes", "rate") and (v is None or number)) or \
         (isinstance(default, (int, float)) and number):
        setattr(s, k, v)
    return s


@dataclass(frozen=True)
class Event:
  t: float
  kind: str
  title: str
  detail: str = ""


def read_status(params) -> Status | None:
  """None while no BluePilot updater has written this boot (not started yet, stock updater, or updates off)."""
  try:
    d = params.get(STATUS_PARAM)
  except Exception:
    return None
  return Status.from_dict(d) if isinstance(d, dict) else None


def read_history(params) -> list[Event]:
  try:
    raw = params.get(HISTORY_PARAM)
  except Exception:
    return []
  events = []
  for e in raw if isinstance(raw, list) else []:
    if isinstance(e, dict) and isinstance(e.get("kind"), str) and isinstance(e.get("title"), str):
      try:
        events.append(Event(float(e.get("t", 0)), e["kind"], e["title"], str(e.get("detail", ""))))
      except (TypeError, ValueError):
        continue
  return events


class StatusWriter:
  """The updater's side: keeps the Status and writes it."""

  def __init__(self, params, clock=None):
    self._params = params
    self._clock = clock or wall_time
    self._last_write = 0.0
    self.status = Status()

  def update(self, force: bool = False, **fields) -> None:
    """Progress alone (PROGRESS_FIELDS) is written at most once per WRITE_INTERVAL; anything else at once."""
    s = self.status
    if "phase" in fields and fields["phase"] != s.phase:
      s.phase_since = self._clock()
      s.detail, s.percent, s.done_bytes, s.rate = "", None, None, None
    for k, v in fields.items():
      setattr(s, k, v)
    now = self._clock()
    if force or not set(fields) <= PROGRESS_FIELDS or now - self._last_write >= WRITE_INTERVAL:
      self._write(now)

  def _write(self, now: float) -> None:
    self._last_write = now
    try:
      self._params.put(STATUS_PARAM, self.status.to_dict(), block=True)
    except Exception:
      pass  # a status that can't be written must never stop an update

  def add_event(self, kind: str, title: str, detail: str = "") -> None:
    append_event(self._params, Event(self._clock(), kind, title, detail))


def append_event(params, event: Event) -> None:
  try:
    history = params.get(HISTORY_PARAM)
    history = history if isinstance(history, list) else []
    history.append(event.__dict__)
    params.put(HISTORY_PARAM, history[-HISTORY_LEN:], block=True)  # read back by the next append
  except Exception:
    pass
