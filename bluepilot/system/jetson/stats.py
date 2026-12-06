"""
The Jetson's stats while parked: what the JetLink menus, manager and bp_jetson_stats say to each other.

While the big model drives, modelDataV2BP carries the Jetson's health (bluepilot/jetlink_adapter/telemetry.py).
Parked, nothing asks the Jetson for it, so bp_jetson_stats does, and only while someone is looking:

- A JetLink menu that shows the stats touches WANTED, at most once a second, while it draws them.
- manager runs bp_jetson_stats offroad while WANTED is fresh (should_run), and stops it once it goes stale.
- bp_jetson_stats asks the Jetson for its state over a short loan of the link, and writes RECORD.

This module imports nothing heavy: manager's process list and the UI read it.
"""
import json
import os
import time
from pathlib import Path

PROCESS = 'bp_jetson_stats'
WANTED_NAME = 'stats_wanted'
RECORD_NAME = 'stats.json'
WAKE_NAME = 'wake'
# a menu touches WANTED this often while it shows the stats, and manager keeps the poller for this long after the last
TOUCH_PERIOD_S = 1.0
WANTED_FOR_S = 5.0

# a Wake tap asks for this long: the poller takes it at its next sample, which manager starts within a few seconds
WAKE_FOR_S = 15.0

# why there is no fresh sample: the record's `reason`. 'waking': a Wake tap's borrow is waiting for the Jetson
REASONS = ('no_jetlink', 'link_off', 'not_usb', 'no_owner', 'no_host', 'asleep', 'waking', 'busy', 'lent', 'failed')


def shm_dir() -> Path:
  """Where WANTED and RECORD live: tmpfs, gone at reboot. BP_JETSON_SHM moves it for tests."""
  return Path(os.environ.get('BP_JETSON_SHM', '/dev/shm/bp_jetson'))


def wanted_path() -> Path:
  return shm_dir() / WANTED_NAME


def record_path() -> Path:
  return shm_dir() / RECORD_NAME


def touch_wanted(path: Path | None = None) -> None:
  """A menu shows the stats now. Never raises: a menu that cannot ask still draws."""
  path = wanted_path() if path is None else path
  try:
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    path.touch()
  except OSError:
    pass


def is_wanted(path: Path | None = None, now: float | None = None) -> bool:
  """Did a menu ask within WANTED_FOR_S? File times are wall time."""
  path = wanted_path() if path is None else path
  try:
    age = (time.time() if now is None else now) - path.stat().st_mtime  # noqa: TID251  # file mtimes are wall time
  except OSError:
    return False
  return -WANTED_FOR_S < age < WANTED_FOR_S


def wake_path() -> Path:
  return shm_dir() / WAKE_NAME


def request_wake(path: Path | None = None) -> None:
  """Wake was tapped: the poller borrows the link once even though the Jetson is asleep, and the borrow presents the
  gadget again, which wakes it. Never raises."""
  path = wake_path() if path is None else path
  try:
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    path.touch()
  except OSError:
    pass


def wake_requested(path: Path | None = None, now: float | None = None) -> bool:
  """Was Wake tapped within WAKE_FOR_S? File times are wall time."""
  path = wake_path() if path is None else path
  try:
    age = (time.time() if now is None else now) - path.stat().st_mtime  # noqa: TID251  # file mtimes are wall time
  except OSError:
    return False
  return -WAKE_FOR_S < age < WAKE_FOR_S


def clear_wake(path: Path | None = None) -> None:
  path = wake_path() if path is None else path
  try:
    path.unlink(missing_ok=True)
  except OSError:
    pass


def should_run(started: bool, params, CP) -> bool:
  """manager's gate: parked, the link set to USB (a Jetson, Mac or PC; an iOS link is a phone), and a menu looking.
  A stat of a file and a param read at manager's rate."""
  if started or not is_wanted():
    return False
  try:
    return int(params.get('JetlinkLink', return_default=True) or 0) == 1
  except (TypeError, ValueError):
    return False


def write_record(record: dict, path: Path | None = None) -> None:
  """The poller's answer, written whole (a rename), so a reader never sees half of it."""
  path = record_path() if path is None else path
  path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
  tmp = path.with_name(path.name + '.tmp')
  tmp.write_text(json.dumps(record))
  os.replace(tmp, path)


def read_record(path: Path | None = None) -> dict | None:
  path = record_path() if path is None else path
  try:
    record = json.loads(path.read_text())
  except (OSError, ValueError):
    return None
  return record if isinstance(record, dict) else None


def blocker(owner: dict | None, owner_alive: bool) -> str | None:
  """Why the poller must not borrow the link now, from JetLink's owner status record, or None when it may:
  the owner is there and idle, a Jetson is on the USB link and awake, and no provisioning run holds the link."""
  if owner is None or not owner_alive:
    return 'no_owner'
  if owner.get('link') != 'usb':
    return 'not_usb'
  if owner.get('dormant'):
    return 'asleep'
  if not owner.get('present'):
    return 'no_host'
  if owner.get('worker'):
    return 'busy'
  return None
