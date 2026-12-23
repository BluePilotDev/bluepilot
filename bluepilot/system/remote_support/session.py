"""
Remote support: a temporary Tailscale session the user starts so a developer can SSH in. What the settings panel,
manager and bp_remote_support say to each other.

- The panel sets PARAM. manager runs bp_remote_support while PARAM is set and the car is parked (should_run).
  PARAM clears itself at every manager start and onroad transition, so a reboot or a drive ends the session.
- bp_remote_support fetches a pinned Tailscale build once, starts tailscaled with its state in memory, and writes
  RECORD (state, login link, who it joined, open SSH sessions, deadline) for the panel to draw.
- The panel ends a session by clearing PARAM; manager then stops bp_remote_support, which logs out and stops tailscaled.

This module imports nothing heavy: manager's process list and the UI read it.
"""
import json
import os
import re
import time
from pathlib import Path

PROCESS = 'bp_remote_support'
PARAM = 'BPRemoteSupport'
ALERT = 'Offroad_BPRemoteSupport'

# the longest a session can run; systemd also stops the session unit at this age (RuntimeMaxSec)
MAX_SESSION_S = 8 * 3600

# the pinned Tailscale static build (pkgs.tailscale.com/stable), checked before use
TAILSCALE_VERSION = '1.106.4'
TAILSCALE_URL = f'https://pkgs.tailscale.com/stable/tailscale_{TAILSCALE_VERSION}_arm64.tgz'
TAILSCALE_SHA256 = '60f9338104b1fef6cb1a9bfc2343ada46af245f31ec725851df267b8fa4d987d'

# the supporter's tailnet policy owns this tag and grants it nothing; see docs/how-to/remote-support.md
TAG = 'tag:support'
UNIT = 'bp-remote-support'
TUN = 'bpsupport0'  # its own interface, so a permanent Tailscale install on the device is left alone

# Where the login link is sent, so the supporter gets it without the user passing it on: a GlitchTip (Sentry API)
# project of its own, whose alert posts each new link to a private channel. A DSN can only add events, like the crash
# reporting one in bluepilot/system/sentry.py. Empty: the panel shows the link for the user to send by hand.
REPORT_DSN: str = 'https://e8e0ad7e31ea488bba7ff8ead095b8ce@glitchtip.bluepilot.dev/3'

# RECORD's state: the panel draws one screen per state
PREPARING = 'preparing'  # fetching or checking Tailscale
STARTING = 'starting'    # tailscaled is starting
WAITING = 'waiting'      # showing the login link until the supporter approves it
CONNECTED = 'connected'
ENDED = 'ended'          # `reason` says why
ERROR = 'error'          # `error` says what failed
ACTIVE_STATES = (PREPARING, STARTING, WAITING, CONNECTED)

# RECORD's `report`: whether the login link reached REPORT_DSN (absent when there is no REPORT_DSN)
REPORT_SENDING = 'sending'
REPORT_SENT = 'sent'
REPORT_FAILED = 'failed'  # the panel falls back to showing the link and its QR code

# bp_remote_support stamps RECORD's `heartbeat` this often; an active record older than STALE_S is a session whose
# process died (manager does not restart it), which the panel shows instead of a stale screen
HEARTBEAT_S = 3.0
STALE_S = 15.0


def shm_dir() -> Path:
  """RECORD, tailscaled's socket and state: tmpfs, gone at reboot. BP_REMOTE_SUPPORT_SHM moves it for tests."""
  return Path(os.environ.get('BP_REMOTE_SUPPORT_SHM', '/dev/shm/bp_remote_support'))


def install_dir() -> Path:
  """Where the Tailscale binaries are kept between sessions. BP_REMOTE_SUPPORT_DIR moves it for tests."""
  base = Path(os.environ.get('BP_REMOTE_SUPPORT_DIR', '/data/bluepilot/remote_support'))
  return base / f'tailscale_{TAILSCALE_VERSION}'


def record_path() -> Path:
  return shm_dir() / 'record.json'


def socket_path() -> Path:
  return shm_dir() / 'tailscaled.sock'


def should_run(started: bool, params, CP) -> bool:
  """manager: parked and the user asked for a session."""
  return not started and params.get_bool(PARAM)


def read_record(path: Path | None = None) -> dict:
  """The session's last record, or {} when there is none. Never raises: the panel draws whatever it gets."""
  path = record_path() if path is None else path
  try:
    with open(path) as f:
      record = json.load(f)
    return record if isinstance(record, dict) else {}
  except (OSError, ValueError):
    return {}


def write_record(record: dict, path: Path | None = None) -> None:
  """Replace RECORD in one step so the panel never reads half a file."""
  path = record_path() if path is None else path
  path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
  tmp = path.with_name(path.name + '.tmp')
  with open(tmp, 'w') as f:
    json.dump(record, f)
  os.replace(tmp, path)


def is_stale(record: dict, now: float | None = None) -> bool:
  """An active record whose process stopped stamping it. Wall time, as the record is."""
  if record.get('state') not in ACTIVE_STATES:
    return False
  beat = record.get('heartbeat')
  if not isinstance(beat, (int, float)):
    return False
  return (time.time() if now is None else now) - beat > STALE_S  # noqa: TID251  # the record's times are wall time


def hostname(dongle_id: str | None) -> str:
  """The device's name in the supporter's tailnet: bp-support-<dongle id>, so they can tell users apart."""
  dongle = re.sub(r'[^a-z0-9]', '', (dongle_id or '').lower())[:16]
  return f'bp-support-{dongle}' if dongle else 'bp-support'


def remaining_s(record: dict, now: float | None = None) -> float:
  """Seconds left before the session ends by itself; 0 without a deadline. Wall time, as the record is."""
  deadline = record.get('deadline')
  if not isinstance(deadline, (int, float)):
    return 0.0
  return max(0.0, deadline - (time.time() if now is None else now))  # noqa: TID251  # the record's times are wall time


def format_remaining(seconds: float) -> str:
  """7h 42m, 12m, or <1m."""
  minutes = int(seconds // 60)
  if minutes < 1:
    return '<1m'
  hours, minutes = divmod(minutes, 60)
  return f'{hours}h {minutes:02d}m' if hours else f'{minutes}m'
