"""
Companion remote access: the comma's own node on its owner's tailnet, so the paired Companion can reach the parked
comma from anywhere. What manager, bp_companion_tailnet and the Companion service say to each other.

- The Companion turns it on over a sealed session (bluetooth/session.py, TAILNET), which sets PARAM. manager runs
  bp_companion_tailnet while PARAM or SIGN_OUT is set and the car is parked (should_run).
- bp_companion_tailnet runs tailscaled in userspace mode as the openpilot user, with its state under /data so the
  comma stays signed in, and writes RECORD (state, sign-in link, tailnet address) for the Companion service.
- In userspace mode tailscaled makes no interface, route or ip rule and needs no root. It hands a peer's TCP connection
  to this node's tailnet address to 127.0.0.1 on the same port, where the Companion service listens on PORT
  (bluetooth/lan.py) and runs the same sealed session as Bluetooth and Wi-Fi.
- Remote support (bluepilot/system/remote_support) runs its own kernel-mode node as root. The two share no interface,
  routing table, ip rule, socket, state, systemd unit or param, and both may run at once. This node may run remote
  support's downloaded binaries, read-only, and otherwise downloads its own copy into its own folder.
- SIGN_OUT: the next run logs out, erases the state and clears SIGN_OUT. A drive or a reboot only pauses the node.

This module imports nothing heavy: manager's process list and the Companion service (which runs as root) read it.
"""
import json
import os
import re
import time
from ipaddress import IPv4Address, IPv4Network
from pathlib import Path

PROCESS = 'bp_companion_tailnet'
PARAM = 'BPCompanionTailnet'
SIGN_OUT = 'BPCompanionTailnetSignOut'
# Set only on the comma's own Companion page: a phone on the tailnet may change settings too
# (bluetooth/session.py, REMOTE_SETTINGS_COMMANDS). Off, it reads them only.
REMOTE_SETTINGS = 'BPCompanionRemoteSettings'

# The Companion session's port on loopback, which a phone on the tailnet reaches at this node's address. Below Linux's
# ephemeral range, so an outgoing connection never holds it.
PORT = 19736

# Tailscale gives its nodes addresses in the shared address space
TAILNET_RANGE = IPv4Network('100.64.0.0/10')

# RECORD's state
PREPARING = 'preparing'  # finding or downloading Tailscale
STARTING = 'starting'    # tailscaled is starting or reconnecting
SIGN_IN = 'sign_in'      # waiting for the owner to open the sign-in link (`auth_url`)
APPROVAL = 'approval'    # signed in; the tailnet's admin must approve the device
CONNECTED = 'connected'  # on the tailnet at `ip`
SIGNED_OUT = 'signed_out'
STOPPED = 'stopped'      # not running: off, driving, or between runs
ERROR = 'error'          # `error` says what failed; the node tries again
ACTIVE_STATES = (PREPARING, STARTING, SIGN_IN, APPROVAL, CONNECTED)

# bp_companion_tailnet stamps RECORD's `heartbeat` (CLOCK_MONOTONIC, shared by every process on the device) this often.
# An active record older than STALE_S belongs to a process that died, so nothing listens for the tailnet.
HEARTBEAT_S = 3.0
STALE_S = 15.0


def base_dir() -> Path:
  """The node's folder on /data: its state and, without remote support's copy, its Tailscale binaries.
  BP_COMPANION_TAILNET_DIR moves it for tests."""
  return Path(os.environ.get('BP_COMPANION_TAILNET_DIR', '/data/bluepilot/companion_tailnet'))


def state_dir() -> Path:
  """tailscaled's state: the node key that keeps the comma signed in."""
  return base_dir() / 'state'


def shm_dir() -> Path:
  """RECORD, tailscaled's socket and `up`'s output: tmpfs, gone at reboot. BP_COMPANION_TAILNET_SHM moves it for tests."""
  return Path(os.environ.get('BP_COMPANION_TAILNET_SHM', '/dev/shm/bp_companion_tailnet'))


def record_path() -> Path:
  return shm_dir() / 'record.json'


def socket_path() -> Path:
  return shm_dir() / 'tailscaled.sock'


def should_run(started: bool, params, CP) -> bool:
  """manager: parked, and the owner turned remote access on or asked to sign out."""
  return not started and (params.get_bool(PARAM) or params.get_bool(SIGN_OUT))


def hostname(dongle_id: str | None) -> str:
  """The comma's name on its owner's tailnet: bluepilot-<dongle id>."""
  dongle = re.sub(r'[^a-z0-9]', '', (dongle_id or '').lower())[:16]
  return f'bluepilot-{dongle}' if dongle else 'bluepilot'


def read_record(path: Path | None = None) -> dict:
  """The node's last record, or {} when there is none. Never raises."""
  path = record_path() if path is None else path
  try:
    with open(path) as f:
      record = json.load(f)
    return record if isinstance(record, dict) else {}
  except (OSError, ValueError):
    return {}


def write_record(record: dict, path: Path | None = None) -> None:
  """Replace RECORD in one step so a reader never sees half a file."""
  path = record_path() if path is None else path
  path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
  tmp = path.with_name(path.name + '.tmp')
  with open(tmp, 'w') as f:
    json.dump(record, f)
  os.replace(tmp, path)


def is_stale(record: dict, now: float | None = None) -> bool:
  """An active record whose process stopped stamping it."""
  if record.get('state') not in ACTIVE_STATES:
    return False
  beat = record.get('heartbeat')
  if not isinstance(beat, (int, float)):
    return True
  return (time.monotonic() if now is None else now) - beat > STALE_S


def tailnet_ip(value) -> str | None:
  """`value` when it is an IPv4 address in Tailscale's range."""
  try:
    address = IPv4Address(value)
  except ValueError:
    return None
  return str(address) if address in TAILNET_RANGE else None


def has_login() -> bool:
  """Whether the node keeps a sign-in from before: its state file, which Sign out erases."""
  try:
    return (state_dir() / 'tailscaled.state').is_file()
  except OSError:
    return False


def connected_address(record: dict | None = None, now: float | None = None) -> str | None:
  """This comma's tailnet address while its node is connected and alive, else None."""
  record = read_record() if record is None else record
  if record.get('state') != CONNECTED or is_stale(record, now):
    return None
  return tailnet_ip(record.get('ip'))


def document(params, record: dict | None = None, now: float | None = None) -> dict:
  """What the Companion shows. The sign-in link travels only inside a sealed session, and only while it is needed."""
  record = read_record() if record is None else record
  state = record.get('state') if isinstance(record.get('state'), str) else STOPPED
  if is_stale(record, now):
    state = STOPPED
  result: dict = {'enabled': params.get_bool(PARAM), 'signOutPending': params.get_bool(SIGN_OUT), 'state': state,
                  'port': PORT, 'remoteSettings': params.get_bool(REMOTE_SETTINGS),
                  'signedIn': has_login() or state in ACTIVE_STATES}
  for key, name in (('hostname', 'hostname'), ('tailnet', 'tailnet'), ('error', 'error')):
    if isinstance(record.get(key), str) and record[key]:
      result[name] = record[key]
  if (address := tailnet_ip(record.get('ip'))) is not None and state != SIGNED_OUT:
    result['address'] = address
  if state == PREPARING and isinstance(record.get('progress'), (int, float)):
    result['progress'] = record['progress']
  if state == SIGN_IN and isinstance(record.get('auth_url'), str) and record['auth_url'].startswith('https://'):
    result['signInUrl'] = record['auth_url']
  return result
