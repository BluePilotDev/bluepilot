#!/usr/bin/env python3
"""
bp_companion_tailnet: the comma's node on its owner's tailnet while parked (tailnet.py has the overview).

Until manager stops it:
1. A pending sign-out: log out if there is a state to log out of, erase the state, clear SIGN_OUT.
2. Find the pinned Tailscale build: remote support's copy when it is complete, else this node's own, downloaded with
   remote support's checked fetch into this node's folder, so the two never write the same files.
3. Run tailscaled in userspace mode, as a child the kernel stops if this process dies, however it dies.
4. `tailscale up` and keep RECORD current: the sign-in link until the owner opens it, then the tailnet address.
5. On stop, stop tailscaled. The node stays signed in and shows as offline on the tailnet until the next park.
A failure is recorded and tried again after RETRY_S.

Runs as the openpilot user. Userspace mode needs no root, so nothing here goes through sudo, systemd or the kernel's
network configuration, which is what keeps remote support's node out of reach.
"""
import ctypes
import shutil
import signal
import subprocess
import sys
import threading
import time
from contextlib import suppress
from pathlib import Path

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.bluepilot.system.companion_tailnet import tailnet as tn
from openpilot.bluepilot.system.remote_support import remote_supportd as rsd
from openpilot.bluepilot.system.remote_support import session as rs

POLL_S = 2.0
RETRY_S = 30.0
START_TIMEOUT_S = 15.0
LOGOUT_TIMEOUT_S = 10.0
STOP_TIMEOUT_S = 2.0  # twice this fits in manager's 5 s between SIGINT and SIGKILL
PR_SET_PDEATHSIG = 1


class Cancelled(Exception):
  """manager stopped the node while it was preparing."""


def install_dir() -> Path:
  """This node's own copy of the pinned build, used only when remote support has no complete copy."""
  return tn.base_dir() / f'tailscale_{rs.TAILSCALE_VERSION}'


def tailscaled_command(bin_dir: Path, state: Path, sock: Path) -> list[str]:
  # userspace-networking: no tun, route or ip rule, and no root. A peer's TCP connection to this node's address reaches
  # 127.0.0.1 on the same port. --port=0: any free UDP port, never the one remote support's node holds.
  return [str(bin_dir / 'tailscaled'), '--tun=userspace-networking', f'--statedir={state}', f'--socket={sock}',
          '--port=0']


def tailscale_command(bin_dir: Path, sock: Path, *args: str) -> list[str]:
  return [str(bin_dir / 'tailscale'), f'--socket={sock}', *args]


def up_args(host: str) -> list[str]:
  # no --ssh: the owner's other devices reach only what the comma serves. The same flags every time, so `up` never
  # refuses for a changed setting.
  return ['up', f'--hostname={host}', '--accept-dns=false']


def node_state(status: dict) -> str:
  """RECORD's state for rsd.parse_status's view of tailscaled."""
  if status['backend'] == 'Running':
    return tn.CONNECTED
  if status['backend'] == 'NeedsMachineAuth':
    return tn.APPROVAL
  return tn.SIGN_IN if status['auth_url'] else tn.STARTING


def _parent_death_signal():
  """The child's preexec_fn, resolved here so the child, between fork and exec, only makes the one call."""
  if not sys.platform.startswith('linux'):
    return None
  prctl = ctypes.CDLL(None, use_errno=True).prctl

  def die_with_parent():
    # Sent when the thread that started the child ends. Every child starts from the main thread, which lives as long
    # as this process.
    prctl(PR_SET_PDEATHSIG, signal.SIGTERM)
  return die_with_parent


class Node:
  def __init__(self, params, stop: threading.Event, run=subprocess.run, popen=subprocess.Popen,
               status=rsd.localapi_status, fetch=rsd.fetch_tailscale, monotonic=time.monotonic):
    self._params = params
    self._stop = stop
    self._run = run
    self._popen = popen
    self._status_fn = status
    self._fetch = fetch
    self._monotonic = monotonic
    self._shm = tn.shm_dir()
    self._sock = tn.socket_path()
    self._state = tn.state_dir()
    self._up_log = self._shm / 'up.log'
    self._daemon = None
    self._up = None
    self._preexec = _parent_death_signal()
    self._lock = threading.Lock()
    self._done = threading.Event()
    self.record: dict = {}

  # ---- RECORD ---------------------------------------------------------------------------------------------------------

  def _write(self, **fields) -> None:
    with self._lock:
      self.record.update(fields, heartbeat=self._monotonic())
      tn.write_record(self.record)

  def _heartbeat(self) -> None:
    """Stamp RECORD while the node runs, even through a long download, so the Companion service can tell it is alive."""
    while not self._done.wait(tn.HEARTBEAT_S):
      with suppress(OSError):
        self._write()

  def finish(self) -> None:
    self._done.set()

  def _on_progress(self, fraction: float) -> None:
    if self._stop.is_set():
      raise Cancelled
    percent = round(fraction, 2)
    if percent != self.record.get('progress'):
      self._write(progress=percent)

  def _param(self, key: str) -> str:
    try:
      value = self._params.get(key)
    except Exception:
      return ''
    return value.decode() if isinstance(value, bytes) else str(value or '')

  # ---- tailscaled -----------------------------------------------------------------------------------------------------

  def _binaries(self) -> Path:
    shared = rs.install_dir()
    if rsd.binaries_ready(shared):
      return shared  # read and run only: remote support never changes a complete copy
    own = install_dir()
    if not rsd.binaries_ready(own):
      self._write(state=tn.PREPARING, progress=0.0)
      self._fetch(own, on_progress=self._on_progress)
    return own

  def _start_daemon(self, bin_dir: Path) -> None:
    if self._daemon is not None and self._daemon.poll() is None:
      return
    self._shm.mkdir(mode=0o700, parents=True, exist_ok=True)
    self._state.mkdir(mode=0o700, parents=True, exist_ok=True)
    self._sock.unlink(missing_ok=True)  # left by an earlier run, whose tailscaled the kernel stopped with it
    self._write(state=tn.STARTING)
    self._daemon = self._popen(tailscaled_command(bin_dir, self._state, self._sock), stdin=subprocess.DEVNULL,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=self._preexec)
    deadline = self._monotonic() + START_TIMEOUT_S
    while not self._sock.exists():
      if self._daemon.poll() is not None:
        raise RuntimeError('Tailscale stopped as it started.')
      if self._monotonic() > deadline:
        raise RuntimeError('Tailscale took too long to start.')
      if self._stop.wait(0.2):
        raise Cancelled

  def _launch_up(self, bin_dir: Path, host: str) -> None:
    with open(self._up_log, 'w') as log:
      self._up = self._popen(tailscale_command(bin_dir, self._sock, *up_args(host)), stdout=log,
                             stderr=subprocess.STDOUT, preexec_fn=self._preexec)

  def _stop_daemon(self) -> None:
    up, self._up = self._up, None
    if up is not None and up.poll() is None:
      with suppress(OSError):
        up.kill()
    daemon, self._daemon = self._daemon, None
    if daemon is None or daemon.poll() is not None:
      return
    daemon.terminate()
    try:
      daemon.wait(timeout=STOP_TIMEOUT_S)
    except subprocess.TimeoutExpired:
      daemon.kill()
      with suppress(subprocess.TimeoutExpired):
        daemon.wait(timeout=STOP_TIMEOUT_S)

  def _status(self) -> dict | None:
    try:
      return rsd.parse_status(self._status_fn(self._sock))
    except (OSError, ValueError):
      return None

  def _up_error(self) -> str:
    try:
      lines = [ln.strip() for ln in self._up_log.read_text().splitlines()
               if ln.strip() and not ln.startswith('Warning:') and 'https://' not in ln]  # never the sign-in link
    except OSError:
      lines = []
    return lines[-1] if lines else 'Tailscale stopped before the comma joined the tailnet.'

  # ---- what the node does ---------------------------------------------------------------------------------------------

  def _show(self, status: dict) -> None:
    state = node_state(status)
    if state != self.record.get('state'):
      cloudlog.info(f'bp_companion_tailnet: {state}')  # never the link: whoever opens it first adds the comma
    self._write(state=state, tailnet=status['tailnet'], ip=status['ip'] or self.record.get('ip', ''), error='',
                auth_url=status['auth_url'] if state == tn.SIGN_IN else '')

  def _sign_out(self) -> None:
    """Log out, so the node leaves the tailnet at once, then erase the state whether or not that worked."""
    if self._state.is_dir() and any(self._state.iterdir()):
      try:
        bin_dir = self._binaries()
        self._start_daemon(bin_dir)
        self._run(tailscale_command(bin_dir, self._sock, 'logout'), capture_output=True, timeout=LOGOUT_TIMEOUT_S)
      except Cancelled:
        raise
      except Exception as e:
        cloudlog.warning(f'bp_companion_tailnet: logout failed ({type(e).__name__}); erasing the state anyway')
      finally:
        self._stop_daemon()
    shutil.rmtree(self._state, ignore_errors=True)
    self._params.put_bool(tn.SIGN_OUT, False)
    self._write(state=tn.SIGNED_OUT, auth_url='', ip='', tailnet='', error='')
    cloudlog.info('bp_companion_tailnet: signed out')

  def _serve(self) -> None:
    """Run the node until it is turned off, asked to sign out, or stopped. Raises on a failure."""
    bin_dir = self._binaries()
    if self._stop.is_set():
      return
    self._start_daemon(bin_dir)
    host = tn.hostname(self._param('DongleId'))
    self._launch_up(bin_dir, host)
    self._write(hostname=host)
    while not self._stop.is_set():
      if self._params.get_bool(tn.SIGN_OUT) or not self._params.get_bool(tn.PARAM):
        return
      if self._daemon is None or self._daemon.poll() is not None:
        raise RuntimeError('Tailscale stopped unexpectedly.')
      status = self._status()
      up_exit = None if self._up is None else self._up.poll()
      if status is not None:
        self._show(status)
        if status['backend'] == 'NeedsLogin' and not status['auth_url'] and up_exit == 0:
          self._launch_up(bin_dir, host)  # signed in before, now not (an expired key): ask for a new link
          up_exit = None
      if self.record.get('state') != tn.CONNECTED and up_exit not in (None, 0):
        raise RuntimeError(self._up_error())
      self._stop.wait(POLL_S)

  def run(self) -> None:
    self._write(state=tn.STARTING, auth_url='', error='')
    threading.Thread(target=self._heartbeat, name='bp_companion_tailnet_heartbeat', daemon=True).start()
    while not self._stop.is_set():
      try:
        if self._params.get_bool(tn.SIGN_OUT):
          self._sign_out()
        if not self._params.get_bool(tn.PARAM):
          # turned off (manager stops us next) or only here to sign out
          self._stop_daemon()
          if self.record.get('state') != tn.SIGNED_OUT:
            self._write(state=tn.STOPPED, auth_url='')
          self._stop.wait(POLL_S)
          continue
        self._serve()
      except Cancelled:
        return
      except Exception as e:  # recorded for the Companion to show, then tried again
        cloudlog.exception('bp_companion_tailnet failed')
        self._stop_daemon()
        self._write(state=tn.ERROR, error=str(e) or type(e).__name__, auth_url='')
        self._stop.wait(RETRY_S)

  def teardown(self) -> None:
    """Stop tailscaled, signed in still."""
    self._stop_daemon()


def main() -> None:
  params = Params()
  stop = threading.Event()
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda *_: stop.set())

  node = Node(params, stop)
  try:
    node.run()
  finally:
    node.finish()
    try:
      node.teardown()
    except Exception:
      cloudlog.exception('bp_companion_tailnet: teardown failed')
    with suppress(OSError):
      node._write(state=tn.SIGNED_OUT if node.record.get('state') == tn.SIGNED_OUT else tn.STOPPED, auth_url='')


if __name__ == '__main__':
  main()
