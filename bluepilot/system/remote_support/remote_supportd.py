#!/usr/bin/env python3
"""
bp_remote_support: one remote support session, from the user's Start to its end (session.py has the overview).

1. Fetch the pinned Tailscale build into install_dir() once, checking its SHA-256.
2. Start tailscaled as the bp-remote-support systemd unit through session_guard.sh: state in memory (an ephemeral
   node), its own tun and socket, RuntimeMaxSec at the session's end, stopped by the guard if this process dies.
3. `tailscale up --ssh --advertise-tags=tag:support` and show its login link until the supporter approves it.
4. Keep RECORD current until the user ends it, the deadline passes or the car goes onroad (manager stops us then).
5. Log out (the node leaves the tailnet at once), stop the unit, clear the alert.

Runs as comma; tailscaled and the unit need root, so those calls go through sudo.
"""
import hashlib
import http.client
import json
import os
import signal
import socket
import subprocess
import tarfile
import threading
import time
import urllib.parse
import urllib.request
import uuid
from pathlib import Path

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.bluepilot.system.remote_support import session as rs

GUARD = Path(__file__).with_name('session_guard.sh')
POLL_S = 2.0
DOWNLOAD_TIMEOUT_S = 30
BINARIES = ('tailscale', 'tailscaled')
REPORT_TIMEOUT_S = 10
REPORT_RETRY_S = (0, 5, 15)  # wait before each try to send the login link


class Cancelled(Exception):
  """The session was ended while it was still being prepared."""


# ---- Tailscale binaries -------------------------------------------------------------------------------------------

def binaries_ready(directory: Path) -> bool:
  return all(os.access(directory / name, os.X_OK) for name in BINARIES)


def fetch_tailscale(directory: Path, on_progress=lambda fraction: None, urlopen=urllib.request.urlopen) -> None:
  """Download the pinned tarball, check its SHA-256, and unpack only the two binaries into `directory`.
  Raises RuntimeError with a message for the user on any failure; leaves nothing half-written behind."""
  directory.parent.mkdir(parents=True, exist_ok=True)
  tgz = directory.parent / f'.{directory.name}.tgz.part'
  staging = directory.parent / f'.{directory.name}.part'
  try:
    digest = hashlib.sha256()
    try:
      with urlopen(rs.TAILSCALE_URL, timeout=DOWNLOAD_TIMEOUT_S) as resp, open(tgz, 'wb') as out:
        total = int(resp.headers.get('Content-Length') or 0)
        done = 0
        while chunk := resp.read(1 << 16):
          out.write(chunk)
          digest.update(chunk)
          done += len(chunk)
          if total:
            on_progress(done / total)
    except OSError as e:
      raise RuntimeError(f"Couldn't download Tailscale. Check the internet connection. ({e})") from e
    if digest.hexdigest() != rs.TAILSCALE_SHA256:
      raise RuntimeError("The Tailscale download didn't match its checksum, so it wasn't used. Try again.")

    staging.mkdir(parents=True, exist_ok=True)
    prefix = f'tailscale_{rs.TAILSCALE_VERSION}_arm64/'
    with tarfile.open(tgz) as tar:
      for name in BINARIES:
        member = tar.getmember(prefix + name)
        src = tar.extractfile(member)
        if not member.isfile() or src is None:
          raise RuntimeError(f'The Tailscale download has no {name}.')
        with src, open(staging / name, 'wb') as out:
          out.write(src.read())
        os.chmod(staging / name, 0o755)
    os.replace(staging, directory)
  finally:
    tgz.unlink(missing_ok=True)
    if staging.exists():
      for f in staging.iterdir():
        f.unlink()
      staging.rmdir()


# ---- what tailscaled says -------------------------------------------------------------------------------------------

def parse_status(status: dict) -> dict:
  """The parts of `tailscale status --json` the panel shows."""
  self_node = status.get('Self') or {}
  ips = [ip for ip in self_node.get('TailscaleIPs') or [] if '.' in ip]
  return {
    'backend': status.get('BackendState', ''),
    'auth_url': status.get('AuthURL', ''),
    'tailnet': (status.get('CurrentTailnet') or {}).get('Name', ''),
    'ip': ips[0] if ips else '',
  }


class _UnixHTTPConnection(http.client.HTTPConnection):
  def __init__(self, path: str, timeout: float):
    super().__init__('local-tailscaled.sock', timeout=timeout)
    self._path = path

  def connect(self):
    self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    self.sock.settimeout(self.timeout)
    self.sock.connect(self._path)


def localapi_status(sock: Path, timeout: float = 3.0) -> dict:
  """tailscaled's status from its LocalAPI: the same JSON as `tailscale status --json`, without sudo or starting the
  32 MB CLI every poll. Any local user may read it."""
  conn = _UnixHTTPConnection(str(sock), timeout)
  try:
    conn.request('GET', '/localapi/v0/status')
    resp = conn.getresponse()
    body = resp.read()
    if resp.status != 200:
      raise OSError(f'LocalAPI status {resp.status}')
    return json.loads(body)
  finally:
    conn.close()


def count_ssh_sessions(tailscaled: Path, proc: Path = Path('/proc')) -> int:
  """Open Tailscale SSH sessions: tailscaled runs one `be-child ssh` process for each."""
  count = 0
  for pid in proc.iterdir():
    if not pid.name.isdigit():
      continue
    try:
      argv = (pid / 'cmdline').read_bytes().split(b'\0')
    except OSError:
      continue
    if len(argv) >= 3 and argv[0] == str(tailscaled).encode() and argv[1:3] == [b'be-child', b'ssh']:
      count += 1
  return count


def process_starttime(pid: int, proc: Path = Path('/proc')) -> str:
  """Field 22 of /proc/<pid>/stat, counted after the ')' that ends the name, as session_guard.sh reads it."""
  stat = (proc / str(pid) / 'stat').read_text()
  return stat.rsplit(') ', 1)[1].split()[19]


# ---- sending the login link -----------------------------------------------------------------------------------------

def report_endpoint(dsn: str) -> tuple[str, str]:
  """A Sentry DSN (https://<key>@<host>/<project>) as its store URL and public key. Raises ValueError if malformed."""
  parts = urllib.parse.urlsplit(dsn)
  project = parts.path.strip('/')
  if parts.scheme not in ('https', 'http') or not parts.username or not parts.hostname or not project.isdigit():
    raise ValueError('malformed DSN')
  host = parts.hostname + (f':{parts.port}' if parts.port else '')
  return f'{parts.scheme}://{host}/api/{project}/store/', parts.username


def link_event(auth_url: str, host: str, now: float, extra_tags: dict[str, str] | None = None) -> dict:
  """The event that carries the login link. GlitchTip's chat alerts show the issue's title (a link to GlitchTip), its
  culprit as the text below it, and a few standard tags, so the link is the culprit, where chat makes it clickable,
  and a tag. Each link is its own issue (fingerprint), so the alert fires for every new link. extra_tags (when the
  session ends, the build) are for the relay that posts requests to chat; empty values are left out."""
  return {
    'event_id': uuid.uuid4().hex,
    'timestamp': now,
    'level': 'info',
    'platform': 'python',
    'logger': rs.PROCESS,
    'message': f'Remote support request from {host}',
    'culprit': auth_url,
    'fingerprint': ['bp-remote-support', auth_url],
    'tags': {'link': auth_url, 'device': host, **{k: v for k, v in (extra_tags or {}).items() if v}},
  }


def send_link(dsn: str, event: dict, urlopen=urllib.request.urlopen) -> None:
  """POST one event to the DSN's project. Raises OSError (HTTP and network errors) or ValueError (a bad DSN)."""
  url, key = report_endpoint(dsn)
  request = urllib.request.Request(url, data=json.dumps(event).encode(), method='POST', headers={
    'Content-Type': 'application/json',
    # Cloudflare in front of glitchtip.bluepilot.dev refuses urllib's default "Python-urllib" agent (error 1010)
    'User-Agent': f'{rs.PROCESS}/1.0',
    'X-Sentry-Auth': f'Sentry sentry_version=7, sentry_key={key}, sentry_client={rs.PROCESS}/1.0',
  })
  with urlopen(request, timeout=REPORT_TIMEOUT_S) as resp:
    resp.read()


# ---- commands -------------------------------------------------------------------------------------------------------

def guard_command(bin_dir: Path, shm: Path, owner_pid: int, owner_start: str, max_s: int) -> list[str]:
  return ['sudo', 'systemd-run', f'--unit={rs.UNIT}', '--collect', '--quiet', '-p', f'RuntimeMaxSec={max_s}',
          str(GUARD), str(owner_pid), owner_start,
          str(bin_dir / 'tailscaled'), '--state=mem:', f'--statedir={shm / "state"}', f'--socket={shm / "tailscaled.sock"}',
          f'--tun={rs.TUN}', '--port=0']


def tailscale_command(bin_dir: Path, shm: Path, *args: str) -> list[str]:
  return ['sudo', str(bin_dir / 'tailscale'), f'--socket={shm / "tailscaled.sock"}', *args]


def up_args(host: str, timeout_s: int) -> list[str]:
  # netfilter off: the nf_tables iptables can't run on the comma's 4.9 kernel, and the device has no firewall to keep
  return ['up', '--ssh', f'--advertise-tags={rs.TAG}', f'--hostname={host}', '--netfilter-mode=off',
          '--accept-dns=false', f'--timeout={timeout_s}s']


# ---- the session ----------------------------------------------------------------------------------------------------

class Session:
  def __init__(self, params, stop: threading.Event, run=subprocess.run, popen=subprocess.Popen, status=localapi_status,
               monotonic=time.monotonic, wall=time.time,  # noqa: TID251  # the record's times are wall time
               send=send_link, dsn: str | None = None):
    self._params = params
    self._send = send
    self._dsn = rs.REPORT_DSN if dsn is None else dsn
    self._reported_url = ''
    self._status_fn = status
    self._stop = stop
    self._run = run
    self._popen = popen
    self._monotonic = monotonic
    self._wall = wall
    self._shm = rs.shm_dir()
    self._bin = rs.install_dir()
    self._started_unit = False
    self._up = None
    self._up_log = self._shm / 'up.log'
    self._deadline = monotonic() + rs.MAX_SESSION_S
    self._lock = threading.Lock()
    self._done = threading.Event()
    self.record: dict = {}

  def _write(self, **fields) -> None:
    with self._lock:
      self.record.update(fields, heartbeat=self._wall())
      rs.write_record(self.record)

  def _heartbeat(self) -> None:
    """Stamp RECORD while the session runs, even during a long download, so the panel can tell a dead session."""
    while not self._done.wait(rs.HEARTBEAT_S):
      try:
        self._write()
      except OSError:
        pass

  def finish(self) -> None:
    """Stop stamping RECORD: the session is over."""
    self._done.set()

  def _on_progress(self, fraction: float) -> None:
    if self._stop.is_set():
      raise Cancelled
    percent = round(fraction, 2)
    if percent != self.record.get('progress'):
      self._write(progress=percent)

  def _left_s(self) -> int:
    return max(1, int(self._deadline - self._monotonic()))

  def _status(self) -> dict | None:
    try:
      return parse_status(self._status_fn(self._shm / 'tailscaled.sock'))
    except (OSError, ValueError):
      return None

  def _up_error(self) -> str:
    try:
      lines = [ln.strip() for ln in self._up_log.read_text().splitlines() if ln.strip() and not ln.startswith('Warning:')]
    except OSError:
      lines = []
    return lines[-1] if lines else 'Tailscale stopped before the session connected.'

  def _param(self, key: str) -> str:
    try:
      value = self._params.get(key)
    except Exception:
      return ''
    return value.decode() if isinstance(value, bytes) else str(value or '')

  def _report_link(self, auth_url: str, host: str) -> None:
    """Send a new login link to REPORT_DSN in the background, so a slow network never holds up the session or its
    end. The link is never logged: it lets whoever opens it first join this device to their tailnet."""
    self._reported_url = auth_url
    extra = {'ends': str(int(self.record.get('deadline') or 0) or ''), 'version': self._param('Version'),
             'branch': self._param('GitBranch')}
    event = link_event(auth_url, host, self._wall(), extra)
    threading.Thread(target=self._send_report, args=(auth_url, event), name='bp_remote_support_report',
                     daemon=True).start()

  def _send_report(self, auth_url: str, event: dict) -> None:
    result = rs.REPORT_FAILED
    for delay in REPORT_RETRY_S:
      if self._stop.wait(delay):
        return
      try:
        self._send(self._dsn, event)
      except (OSError, ValueError) as e:
        cloudlog.warning(f'bp_remote_support: sending the login link failed: {type(e).__name__}')
        continue
      result = rs.REPORT_SENT
      break
    with self._lock:
      # a newer link, or the session's end, has replaced this one
      if self._done.is_set() or self.record.get('auth_url') != auth_url:
        return
      self.record.update(report=result, heartbeat=self._wall())
      rs.write_record(self.record)
    cloudlog.info(f'bp_remote_support: login link {result}')

  def run(self) -> None:
    now = self._wall()
    self._write(state=rs.PREPARING, started_at=now, deadline=now + rs.MAX_SESSION_S, progress=0.0)
    threading.Thread(target=self._heartbeat, name='bp_remote_support_heartbeat', daemon=True).start()

    if not binaries_ready(self._bin):
      try:
        fetch_tailscale(self._bin, on_progress=self._on_progress)
      except Cancelled:
        return
    if self._stop.is_set():
      return

    self._write(state=rs.STARTING)
    self._shm.mkdir(mode=0o700, parents=True, exist_ok=True)
    self._run(['sudo', 'systemctl', 'stop', rs.UNIT], capture_output=True, timeout=10)  # a stale unit from a crash
    owner = os.getpid()
    self._run(guard_command(self._bin, self._shm, owner, process_starttime(owner), self._left_s()), check=True,
              capture_output=True, timeout=10)
    self._started_unit = True

    sock = self._shm / 'tailscaled.sock'
    while not sock.exists():
      if self._stop.wait(0.2) or self._monotonic() > self._deadline:
        return
    host = rs.hostname(self._params.get('DongleId'))
    with open(self._up_log, 'w') as log:
      self._up = self._popen(tailscale_command(self._bin, self._shm, *up_args(host, self._left_s())),
                             stdout=log, stderr=subprocess.STDOUT)
    self._write(hostname=host)

    while not self._stop.is_set():
      if self._monotonic() > self._deadline:
        self._write(state=rs.ENDED, reason='time')
        return
      status = self._status()
      if status is not None:
        if status['backend'] == 'Running':
          self._write(state=rs.CONNECTED, tailnet=status['tailnet'], ip=status['ip'], auth_url='',
                      ssh_sessions=count_ssh_sessions(self._bin / 'tailscaled'))
        elif status['auth_url']:
          # a new link is marked as sending in the same write, so the panel never shows it by hand first
          fresh = bool(self._dsn) and status['auth_url'] != self._reported_url
          self._write(state=rs.WAITING, auth_url=status['auth_url'], **({'report': rs.REPORT_SENDING} if fresh else {}))
          if fresh:
            self._report_link(status['auth_url'], host)
      if self.record.get('state') != rs.CONNECTED and self._up.poll() not in (None, 0):
        raise RuntimeError(self._up_error())
      self._stop.wait(POLL_S)

  def teardown(self) -> None:
    """Leave the tailnet and stop tailscaled. Fits in manager's 5 s between SIGINT and SIGKILL."""
    if self._up is not None and self._up.poll() is None:
      try:
        self._up.kill()
      except OSError:
        pass
    if not self._started_unit:
      return
    steps = [
      # log out first: the node leaves the tailnet at once, instead of when the ephemeral node expires
      (tailscale_command(self._bin, self._shm, 'logout'), 2.0),
      (['sudo', 'systemctl', 'stop', rs.UNIT], 1.5),  # if this fails, the guard stops tailscaled once we exit
      (['sudo', 'rm', '-rf', str(self._shm / 'state')], 1.0),
    ]
    for cmd, timeout in steps:
      try:
        self._run(cmd, capture_output=True, timeout=timeout)
      except (OSError, subprocess.TimeoutExpired):
        cloudlog.warning(f'bp_remote_support: teardown step timed out: {cmd[1:3]}')


def end_reason(params) -> str:
  """Why manager stopped us. manager writes IsOffroad before it stops offroad processes, and a drive clears PARAM
  too, so IsOffroad is checked first."""
  try:
    if not params.get_bool('IsOffroad'):
      return 'drive'
    return 'user' if not params.get_bool(rs.PARAM) else 'stopped'
  except Exception:
    cloudlog.exception('bp_remote_support: end reason unknown')
    return 'stopped'


def main() -> None:
  from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert

  params = Params()
  stop = threading.Event()
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda *_: stop.set())

  session = Session(params, stop)
  set_offroad_alert(rs.ALERT, True)
  try:
    session.run()
  except Exception as e:  # anything that stops the session is shown to the user as the session's error
    cloudlog.exception('bp_remote_support failed')
    session.record.update(state=rs.ERROR, error=str(e) or type(e).__name__)
  finally:
    session.finish()
    if stop.is_set() and session.record.get('state') != rs.ERROR:
      session.record.update(state=rs.ENDED, reason=end_reason(params))
    try:
      session.teardown()
    except Exception:
      cloudlog.exception('bp_remote_support: teardown failed')
    if session.record.get('state') in rs.ACTIVE_STATES:
      session.record.update(state=rs.ENDED, reason='stopped')
    session.record.update(auth_url='', ssh_sessions=0, ended_at=time.time())  # noqa: TID251  # wall time, as the record's
    rs.write_record(session.record)
    set_offroad_alert(rs.ALERT, False)
    # the session is over: don't let manager start another until the user asks
    params.put_bool(rs.PARAM, False)


if __name__ == '__main__':
  main()
