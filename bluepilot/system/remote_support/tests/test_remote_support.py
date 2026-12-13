import hashlib
import io
import os
import subprocess
import tarfile
import threading
import time
from pathlib import Path

import pytest

from openpilot.bluepilot.system.remote_support import session as rs
from openpilot.bluepilot.system.remote_support import remote_supportd as rsd


class FakeParams:
  def __init__(self, **values):
    self.values = dict(values)

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key):
    return self.values.get(key)

  def put_bool(self, key, value):
    self.values[key] = value


@pytest.fixture(autouse=True)
def dirs(tmp_path, monkeypatch):
  monkeypatch.setenv('BP_REMOTE_SUPPORT_SHM', str(tmp_path / 'shm'))
  monkeypatch.setenv('BP_REMOTE_SUPPORT_DIR', str(tmp_path / 'data'))
  return tmp_path


# ---- session.py ----

@pytest.mark.parametrize('started,requested,expected', [(False, True, True), (True, True, False), (False, False, False)])
def test_should_run_only_parked_and_requested(started, requested, expected):
  assert rs.should_run(started, FakeParams(**{rs.PARAM: requested}), None) is expected


def test_record_round_trip_and_missing_or_bad():
  assert rs.read_record() == {}
  rs.write_record({'state': rs.WAITING, 'auth_url': 'https://login.tailscale.com/a/x'})
  assert rs.read_record()['state'] == rs.WAITING
  rs.record_path().write_text('{not json')
  assert rs.read_record() == {}
  rs.record_path().write_text('[1, 2]')
  assert rs.read_record() == {}


@pytest.mark.parametrize('dongle,expected', [
  ('a778f390e911fcd5', 'bp-support-a778f390e911fcd5'),
  ('A778-F390!', 'bp-support-a778f390'),
  ('', 'bp-support'),
  (None, 'bp-support'),
])
def test_hostname(dongle, expected):
  assert rs.hostname(dongle) == expected


def test_remaining_and_format():
  assert rs.remaining_s({'deadline': 1000.0}, now=400.0) == 600.0
  assert rs.remaining_s({'deadline': 1000.0}, now=2000.0) == 0.0
  assert rs.remaining_s({}, now=0.0) == 0.0
  assert rs.format_remaining(8 * 3600) == '8h 00m'
  assert rs.format_remaining(7 * 3600 + 42 * 60 + 59) == '7h 42m'
  assert rs.format_remaining(12 * 60) == '12m'
  assert rs.format_remaining(30) == '<1m'


def test_is_stale_only_for_an_active_record_without_a_recent_heartbeat():
  assert rs.is_stale({'state': rs.CONNECTED, 'heartbeat': 100.0}, now=100.0 + rs.STALE_S + 1)
  assert not rs.is_stale({'state': rs.CONNECTED, 'heartbeat': 100.0}, now=100.0 + rs.STALE_S - 1)
  assert not rs.is_stale({'state': rs.ENDED, 'heartbeat': 0.0}, now=1e9)
  assert not rs.is_stale({'state': rs.WAITING}, now=1e9)  # no stamp yet
  assert rs.HEARTBEAT_S * 3 < rs.STALE_S


def test_session_limit_is_eight_hours():
  assert rs.MAX_SESSION_S == 8 * 3600


# ---- fetching Tailscale ----

def make_tgz(files: dict[str, bytes]) -> bytes:
  buf = io.BytesIO()
  with tarfile.open(fileobj=buf, mode='w:gz') as tar:
    for name, data in files.items():
      info = tarfile.TarInfo(name)
      info.size = len(data)
      tar.addfile(info, io.BytesIO(data))
  return buf.getvalue()


class FakeResponse(io.BytesIO):
  def __init__(self, data):
    super().__init__(data)
    self.headers = {'Content-Length': str(len(data))}


def pinned(monkeypatch, data: bytes):
  monkeypatch.setattr(rs, 'TAILSCALE_SHA256', hashlib.sha256(data).hexdigest())
  return lambda url, timeout: FakeResponse(data)


def test_fetch_unpacks_only_the_two_binaries(monkeypatch):
  prefix = f'tailscale_{rs.TAILSCALE_VERSION}_arm64/'
  data = make_tgz({prefix + 'tailscale': b'cli', prefix + 'tailscaled': b'daemon', prefix + 'systemd/x.service': b'x'})
  progress = []
  target = rs.install_dir()
  rsd.fetch_tailscale(target, on_progress=progress.append, urlopen=pinned(monkeypatch, data))
  assert sorted(p.name for p in target.iterdir()) == ['tailscale', 'tailscaled']
  assert (target / 'tailscaled').read_bytes() == b'daemon'
  assert os.access(target / 'tailscale', os.X_OK) and rsd.binaries_ready(target)
  assert progress[-1] == 1.0
  assert sorted(p.name for p in target.parent.iterdir()) == [target.name]  # no partial files left


def test_fetch_refuses_a_checksum_mismatch(monkeypatch):
  monkeypatch.setattr(rs, 'TAILSCALE_SHA256', '0' * 64)
  target = rs.install_dir()
  with pytest.raises(RuntimeError, match='checksum'):
    rsd.fetch_tailscale(target, urlopen=lambda url, timeout: FakeResponse(b'tampered'))
  assert not target.exists() and list(target.parent.iterdir()) == []


def test_fetch_reports_no_internet():
  def offline(url, timeout):
    raise OSError('Name or service not known')
  with pytest.raises(RuntimeError, match='internet'):
    rsd.fetch_tailscale(rs.install_dir(), urlopen=offline)


# ---- reading tailscaled ----

def test_parse_status_waiting_and_running():
  waiting = rsd.parse_status({'BackendState': 'NeedsLogin', 'AuthURL': 'https://login.tailscale.com/a/abc'})
  assert waiting['backend'] == 'NeedsLogin' and waiting['auth_url'].endswith('/a/abc')
  running = rsd.parse_status({'BackendState': 'Running', 'CurrentTailnet': {'Name': 'helper.example'},
                              'Self': {'TailscaleIPs': ['fd7a:115c:a1e0::1', '100.64.0.7']}})
  assert running == {'backend': 'Running', 'auth_url': '', 'tailnet': 'helper.example', 'ip': '100.64.0.7'}
  assert rsd.parse_status({})['backend'] == ''


def test_count_ssh_sessions(tmp_path):
  proc = tmp_path / 'proc'
  daemon = Path('/data/bluepilot/remote_support/tailscale_x/tailscaled')
  procs = {
    '10': [str(daemon), 'be-child', 'ssh', '--uid=1000'],
    '11': [str(daemon), 'be-child', 'ssh', '--uid=1000'],
    '12': [str(daemon), '--state=mem:'],                  # the daemon itself
    '13': ['/usr/bin/tailscaled', 'be-child', 'ssh'],     # someone else's tailscaled
    '14': ['bash', '-c', f'pgrep -f "{daemon} be-child ssh"'],
  }
  for pid, argv in procs.items():
    (proc / pid).mkdir(parents=True)
    (proc / pid / 'cmdline').write_bytes(b'\0'.join(a.encode() for a in argv) + b'\0')
  (proc / 'self').mkdir()
  assert rsd.count_ssh_sessions(daemon, proc) == 2


def test_process_starttime_survives_spaces_in_the_name(tmp_path):
  (tmp_path / '42').mkdir()
  fields = ' '.join(str(n) for n in range(3, 30))  # fields 3.. so field 22 reads "22"
  (tmp_path / '42' / 'stat').write_text(f'42 (odd name) here) {fields}\n')
  assert rsd.process_starttime(42, tmp_path) == '22'


def test_starttime_matches_the_guard_script():
  # session_guard.sh reads the same field with awk; check both agree on this very process
  out = subprocess.run(['awk', r'{sub(/.*\) /, ""); print $20}', f'/proc/{os.getpid()}/stat'], capture_output=True, text=True)
  if out.returncode != 0 or not Path('/proc/self/stat').exists():
    pytest.skip('no /proc here')
  assert out.stdout.strip() == rsd.process_starttime(os.getpid())


# ---- commands ----

def test_guard_command_runs_tailscaled_in_memory_on_its_own_interface(tmp_path):
  cmd = rsd.guard_command(tmp_path / 'bin', tmp_path / 'shm', 123, '456', 28800)
  assert cmd[:3] == ['sudo', 'systemd-run', f'--unit={rs.UNIT}']
  assert 'RuntimeMaxSec=28800' in cmd
  i = cmd.index(str(rsd.GUARD))
  assert cmd[i + 1:i + 3] == ['123', '456']
  assert '--state=mem:' in cmd and f'--tun={rs.TUN}' in cmd and '--port=0' in cmd
  assert f'--socket={tmp_path / "shm" / "tailscaled.sock"}' in cmd


def test_up_args_tag_ssh_and_no_firewall_changes():
  args = rsd.up_args('bp-support-abc', 600)
  assert args[0] == 'up' and '--ssh' in args and f'--advertise-tags={rs.TAG}' in args
  assert '--netfilter-mode=off' in args and '--accept-dns=false' in args and '--timeout=600s' in args
  assert not any(a.startswith(('--auth-key', '--authkey')) for a in args)


def test_guard_script_is_executable():
  assert os.access(rsd.GUARD, os.X_OK)


# ---- the session loop, with tailscaled faked ----

class FakeTailscale:
  """Plays sudo/systemd-run/tailscale for Session: records calls, answers status from a script of states."""

  def __init__(self, shm: Path, statuses: list[dict], up_exit: int | None = None):
    self.shm = shm
    self.statuses = statuses
    self.up_exit = up_exit
    self.calls: list[list[str]] = []

  def run(self, cmd, **kw):
    self.calls.append(cmd)
    if 'systemd-run' in cmd:
      (self.shm / 'tailscaled.sock').touch()
    return subprocess.CompletedProcess(cmd, 0, stdout='', stderr='')

  def status(self, sock):
    assert sock == self.shm / 'tailscaled.sock'
    return self.statuses.pop(0) if len(self.statuses) > 1 else self.statuses[0]

  def popen(self, cmd, stdout=None, stderr=None):
    self.calls.append(cmd)
    if self.up_exit is not None and stdout is not None:
      stdout.write("Warning: netfilter=off; configure iptables yourself.\n")
      stdout.write("backend error: requested tags [tag:support] are invalid or not permitted\n")
      stdout.flush()
    fake = self

    class Proc:
      def poll(self):
        return fake.up_exit

      def kill(self):
        pass
    return Proc()


def ready_binaries():
  d = rs.install_dir()
  d.mkdir(parents=True)
  for name in rsd.BINARIES:
    (d / name).write_text('')
    (d / name).chmod(0o755)


def run_session(fake, stop, clock, **kw):
  kw.setdefault('dsn', '')
  session = rsd.Session(FakeParams(DongleId='a778f390e911fcd5', **{rs.PARAM: True}), stop, run=fake.run,
                        popen=fake.popen, status=fake.status, monotonic=clock, wall=lambda: 1000.0, **kw)
  return session


def test_session_waits_then_connects_and_logs_out_on_end(monkeypatch):
  ready_binaries()
  monkeypatch.setattr(rsd, 'POLL_S', 0)
  fake = FakeTailscale(rs.shm_dir(), [
    {'BackendState': 'NeedsLogin', 'AuthURL': 'https://login.tailscale.com/a/abc'},
    {'BackendState': 'Running', 'CurrentTailnet': {'Name': 'helper.example'}, 'Self': {'TailscaleIPs': ['100.64.0.7']}},
  ])
  stop = threading.Event()
  seen = []
  session = run_session(fake, stop, clock=lambda: 0.0)
  real_write = session._write

  def write(**fields):
    real_write(**fields)
    seen.append(session.record.get('state'))
    if session.record.get('state') == rs.CONNECTED:
      stop.set()
  session._write = write
  session.run()
  session.teardown()

  assert rs.WAITING in seen and seen[-1] == rs.CONNECTED
  record = rs.read_record()
  assert record['tailnet'] == 'helper.example' and record['hostname'] == 'bp-support-a778f390e911fcd5'
  assert record['deadline'] == 1000.0 + rs.MAX_SESSION_S
  assert record['heartbeat'] == 1000.0
  session.finish()
  up = next(c for c in fake.calls if 'up' in c)
  assert '--hostname=bp-support-a778f390e911fcd5' in up
  # teardown: log out first (the node leaves at once), then stop the unit
  tail = [c for c in fake.calls if 'logout' in c or c[:3] == ['sudo', 'systemctl', 'stop']]
  assert 'logout' in tail[-2] and tail[-1] == ['sudo', 'systemctl', 'stop', rs.UNIT]


def test_session_ends_at_the_deadline(monkeypatch):
  ready_binaries()
  monkeypatch.setattr(rsd, 'POLL_S', 0)
  fake = FakeTailscale(rs.shm_dir(), [{'BackendState': 'Running', 'Self': {}}])
  ticks = iter([0.0] * 6 + [rs.MAX_SESSION_S + 1.0] * 100)
  session = run_session(fake, threading.Event(), clock=lambda: next(ticks))
  session.run()
  assert session.record['state'] == rs.ENDED and session.record['reason'] == 'time'


def test_session_reports_why_tailscale_refused(monkeypatch):
  ready_binaries()
  monkeypatch.setattr(rsd, 'POLL_S', 0)
  fake = FakeTailscale(rs.shm_dir(), [{'BackendState': 'NeedsLogin', 'AuthURL': 'https://login.tailscale.com/a/abc'}],
                       up_exit=1)
  session = run_session(fake, threading.Event(), clock=lambda: 0.0)
  with pytest.raises(RuntimeError, match='tag:support'):
    session.run()


# ---- sending the login link ----

DSN = 'https://0123abcd@reports.example:8443/9'
LINK = 'https://login.tailscale.com/a/abc'


def test_report_endpoint():
  assert rsd.report_endpoint(DSN) == ('https://reports.example:8443/api/9/store/', '0123abcd')
  assert rsd.report_endpoint('https://k@reports.example/12') == ('https://reports.example/api/12/store/', 'k')
  for bad in ('', 'https://reports.example/9', 'https://k@reports.example/', 'ftp://k@reports.example/9'):
    with pytest.raises(ValueError):
      rsd.report_endpoint(bad)


def test_link_event_puts_the_link_in_a_tag_and_its_own_issue():
  event = rsd.link_event(LINK, 'bp-support-abc', 1000.0)
  assert event['tags'] == {'link': LINK, 'device': 'bp-support-abc'}
  assert event['fingerprint'] == ['bp-remote-support', LINK]
  assert event['culprit'] == LINK  # the text under the title in a chat alert, where the link is clickable
  assert 'bp-support-abc' in event['message'] and len(event['event_id']) == 32
  assert rsd.link_event(LINK, 'x', 0)['event_id'] != rsd.link_event(LINK, 'x', 0)['event_id']
  extra = rsd.link_event(LINK, 'x', 0, {'ends': '1797150000', 'version': '2026.003.000', 'branch': ''})['tags']
  assert extra == {'link': LINK, 'device': 'x', 'ends': '1797150000', 'version': '2026.003.000'}


def test_send_link_posts_the_event_with_the_key():
  sent = []

  def urlopen(request, timeout):
    sent.append((request, timeout))
    return FakeResponse(b'{"id": "1"}')
  rsd.send_link(DSN, {'message': 'hi'}, urlopen=urlopen)
  request, timeout = sent[0]
  assert request.full_url == 'https://reports.example:8443/api/9/store/' and request.get_method() == 'POST'
  assert request.get_header('X-sentry-auth').startswith('Sentry sentry_version=7, sentry_key=0123abcd,')
  assert request.get_header('User-agent') == f'{rs.PROCESS}/1.0'  # not urllib's default, which Cloudflare refuses
  assert request.data == b'{"message": "hi"}' and timeout == rsd.REPORT_TIMEOUT_S


def run_until(session, stop, done, timeout=5.0):
  """Run the session in a thread until done(record) or the timeout, then end it."""
  thread = threading.Thread(target=session.run)
  thread.start()
  end = time.monotonic() + timeout
  while time.monotonic() < end and not done(rs.read_record()):
    time.sleep(0.01)
  stop.set()
  thread.join(5)
  session.finish()
  return rs.read_record()


def waiting_session(monkeypatch, **kw):
  ready_binaries()
  monkeypatch.setattr(rsd, 'POLL_S', 0.01)
  fake = FakeTailscale(rs.shm_dir(), [{'BackendState': 'NeedsLogin', 'AuthURL': LINK}])
  stop = threading.Event()
  return run_session(fake, stop, clock=lambda: 0.0, **kw), stop


def test_session_sends_each_new_link_once(monkeypatch):
  sent = []
  session, stop = waiting_session(monkeypatch, dsn=DSN, send=lambda dsn, event: sent.append((dsn, event)))
  record = run_until(session, stop, lambda r: r.get('report') == rs.REPORT_SENT)
  assert record['report'] == rs.REPORT_SENT
  assert len(sent) == 1 and sent[0][0] == DSN and sent[0][1]['tags']['link'] == LINK
  assert sent[0][1]['tags']['ends'] == str(int(1000.0 + rs.MAX_SESSION_S))


def test_session_marks_a_link_it_could_not_send(monkeypatch):
  monkeypatch.setattr(rsd, 'REPORT_RETRY_S', (0, 0))
  tries = []

  def offline(dsn, event):
    tries.append(event)
    raise OSError('no route to host')
  session, stop = waiting_session(monkeypatch, dsn=DSN, send=offline)
  record = run_until(session, stop, lambda r: r.get('report') == rs.REPORT_FAILED)
  assert record['report'] == rs.REPORT_FAILED and len(tries) == 2


def test_session_without_a_dsn_sends_nothing(monkeypatch):
  sent = []
  session, stop = waiting_session(monkeypatch, dsn='', send=lambda dsn, event: sent.append(event))
  record = run_until(session, stop, lambda r: r.get('state') == rs.WAITING)
  assert record['state'] == rs.WAITING and 'report' not in record and not sent


def test_end_reason():
  assert rsd.end_reason(FakeParams(IsOffroad=False)) == 'drive'
  assert rsd.end_reason(FakeParams(IsOffroad=True)) == 'user'
  assert rsd.end_reason(FakeParams(IsOffroad=True, **{rs.PARAM: True})) == 'stopped'


def test_end_reason_never_raises():
  class Broken:
    def get_bool(self, key):
      raise KeyError(key)
  assert rsd.end_reason(Broken()) == 'stopped'


def test_end_reason_reads_only_keys_that_exist():
  # the device's Params raises on unknown keys: every key end_reason reads must be declared
  keys = open(Path(__file__).resolve().parents[4] / 'openpilot/common/params_keys.h').read()
  for key in ('IsOffroad', rs.PARAM, rs.ALERT):
    assert f'{{"{key}"' in keys, key
