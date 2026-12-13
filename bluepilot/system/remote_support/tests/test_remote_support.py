import hashlib
import io
import os
import subprocess
import tarfile
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from openpilot.bluepilot.system.remote_support import session as rs
from openpilot.bluepilot.system.remote_support import remote_supportd as rsd

DSN = 'https://0123abcd@reports.example:8443/9'
LINK = 'https://login.tailscale.com/a/abc'


class FakeParams:
  def __init__(self, **values):
    self.values = dict(values)

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key):
    return self.values.get(key)

  def put_bool(self, key, value):
    self.values[key] = value


class FakeResponse(io.BytesIO):
  def __init__(self, data):
    super().__init__(data)
    self.headers = {'Content-Length': str(len(data))}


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


def make_tgz(files: dict[str, bytes]) -> bytes:
  buf = io.BytesIO()
  with tarfile.open(fileobj=buf, mode='w:gz') as tar:
    for name, data in files.items():
      info = tarfile.TarInfo(name)
      info.size = len(data)
      tar.addfile(info, io.BytesIO(data))
  return buf.getvalue()


class RemoteSupportTest(unittest.TestCase):
  """Each test gets its own shm and install folders."""

  def setUp(self):
    self.tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.dict(os.environ, {'BP_REMOTE_SUPPORT_SHM': str(self.tmp / 'shm'),
                                              'BP_REMOTE_SUPPORT_DIR': str(self.tmp / 'data')}))

  def ready_binaries(self):
    d = rs.install_dir()
    d.mkdir(parents=True)
    for name in rsd.BINARIES:
      (d / name).write_text('')
      (d / name).chmod(0o755)

  def session(self, fake, stop, clock, **kw):
    kw.setdefault('dsn', '')
    return rsd.Session(FakeParams(DongleId='a778f390e911fcd5', **{rs.PARAM: True}), stop, run=fake.run,
                       popen=fake.popen, status=fake.status, monotonic=clock, wall=lambda: 1000.0, **kw)


class TestSessionModule(RemoteSupportTest):
  def test_should_run_only_parked_and_requested(self):
    for started, requested, expected in [(False, True, True), (True, True, False), (False, False, False)]:
      with self.subTest(started=started, requested=requested):
        self.assertIs(rs.should_run(started, FakeParams(**{rs.PARAM: requested}), None), expected)

  def test_record_round_trip_and_missing_or_bad(self):
    self.assertEqual(rs.read_record(), {})
    rs.write_record({'state': rs.WAITING, 'auth_url': LINK})
    self.assertEqual(rs.read_record()['state'], rs.WAITING)
    rs.record_path().write_text('{not json')
    self.assertEqual(rs.read_record(), {})
    rs.record_path().write_text('[1, 2]')
    self.assertEqual(rs.read_record(), {})

  def test_hostname(self):
    for dongle, expected in [('a778f390e911fcd5', 'bp-support-a778f390e911fcd5'), ('A778-F390!', 'bp-support-a778f390'),
                             ('', 'bp-support'), (None, 'bp-support')]:
      with self.subTest(dongle=dongle):
        self.assertEqual(rs.hostname(dongle), expected)

  def test_remaining_and_format(self):
    self.assertEqual(rs.remaining_s({'deadline': 1000.0}, now=400.0), 600.0)
    self.assertEqual(rs.remaining_s({'deadline': 1000.0}, now=2000.0), 0.0)
    self.assertEqual(rs.remaining_s({}, now=0.0), 0.0)
    self.assertEqual(rs.format_remaining(8 * 3600), '8h 00m')
    self.assertEqual(rs.format_remaining(7 * 3600 + 42 * 60 + 59), '7h 42m')
    self.assertEqual(rs.format_remaining(12 * 60), '12m')
    self.assertEqual(rs.format_remaining(30), '<1m')

  def test_is_stale_only_for_an_active_record_without_a_recent_heartbeat(self):
    self.assertTrue(rs.is_stale({'state': rs.CONNECTED, 'heartbeat': 100.0}, now=100.0 + rs.STALE_S + 1))
    self.assertFalse(rs.is_stale({'state': rs.CONNECTED, 'heartbeat': 100.0}, now=100.0 + rs.STALE_S - 1))
    self.assertFalse(rs.is_stale({'state': rs.ENDED, 'heartbeat': 0.0}, now=1e9))
    self.assertFalse(rs.is_stale({'state': rs.WAITING}, now=1e9))  # no stamp yet
    self.assertLess(rs.HEARTBEAT_S * 3, rs.STALE_S)

  def test_session_limit_is_eight_hours(self):
    self.assertEqual(rs.MAX_SESSION_S, 8 * 3600)


class TestFetchTailscale(RemoteSupportTest):
  def pinned(self, data: bytes):
    self.enterContext(patch.object(rs, 'TAILSCALE_SHA256', hashlib.sha256(data).hexdigest()))
    return lambda url, timeout: FakeResponse(data)

  def test_fetch_unpacks_only_the_two_binaries(self):
    prefix = f'tailscale_{rs.TAILSCALE_VERSION}_arm64/'
    data = make_tgz({prefix + 'tailscale': b'cli', prefix + 'tailscaled': b'daemon', prefix + 'systemd/x.service': b'x'})
    progress: list[float] = []
    target = rs.install_dir()
    rsd.fetch_tailscale(target, on_progress=progress.append, urlopen=self.pinned(data))
    self.assertEqual(sorted(p.name for p in target.iterdir()), ['tailscale', 'tailscaled'])
    self.assertEqual((target / 'tailscaled').read_bytes(), b'daemon')
    self.assertTrue(os.access(target / 'tailscale', os.X_OK) and rsd.binaries_ready(target))
    self.assertEqual(progress[-1], 1.0)
    self.assertEqual(sorted(p.name for p in target.parent.iterdir()), [target.name])  # no partial files left

  def test_fetch_refuses_a_checksum_mismatch(self):
    self.enterContext(patch.object(rs, 'TAILSCALE_SHA256', '0' * 64))
    target = rs.install_dir()
    with self.assertRaisesRegex(RuntimeError, 'checksum'):
      rsd.fetch_tailscale(target, urlopen=lambda url, timeout: FakeResponse(b'tampered'))
    self.assertFalse(target.exists())
    self.assertEqual(list(target.parent.iterdir()), [])

  def test_fetch_reports_no_internet(self):
    def offline(url, timeout):
      raise OSError('Name or service not known')
    with self.assertRaisesRegex(RuntimeError, 'internet'):
      rsd.fetch_tailscale(rs.install_dir(), urlopen=offline)


class TestTailscaledState(RemoteSupportTest):
  def test_parse_status_waiting_and_running(self):
    waiting = rsd.parse_status({'BackendState': 'NeedsLogin', 'AuthURL': LINK})
    self.assertEqual((waiting['backend'], waiting['auth_url']), ('NeedsLogin', LINK))
    running = rsd.parse_status({'BackendState': 'Running', 'CurrentTailnet': {'Name': 'helper.example'},
                                'Self': {'TailscaleIPs': ['fd7a:115c:a1e0::1', '100.64.0.7']}})
    self.assertEqual(running, {'backend': 'Running', 'auth_url': '', 'tailnet': 'helper.example', 'ip': '100.64.0.7'})
    self.assertEqual(rsd.parse_status({})['backend'], '')

  def test_count_ssh_sessions(self):
    proc = self.tmp / 'proc'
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
    self.assertEqual(rsd.count_ssh_sessions(daemon, proc), 2)

  def test_process_starttime_survives_spaces_in_the_name(self):
    (self.tmp / '42').mkdir()
    fields = ' '.join(str(n) for n in range(3, 30))  # fields 3.. so field 22 reads "22"
    (self.tmp / '42' / 'stat').write_text(f'42 (odd name) here) {fields}\n')
    self.assertEqual(rsd.process_starttime(42, self.tmp), '22')

  def test_starttime_matches_the_guard_script(self):
    # session_guard.sh reads the same field with awk; check both agree on this very process
    if not Path('/proc/self/stat').exists():
      self.skipTest('no /proc here')
    out = subprocess.run(['awk', r'{sub(/.*\) /, ""); print $20}', f'/proc/{os.getpid()}/stat'], capture_output=True,
                         text=True, check=True)
    self.assertEqual(out.stdout.strip(), rsd.process_starttime(os.getpid()))


class TestCommands(RemoteSupportTest):
  def test_guard_command_runs_tailscaled_in_memory_on_its_own_interface(self):
    cmd = rsd.guard_command(self.tmp / 'bin', self.tmp / 'shm', 123, '456', 28800)
    self.assertEqual(cmd[:3], ['sudo', 'systemd-run', f'--unit={rs.UNIT}'])
    i = cmd.index(str(rsd.GUARD))
    self.assertEqual(cmd[i + 1:i + 3], ['123', '456'])
    for arg in ('RuntimeMaxSec=28800', '--state=mem:', f'--tun={rs.TUN}', '--port=0',
                f'--socket={self.tmp / "shm" / "tailscaled.sock"}'):
      self.assertTrue(arg in cmd, arg)

  def test_up_args_tag_ssh_and_no_firewall_changes(self):
    args = rsd.up_args('bp-support-abc', 600)
    self.assertEqual(args[0], 'up')
    for arg in ('--ssh', f'--advertise-tags={rs.TAG}', '--netfilter-mode=off', '--accept-dns=false', '--timeout=600s'):
      self.assertTrue(arg in args, arg)
    self.assertFalse(any(a.startswith(('--auth-key', '--authkey')) for a in args))

  def test_guard_script_is_executable(self):
    self.assertTrue(os.access(rsd.GUARD, os.X_OK))


class TestSession(RemoteSupportTest):
  def setUp(self):
    super().setUp()
    self.ready_binaries()
    self.enterContext(patch.object(rsd, 'POLL_S', 0))

  def test_session_waits_then_connects_and_logs_out_on_end(self):
    fake = FakeTailscale(rs.shm_dir(), [
      {'BackendState': 'NeedsLogin', 'AuthURL': LINK},
      {'BackendState': 'Running', 'CurrentTailnet': {'Name': 'helper.example'}, 'Self': {'TailscaleIPs': ['100.64.0.7']}},
    ])
    stop = threading.Event()
    seen = []
    session = self.session(fake, stop, clock=lambda: 0.0)
    real_write = session._write

    def write(**fields):
      real_write(**fields)
      seen.append(session.record.get('state'))
      if session.record.get('state') == rs.CONNECTED:
        stop.set()
    session._write = write  # type: ignore[method-assign]
    session.run()
    session.teardown()
    session.finish()

    self.assertTrue(rs.WAITING in seen, seen)
    self.assertEqual(seen[-1], rs.CONNECTED)
    record = rs.read_record()
    self.assertEqual((record['tailnet'], record['hostname']), ('helper.example', 'bp-support-a778f390e911fcd5'))
    self.assertEqual(record['deadline'], 1000.0 + rs.MAX_SESSION_S)
    self.assertEqual(record['heartbeat'], 1000.0)
    up = next(c for c in fake.calls if 'up' in c)
    self.assertTrue('--hostname=bp-support-a778f390e911fcd5' in up, up)
    # teardown: log out first (the node leaves at once), then stop the unit
    tail = [c for c in fake.calls if 'logout' in c or c[:3] == ['sudo', 'systemctl', 'stop']]
    self.assertTrue('logout' in tail[-2], tail)
    self.assertEqual(tail[-1], ['sudo', 'systemctl', 'stop', rs.UNIT])

  def test_session_ends_at_the_deadline(self):
    fake = FakeTailscale(rs.shm_dir(), [{'BackendState': 'Running', 'Self': {}}])
    ticks = iter([0.0] * 6 + [rs.MAX_SESSION_S + 1.0] * 100)
    session = self.session(fake, threading.Event(), clock=lambda: next(ticks))
    session.run()
    self.assertEqual((session.record['state'], session.record['reason']), (rs.ENDED, 'time'))

  def test_session_reports_why_tailscale_refused(self):
    fake = FakeTailscale(rs.shm_dir(), [{'BackendState': 'NeedsLogin', 'AuthURL': LINK}], up_exit=1)
    session = self.session(fake, threading.Event(), clock=lambda: 0.0)
    with self.assertRaisesRegex(RuntimeError, 'tag:support'):
      session.run()


class TestEndReason(unittest.TestCase):
  def test_end_reason(self):
    self.assertEqual(rsd.end_reason(FakeParams(IsOffroad=False)), 'drive')
    self.assertEqual(rsd.end_reason(FakeParams(IsOffroad=True)), 'user')
    self.assertEqual(rsd.end_reason(FakeParams(IsOffroad=True, **{rs.PARAM: True})), 'stopped')

  def test_end_reason_never_raises(self):
    class Broken:
      def get_bool(self, key):
        raise KeyError(key)
    self.assertEqual(rsd.end_reason(Broken()), 'stopped')

  def test_end_reason_reads_only_keys_that_exist(self):
    # the device's Params raises on unknown keys: every key end_reason reads must be declared
    keys = (Path(__file__).resolve().parents[4] / 'openpilot/common/params_keys.h').read_text()
    for key in ('IsOffroad', rs.PARAM, rs.ALERT):
      self.assertTrue(f'{{"{key}"' in keys, key)


class TestReportLink(RemoteSupportTest):
  def test_report_endpoint(self):
    self.assertEqual(rsd.report_endpoint(DSN), ('https://reports.example:8443/api/9/store/', '0123abcd'))
    self.assertEqual(rsd.report_endpoint('https://k@reports.example/12'), ('https://reports.example/api/12/store/', 'k'))
    for bad in ('', 'https://reports.example/9', 'https://k@reports.example/', 'ftp://k@reports.example/9'):
      with self.subTest(dsn=bad), self.assertRaises(ValueError):
        rsd.report_endpoint(bad)

  def test_link_event_puts_the_link_in_a_tag_and_its_own_issue(self):
    event = rsd.link_event(LINK, 'bp-support-abc', 1000.0)
    self.assertEqual(event['tags'], {'link': LINK, 'device': 'bp-support-abc'})
    self.assertEqual(event['fingerprint'], ['bp-remote-support', LINK])
    self.assertEqual(event['culprit'], LINK)  # the text under the title in a chat alert, where the link is clickable
    self.assertTrue('bp-support-abc' in event['message'], event['message'])
    self.assertEqual(len(event['event_id']), 32)
    self.assertNotEqual(rsd.link_event(LINK, 'x', 0)['event_id'], rsd.link_event(LINK, 'x', 0)['event_id'])
    extra = rsd.link_event(LINK, 'x', 0, {'ends': '1797150000', 'version': '2026.003.000', 'branch': ''})['tags']
    self.assertEqual(extra, {'link': LINK, 'device': 'x', 'ends': '1797150000', 'version': '2026.003.000'})

  def test_send_link_posts_the_event_with_the_key(self):
    sent = []

    def urlopen(request, timeout):
      sent.append((request, timeout))
      return FakeResponse(b'{"id": "1"}')
    rsd.send_link(DSN, {'message': 'hi'}, urlopen=urlopen)
    request, timeout = sent[0]
    self.assertEqual((request.full_url, request.get_method()), ('https://reports.example:8443/api/9/store/', 'POST'))
    self.assertTrue(request.get_header('X-sentry-auth').startswith('Sentry sentry_version=7, sentry_key=0123abcd,'))
    self.assertEqual(request.get_header('User-agent'), f'{rs.PROCESS}/1.0')  # not urllib's default, which Cloudflare refuses
    self.assertEqual((request.data, timeout), (b'{"message": "hi"}', rsd.REPORT_TIMEOUT_S))

  def waiting_session(self, **kw):
    self.ready_binaries()
    self.enterContext(patch.object(rsd, 'POLL_S', 0.01))
    fake = FakeTailscale(rs.shm_dir(), [{'BackendState': 'NeedsLogin', 'AuthURL': LINK}])
    stop = threading.Event()
    return self.session(fake, stop, clock=lambda: 0.0, **kw), stop

  @staticmethod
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

  def test_session_sends_each_new_link_once(self):
    sent = []
    session, stop = self.waiting_session(dsn=DSN, send=lambda dsn, event: sent.append((dsn, event)))
    record = self.run_until(session, stop, lambda r: r.get('report') == rs.REPORT_SENT)
    self.assertEqual(record['report'], rs.REPORT_SENT)
    self.assertEqual(len(sent), 1)
    self.assertEqual((sent[0][0], sent[0][1]['tags']['link']), (DSN, LINK))
    self.assertEqual(sent[0][1]['tags']['ends'], str(int(1000.0 + rs.MAX_SESSION_S)))

  def test_session_marks_a_link_it_could_not_send(self):
    self.enterContext(patch.object(rsd, 'REPORT_RETRY_S', (0, 0)))
    tries = []

    def offline(dsn, event):
      tries.append(event)
      raise OSError('no route to host')
    session, stop = self.waiting_session(dsn=DSN, send=offline)
    record = self.run_until(session, stop, lambda r: r.get('report') == rs.REPORT_FAILED)
    self.assertEqual(record['report'], rs.REPORT_FAILED)
    self.assertEqual(len(tries), 2)

  def test_session_without_a_dsn_sends_nothing(self):
    sent = []
    session, stop = self.waiting_session(dsn='', send=lambda dsn, event: sent.append(event))
    record = self.run_until(session, stop, lambda r: r.get('state') == rs.WAITING)
    self.assertEqual(record['state'], rs.WAITING)
    self.assertFalse('report' in record, record)
    self.assertEqual(sent, [])


if __name__ == '__main__':
  unittest.main()
