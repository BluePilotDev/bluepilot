import os
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from openpilot.bluepilot.system.companion_tailnet import tailnet as tn
from openpilot.bluepilot.system.companion_tailnet import tailnetd as tnd
from openpilot.bluepilot.system.remote_support import remote_supportd as rsd
from openpilot.bluepilot.system.remote_support import session as rs

LINK = 'https://login.tailscale.com/a/abc'
DONGLE = 'a778f390e911fcd5'
RUNNING = {'BackendState': 'Running', 'CurrentTailnet': {'Name': 'owner.example'}, 'Self': {'TailscaleIPs': ['100.101.102.103', 'fd7a::1']}}


class FakeParams:
  def __init__(self, **values):
    self.values = dict(values)

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key):
    return self.values.get(key)

  def put_bool(self, key, value):
    self.values[key] = value


class FakeProc:
  def __init__(self, exit_code=None):
    self.exit_code = exit_code
    self.signals: list[str] = []

  def poll(self):
    return self.exit_code

  def terminate(self):
    self.signals.append('terminate')
    self.exit_code = 0

  def kill(self):
    self.signals.append('kill')
    self.exit_code = -9

  def wait(self, timeout=None):
    return self.exit_code


class FakeTailscale:
  """Plays tailscaled, `tailscale up` and `tailscale logout` for Node: records every command, answers status from a
  script of states. tailscaled makes its socket as it starts, unless it dies at once."""

  def __init__(self, statuses: list[dict], daemon_exit=None, up_exit=None, logout=None):
    self.statuses = statuses
    self.daemon_exit = daemon_exit
    self.up_exit = up_exit
    self.logout = logout
    self.calls: list[list[str]] = []
    self.daemons: list[FakeProc] = []

  def popen(self, cmd, **kw):
    self.calls.append(cmd)
    if cmd[0].endswith('tailscaled'):
      proc = FakeProc(self.daemon_exit)
      if self.daemon_exit is None:
        Path(next(a for a in cmd if a.startswith('--socket=')).split('=', 1)[1]).touch()
      self.daemons.append(proc)
      return proc
    return FakeProc(self.up_exit)

  def run(self, cmd, **kw):
    self.calls.append(cmd)
    if 'logout' in cmd and self.logout is not None:
      raise self.logout
    return subprocess.CompletedProcess(cmd, 0, stdout='', stderr='')

  def status(self, sock):
    assert sock == tn.socket_path()
    return self.statuses.pop(0) if len(self.statuses) > 1 else self.statuses[0]


class TailnetTest(unittest.TestCase):
  """Each test gets its own folders, remote support's included."""

  def setUp(self):
    self.tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.dict(os.environ, {
      'BP_COMPANION_TAILNET_SHM': str(self.tmp / 'shm'), 'BP_COMPANION_TAILNET_DIR': str(self.tmp / 'data'),
      'BP_REMOTE_SUPPORT_SHM': str(self.tmp / 'rs_shm'), 'BP_REMOTE_SUPPORT_DIR': str(self.tmp / 'rs_data')}))

  def ready_binaries(self, directory: Path):
    directory.mkdir(parents=True)
    for name in rsd.BINARIES:
      (directory / name).write_text('')
      (directory / name).chmod(0o755)


class TestTailnetModule(TailnetTest):
  def test_should_run_only_parked_and_on_or_signing_out(self):
    self.assertTrue(tn.should_run(False, FakeParams(**{tn.PARAM: True}), None))
    self.assertTrue(tn.should_run(False, FakeParams(**{tn.SIGN_OUT: True}), None))
    self.assertFalse(tn.should_run(True, FakeParams(**{tn.PARAM: True, tn.SIGN_OUT: True}), None))
    self.assertFalse(tn.should_run(False, FakeParams(**{rs.PARAM: True}), None))

  def test_hostname(self):
    self.assertEqual(tn.hostname(DONGLE), f'bluepilot-{DONGLE}')
    self.assertEqual(tn.hostname(None), 'bluepilot')

  def test_record_round_trip_and_missing_or_bad(self):
    self.assertEqual(tn.read_record(), {})
    tn.write_record({'state': tn.CONNECTED})
    self.assertEqual(tn.read_record(), {'state': tn.CONNECTED})
    tn.record_path().write_text('[1]')
    self.assertEqual(tn.read_record(), {})

  def test_connected_address_needs_a_live_connected_node_in_tailscales_range(self):
    now = time.monotonic()
    record = {'state': tn.CONNECTED, 'ip': '100.101.102.103', 'heartbeat': now}
    self.assertEqual(tn.connected_address(record, now), '100.101.102.103')
    self.assertIsNone(tn.connected_address(record, now + tn.STALE_S + 1))
    self.assertIsNone(tn.connected_address({**record, 'state': tn.SIGN_IN}, now))
    self.assertIsNone(tn.connected_address({**record, 'ip': '192.168.1.20'}, now))
    self.assertIsNone(tn.connected_address({**record, 'heartbeat': None}, now))
    tn.write_record(record)
    self.assertEqual(tn.connected_address(now=now), '100.101.102.103')

  def test_document_gives_the_link_only_while_signing_in(self):
    now = time.monotonic()
    params = FakeParams(**{tn.PARAM: True})
    waiting = tn.document(params, {'state': tn.SIGN_IN, 'auth_url': LINK, 'hostname': 'bluepilot', 'heartbeat': now}, now)
    self.assertEqual(waiting, {'enabled': True, 'signOutPending': False, 'state': tn.SIGN_IN, 'port': tn.PORT,
                               'remoteSettings': False, 'signedIn': True, 'hostname': 'bluepilot', 'signInUrl': LINK})
    connected = tn.document(params, {'state': tn.CONNECTED, 'auth_url': LINK, 'ip': '100.64.0.7', 'tailnet': 'owner.example',
                                     'heartbeat': now}, now)
    self.assertNotIn('signInUrl', connected)
    self.assertEqual((connected['address'], connected['tailnet']), ('100.64.0.7', 'owner.example'))
    self.assertEqual(tn.document(params, {'state': tn.CONNECTED, 'heartbeat': now - 60}, now)['state'], tn.STOPPED)
    self.assertEqual(tn.document(FakeParams(**{tn.SIGN_OUT: True, tn.REMOTE_SETTINGS: True}), {}, now),
                     {'enabled': False, 'signOutPending': True, 'state': tn.STOPPED, 'port': tn.PORT, 'remoteSettings': True,
                      'signedIn': False})
    self.assertNotIn('address', tn.document(params, {'state': tn.SIGNED_OUT, 'ip': '100.64.0.7'}, now))

  def test_nothing_is_shared_with_remote_support(self):
    ours = [tn.shm_dir(), tn.socket_path(), tn.record_path(), tn.state_dir(), tnd.install_dir()]
    theirs = [rs.shm_dir(), rs.socket_path(), rs.record_path(), rs.install_dir()]
    for path in ours:
      for other in theirs:
        self.assertFalse(path == other or other in path.parents or path in other.parents, (path, other))
    self.assertNotEqual(tn.PARAM, rs.PARAM)
    self.assertNotEqual(tn.PROCESS, rs.PROCESS)


class TestCommands(TailnetTest):
  def test_tailscaled_runs_in_userspace_without_root(self):
    cmd = tnd.tailscaled_command(Path('/bin_dir'), tn.state_dir(), tn.socket_path())
    self.assertEqual(cmd[0], '/bin_dir/tailscaled')
    self.assertIn('--tun=userspace-networking', cmd)
    self.assertIn(f'--socket={tn.socket_path()}', cmd)
    self.assertIn(f'--statedir={tn.state_dir()}', cmd)
    self.assertIn('--port=0', cmd)
    self.assertFalse(any(a in ('sudo', 'systemd-run') or rs.TUN in a or rs.UNIT in a for a in cmd), cmd)

  def test_up_has_no_ssh_tags_or_dns(self):
    args = tnd.up_args(f'bluepilot-{DONGLE}')
    self.assertEqual(args, ['up', f'--hostname=bluepilot-{DONGLE}', '--accept-dns=false'])
    self.assertEqual(tnd.tailscale_command(Path('/b'), tn.socket_path(), 'logout'), ['/b/tailscale', f'--socket={tn.socket_path()}', 'logout'])

  def test_node_state(self):
    self.assertEqual(tnd.node_state({'backend': 'Running', 'auth_url': ''}), tn.CONNECTED)
    self.assertEqual(tnd.node_state({'backend': 'NeedsLogin', 'auth_url': LINK}), tn.SIGN_IN)
    self.assertEqual(tnd.node_state({'backend': 'NeedsMachineAuth', 'auth_url': ''}), tn.APPROVAL)
    self.assertEqual(tnd.node_state({'backend': 'Starting', 'auth_url': ''}), tn.STARTING)


class NodeTest(TailnetTest):
  def setUp(self):
    super().setUp()
    self.enterContext(patch.object(tnd, 'POLL_S', 0))
    self.enterContext(patch.object(tnd, 'RETRY_S', 0))
    self.fetched: list[Path] = []

  def fetch(self, directory, on_progress):
    self.fetched.append(directory)
    self.ready_binaries(directory)

  def node(self, fake, params, stop, stop_at: str):
    node = tnd.Node(params, stop, run=fake.run, popen=fake.popen, status=fake.status, fetch=self.fetch,
                    monotonic=lambda: 0.0)
    self.seen: list[dict] = []
    real_write = node._write

    def write(**fields):
      real_write(**fields)
      self.seen.append(dict(node.record))
      if node.record.get('state') == stop_at:
        stop.set()
    node._write = write  # type: ignore[method-assign]
    return node


class TestBinaries(NodeTest):
  def test_remote_supports_complete_copy_is_used_and_left_alone(self):
    self.ready_binaries(rs.install_dir())
    before = {p.name: p.stat().st_mtime_ns for p in rs.install_dir().iterdir()}
    node = self.node(FakeTailscale([RUNNING]), FakeParams(), threading.Event(), '')
    self.assertEqual(node._binaries(), rs.install_dir())
    self.assertEqual(self.fetched, [])
    self.assertEqual({p.name: p.stat().st_mtime_ns for p in rs.install_dir().iterdir()}, before)

  def test_without_it_the_node_downloads_its_own_copy(self):
    node = self.node(FakeTailscale([RUNNING]), FakeParams(), threading.Event(), '')
    self.assertEqual(node._binaries(), tnd.install_dir())
    self.assertEqual(self.fetched, [tnd.install_dir()])
    self.assertFalse(rs.install_dir().exists())
    self.assertEqual(node._binaries(), tnd.install_dir())
    self.assertEqual(len(self.fetched), 1)


class TestNode(NodeTest):
  def setUp(self):
    super().setUp()
    self.ready_binaries(rs.install_dir())

  def test_signs_in_connects_and_stays_signed_in_when_stopped(self):
    fake = FakeTailscale([{'BackendState': 'NeedsLogin', 'AuthURL': LINK}, RUNNING])
    stop = threading.Event()
    node = self.node(fake, FakeParams(DongleId=DONGLE, **{tn.PARAM: True}), stop, tn.CONNECTED)
    node.run()
    node.teardown()
    node.finish()

    signing_in = [r for r in self.seen if r.get('state') == tn.SIGN_IN]
    self.assertTrue(signing_in and signing_in[-1]['auth_url'] == LINK, self.seen)
    record = tn.read_record()
    self.assertEqual((record['state'], record['ip'], record['tailnet'], record['auth_url']),
                     (tn.CONNECTED, '100.101.102.103', 'owner.example', ''))
    self.assertEqual(record['hostname'], f'bluepilot-{DONGLE}')
    up = next(c for c in fake.calls if 'up' in c)
    self.assertIn(f'--hostname=bluepilot-{DONGLE}', up)
    self.assertEqual(fake.calls[0][0], str(rs.install_dir() / 'tailscaled'))
    # stopping leaves the node signed in: no logout, the state kept, tailscaled stopped
    self.assertFalse(any('logout' in c for c in fake.calls))
    self.assertTrue(tn.state_dir().is_dir())
    self.assertEqual(fake.daemons[0].signals, ['terminate'])

  def test_remote_support_is_never_touched(self):
    rs.write_record({'state': rs.CONNECTED, 'ip': '100.64.0.9'})
    fake = FakeTailscale([RUNNING])
    node = self.node(fake, FakeParams(**{tn.PARAM: True}), threading.Event(), tn.CONNECTED)
    node.run()
    node.teardown()
    node.finish()
    for cmd in fake.calls:
      joined = ' '.join(cmd)
      self.assertNotIn('sudo', cmd)
      self.assertFalse(any(word in joined for word in ('systemctl', 'systemd-run', rs.UNIT, rs.TUN, str(rs.shm_dir()))), cmd)
    self.assertEqual(rs.read_record(), {'state': rs.CONNECTED, 'ip': '100.64.0.9'})
    self.assertEqual(sorted(p.name for p in rs.shm_dir().iterdir()), ['record.json'])

  def test_sign_out_logs_out_erases_the_state_and_clears_the_request(self):
    tn.state_dir().mkdir(parents=True)
    (tn.state_dir() / 'tailscaled.state').write_text('{}')
    fake = FakeTailscale([RUNNING])
    params = FakeParams(**{tn.SIGN_OUT: True})
    node = self.node(fake, params, threading.Event(), tn.SIGNED_OUT)
    node.run()
    node.finish()
    self.assertTrue(any(c[-1] == 'logout' for c in fake.calls), fake.calls)
    self.assertFalse(tn.state_dir().exists())
    self.assertFalse(params.get_bool(tn.SIGN_OUT))
    self.assertEqual((node.record['state'], node.record['ip']), (tn.SIGNED_OUT, ''))
    self.assertEqual(fake.daemons[0].signals, ['terminate'])

  def test_sign_out_erases_the_state_when_logout_fails(self):
    tn.state_dir().mkdir(parents=True)
    (tn.state_dir() / 'tailscaled.state').write_text('{}')
    fake = FakeTailscale([RUNNING], logout=subprocess.TimeoutExpired('tailscale', 10))
    params = FakeParams(**{tn.SIGN_OUT: True, tn.PARAM: True})
    node = self.node(fake, params, threading.Event(), tn.SIGNED_OUT)
    node.run()
    node.finish()
    # still on, so the next node starts fresh: the old node key is gone
    self.assertFalse((tn.state_dir() / 'tailscaled.state').exists())
    self.assertFalse(params.get_bool(tn.SIGN_OUT))

  def test_turning_it_off_stops_tailscaled(self):
    params = FakeParams(**{tn.PARAM: True})
    fake = FakeTailscale([RUNNING])
    node = self.node(fake, params, threading.Event(), tn.STOPPED)
    real_show = node._show

    def show(status):
      real_show(status)
      params.values[tn.PARAM] = False
    node._show = show  # type: ignore[method-assign]
    node.run()
    node.finish()
    self.assertEqual(node.record['state'], tn.STOPPED)
    self.assertEqual(fake.daemons[0].signals, ['terminate'])

  def test_a_failure_is_shown_and_tried_again(self):
    fake = FakeTailscale([RUNNING], daemon_exit=1)
    node = self.node(fake, FakeParams(**{tn.PARAM: True}), threading.Event(), tn.ERROR)
    node.run()
    node.finish()
    self.assertEqual((node.record['state'], node.record['error']), (tn.ERROR, 'Tailscale stopped as it started.'))

  def test_a_refused_sign_in_is_shown_without_the_link(self):
    fake = FakeTailscale([{'BackendState': 'NeedsLogin', 'AuthURL': ''}], up_exit=1)
    node = self.node(fake, FakeParams(**{tn.PARAM: True}), threading.Event(), tn.ERROR)
    real_launch = node._launch_up

    def launch(bin_dir, host):
      real_launch(bin_dir, host)
      (tn.shm_dir() / 'up.log').write_text(f'To authenticate, visit:\n\n\t{LINK}\n\nbackend error: invalid key\n')
    node._launch_up = launch  # type: ignore[method-assign]
    node.run()
    node.finish()
    self.assertEqual(node.record['error'], 'backend error: invalid key')

  def test_an_expired_key_asks_for_a_new_link(self):
    fake = FakeTailscale([{'BackendState': 'NeedsLogin', 'AuthURL': ''}, {'BackendState': 'NeedsLogin', 'AuthURL': LINK}],
                         up_exit=0)
    node = self.node(fake, FakeParams(**{tn.PARAM: True}), threading.Event(), tn.SIGN_IN)
    node.run()
    node.finish()
    self.assertEqual(sum('up' in c for c in fake.calls), 2)
    self.assertEqual(node.record['auth_url'], LINK)


if __name__ == '__main__':
  unittest.main()
