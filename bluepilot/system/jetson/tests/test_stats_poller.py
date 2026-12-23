"""bp_jetson_stats against a fake JetLink: when it borrows, what it records, and that the link always goes back. The
last test checks the fake against JetLink's own names, and skips without jetlink_repo."""
import inspect
import sys
import unittest
from pathlib import Path

from openpilot.common.basedir import BASEDIR

from openpilot.bluepilot.system.jetson import stats_poller
from openpilot.bluepilot.system.jetson.stats_poller import Poller

IDLE = {'link': 'usb', 'present': True, 'dormant': False, 'worker': False}
HELLO = {'protocol': 9, 'device': 'Orin Nano Super', 'backend': 'trt', 'trt_version': '10.16', 'nonce': 'x'}
STATE = {'temp_c': 48.0, 'power_w': 6.4, 'gpu_load_pct': 0, 'engine_state': 'ready', 'detail': '', 'loaded': 'ab12',
         'frames_served': 0}


class Log:
  def __init__(self):
    self.lines = []

  def warning(self, *args):
    self.lines.append(args)


class Loan:
  def __init__(self):
    self.closed = False

  def close(self):
    self.closed = True


class Client:
  def __init__(self, fail=None):
    self.fail = fail
    self.closed = False
    self.calls = []

  def hello(self, timeout):
    self.calls.append('hello')
    return HELLO

  def state(self, timeout):
    self.calls.append('state')
    if self.fail:
      raise self.fail
    return dict(STATE)

  def close(self):
    self.closed = True


class Parts:
  def __init__(self, owner=IDLE, alive=True, lend=True, client=None):
    self._owner, self._alive, self._lend = owner, alive, lend
    self.client = client or Client()
    self.loans = []
    self.timeouts = []

  def owner(self):
    return self._owner, self._alive

  def borrow(self, timeout=stats_poller.BORROW_TIMEOUT_S):
    self.timeouts.append(timeout)
    if not self._lend:
      return None
    self.loans.append(Loan())
    return self.loans[-1]

  def connect(self, log, loan):
    return self.client


def poller(parts, clock=lambda: 100.0, wake=False, write=lambda record: None):
  asked = [wake]

  def clear():
    asked[0] = False
  return Poller(parts=parts, log=Log(), write=write, clock=clock, wake_requested=lambda: asked[0], clear_wake=clear)


class TestPoller(unittest.TestCase):
  def test_sample(self):
    parts = Parts()
    record = poller(parts).sample()
    self.assertTrue(record['ok'])
    sample = record['sample']
    self.assertEqual(sample['host'], {'temp_c': 48.0, 'power_w': 6.4, 'gpu_load_pct': 0})
    self.assertEqual(sample['engine']['engine_state'], 'ready')
    self.assertEqual(sample['server'], {'protocol': 9, 'device': 'Orin Nano Super', 'backend': 'trt', 'trt_version': '10.16'})
    self.assertEqual(parts.client.calls, ['hello', 'state'], "a hello first: the server drops a new client's seqs otherwise")
    self.assertTrue(parts.client.closed)
    self.assertTrue(parts.loans[0].closed, "the link goes straight back")

  def test_never_borrows_when_blocked(self):
    cases = {'busy': {**IDLE, 'worker': True}, 'asleep': {**IDLE, 'dormant': True}, 'no_host': {**IDLE, 'present': False},
             'not_usb': {**IDLE, 'link': 'cable'}}
    for reason, owner in cases.items():
      with self.subTest(reason=reason):
        parts = Parts(owner=owner)
        record = poller(parts).sample()
        self.assertEqual((record['ok'], record['reason']), (False, reason))
        self.assertEqual(parts.loans, [])
    parts = Parts(alive=False)
    self.assertEqual(poller(parts).sample()['reason'], 'no_owner')
    self.assertEqual(parts.loans, [])

  def test_wake_borrows_once_while_asleep(self):
    written = []
    parts = Parts(owner={**IDLE, 'dormant': True})
    p = poller(parts, wake=True, write=written.append)
    record = p.sample()
    self.assertTrue(record['ok'])
    self.assertEqual(parts.timeouts, [stats_poller.WAKE_TIMEOUT_S], "the borrow waits for the Jetson to wake")
    self.assertEqual([r['reason'] for r in written], ['waking'], "the menus say so before the long wait")
    self.assertEqual(p.sample()['reason'], 'asleep', "one tap, one wake: the request is used up")
    self.assertEqual(len(parts.loans), 1)

  def test_a_wake_that_is_not_lent_failed(self):
    parts = Parts(owner={**IDLE, 'dormant': True}, lend=False)
    self.assertEqual(poller(parts, wake=True).sample()['reason'], 'failed')

  def test_wake_is_only_for_asleep(self):
    parts = Parts(owner={**IDLE, 'worker': True})
    self.assertEqual(poller(parts, wake=True).sample()['reason'], 'busy')
    self.assertEqual(parts.loans, [])

  def test_lent_elsewhere(self):
    self.assertEqual(poller(Parts(lend=False)).sample()['reason'], 'lent')

  def test_failure_gives_the_link_back_and_keeps_the_last_sample(self):
    t = [100.0]
    parts = Parts()
    p = poller(parts, clock=lambda: t[0])
    good = p.sample()
    parts.client = Client(fail=TimeoutError('no STATE_RESP'))
    t[0] = 102.0
    record = p.sample()
    self.assertEqual((record['ok'], record['reason']), (False, 'failed'))
    self.assertEqual(record['sample'], good['sample'])
    self.assertTrue(parts.client.closed)
    self.assertTrue(all(loan.closed for loan in parts.loans))

  def test_interrupt_mid_exchange_gives_the_link_back(self):
    parts = Parts(client=Client(fail=KeyboardInterrupt()))
    with self.assertRaises(KeyboardInterrupt):
      poller(parts).sample()
    self.assertTrue(parts.client.closed)
    self.assertTrue(parts.loans[0].closed)

  def test_no_jetlink(self):
    class Missing(Poller):
      def _get_parts(self):
        raise ImportError("no usable JetLink")
    record = Missing(log=Log(), write=lambda r: None, clock=lambda: 1.0).sample()
    self.assertEqual(record['reason'], 'no_jetlink')

  def test_run_samples_at_its_period(self):
    t = [0.0]
    written = []
    p = Poller(parts=Parts(), log=Log(), write=written.append, clock=lambda: t[0], wake_requested=lambda: False)

    def sleep(dt):
      t[0] += dt
    p.run(should_stop=lambda: t[0] >= 3 * stats_poller.SAMPLE_PERIOD_S - stats_poller.POLL_S / 2, sleep=sleep)
    self.assertEqual(len(written), 3)


_JETLINK_REPO = Path(BASEDIR) / 'jetlink_repo'


@unittest.skipUnless((_JETLINK_REPO / 'jetlink' / '__init__.py').is_file(), "jetlink_repo is not checked out")
class TestJetLinkNames(unittest.TestCase):
  def test_jetlink_has_what_the_poller_calls(self):
    if str(_JETLINK_REPO) not in sys.path:
      sys.path.append(str(_JETLINK_REPO))
    from jetlink.client import JetlinkClient
    from jetlink.comma import gadget, lending
    from jetlink.comma.owner import Owner
    from jetlink.openpilot import link
    self.assertTrue(callable(gadget.owner_status) and callable(gadget.owner_alive))
    self.assertIn('timeout', inspect.signature(lending.borrow).parameters)
    self.assertTrue(callable(lending.Loan.close))
    self.assertTrue({'deadline', 'name', 'wait'} <= set(inspect.signature(link.connect).parameters))
    for method in ('hello', 'state'):
      self.assertIn('timeout', inspect.signature(getattr(JetlinkClient, method)).parameters)
    self.assertTrue(callable(JetlinkClient.close))
    # the owner's status record carries what stats.blocker() reads
    source = inspect.getsource(Owner.status_record)
    for key in ('link', 'present', 'dormant', 'worker'):
      self.assertIn(f"'{key}'", source)

if __name__ == '__main__':
  unittest.main()
