"""The parked-stats handshake: the menus' wanted flag, manager's gate, the record and when the link may be borrowed."""
import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

from openpilot.bluepilot.system.jetson import stats


class Params:
  def __init__(self, link):
    self.link = link

  def get(self, key, return_default=False):
    assert key == 'JetlinkLink'
    if isinstance(self.link, Exception):
      raise self.link
    return self.link


class TestStats(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    patcher = mock.patch.dict(os.environ, {'BP_JETSON_SHM': self.tmp.name})
    patcher.start()
    self.addCleanup(patcher.stop)

  def test_wanted_follows_the_touch(self):
    self.assertFalse(stats.is_wanted())
    stats.touch_wanted()
    self.assertTrue(stats.is_wanted())
    now = time.time()  # noqa: TID251
    self.assertFalse(stats.is_wanted(now=now + stats.WANTED_FOR_S + 1))

  def test_a_wake_request_lasts_until_taken_or_stale(self):
    self.assertFalse(stats.wake_requested())
    stats.request_wake()
    self.assertTrue(stats.wake_requested())
    now = stats.wake_path().stat().st_mtime
    self.assertFalse(stats.wake_requested(now=now + stats.WAKE_FOR_S + 1))
    stats.clear_wake()
    self.assertFalse(stats.wake_requested())
    stats.clear_wake()  # taking it twice is fine

  def test_touch_never_raises(self):
    stats.touch_wanted(Path('/proc/no/such/dir/flag'))

  def test_gate(self):
    stats.touch_wanted()
    self.assertTrue(stats.should_run(False, Params(1), None))
    self.assertFalse(stats.should_run(True, Params(1), None), "never onroad")
    for link in (0, 2, None, ValueError("bad")):
      with self.subTest(link=link):
        self.assertFalse(stats.should_run(False, Params(link), None))

  def test_gate_without_a_menu(self):
    self.assertFalse(stats.should_run(False, Params(1), None))

  def test_record_round_trip(self):
    self.assertIsNone(stats.read_record())
    record = {'ok': True, 'reason': None, 'at': 12.5, 'sample': {'host': {'temp_c': 50.0}}}
    stats.write_record(record)
    self.assertEqual(stats.read_record(), record)
    stats.record_path().write_text('not json')
    self.assertIsNone(stats.read_record())

  def test_blocker(self):
    idle = {'link': 'usb', 'present': True, 'dormant': False, 'worker': False}
    self.assertIsNone(stats.blocker(idle, True))
    cases = {
      'no_owner': (None, False),
      'not_usb': ({**idle, 'link': 'cable'}, True),
      'asleep': ({**idle, 'dormant': True}, True),
      'no_host': ({**idle, 'present': False}, True),
      'busy': ({**idle, 'worker': True}, True),
    }
    for want, (owner, alive) in cases.items():
      with self.subTest(want=want):
        self.assertEqual(stats.blocker(owner, alive), want)
        self.assertIn(want, stats.REASONS)
    self.assertEqual(stats.blocker(idle, False), 'no_owner', "a record that stopped updating is no owner")


if __name__ == '__main__':
  unittest.main()
