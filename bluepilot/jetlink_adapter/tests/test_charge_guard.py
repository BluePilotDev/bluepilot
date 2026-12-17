"""
The Charge Phone guard (bluepilot/jetlink_adapter/charge_guard.py, #327): a comma whose supply can't carry a charging
iPhone restarts a second after JetLink's swap, every boot. Two short boots in a row with the iOS link and Charge Phone
on, and the third turns Charge Phone off with an offroad alert.
"""
import types
import unittest
from unittest import mock

from openpilot.bluepilot import jetlink_adapter
from openpilot.bluepilot.jetlink_adapter import charge_guard as cg
from openpilot.bluepilot.jetlink_adapter.tests.test_jetlink import ParamsStoreTest

KEYS = jetlink_adapter.KEYS
IOS, USB, OFF = 2, 1, 0
ALERT_TEXT = " ".join((
  "JetLink turned Charge Phone off: the comma restarted twice in a row within 3 minutes of starting with it on.",
  "Its power supply may not be able to charge a phone as well. If those were only short drives, turn it back on in",
  "the JetLink settings.",
))


class TestChargeGuard(ParamsStoreTest):
  def setUp(self):
    super().setUp()
    from openpilot.common.params import Params
    self.params = Params()
    self.arm(IOS, True)

  def arm(self, link, charge):
    self.params.put(KEYS.link, link, block=True)
    self.params.put_bool(KEYS.charge_phone, charge, block=True)

  def boot(self, n, uptime=5.):
    return cg.on_owner_start(self.params, f'boot-{n}', uptime)

  def count(self):
    return (self.params.get(cg.BOOTS) or {}).get('count', 0)

  def charging(self):
    return self.params.get_bool(KEYS.charge_phone)

  def alert(self):
    return self.params.get(cg.ALERT)

  def test_the_third_short_boot_turns_charging_off(self):
    self.boot(1)
    self.boot(2)
    self.assertEqual(self.count(), 2)
    self.assertTrue(self.charging())
    self.assertIsNone(self.alert())

    self.boot(3)
    self.assertFalse(self.charging())
    self.assertEqual(self.alert()['text'], ALERT_TEXT)
    self.assertEqual(self.count(), 0)

    # charging is off now: the next boots count nothing
    self.boot(4)
    self.boot(5)
    self.assertEqual(self.count(), 0)

  def test_a_boot_that_reaches_3_minutes_clears_the_count(self):
    # the clear is due 3 minutes into the boot, by uptime
    self.assertEqual(self.boot(1, uptime=30.), 150.)
    cg.clear(self.params)
    self.assertEqual(self.count(), 0)
    # an owner that starts past 3 minutes clears it too, and has nothing to wait for
    self.boot(2)
    self.assertEqual(self.count(), 1)
    self.assertIsNone(self.boot(2, uptime=181.))
    self.assertEqual(self.count(), 0)
    self.assertTrue(self.charging())

  def test_run_clears_the_count_on_a_timer(self):
    timers = []

    class Timer:
      def __init__(self, wait, fn, args):
        self.wait, self.fn, self.args = wait, fn, args
        timers.append(self)

      def start(self):
        self.started = self.daemon

    cg.run(self.params, lambda: 'boot-1', lambda: 100., timer=Timer)
    self.assertEqual(self.count(), 1)
    self.assertEqual(len(timers), 1)
    self.assertEqual(timers[0].wait, 80.)
    self.assertTrue(timers[0].started)  # a daemon: it never holds the owner's exit
    timers[0].fn(*timers[0].args)
    self.assertEqual(self.count(), 0)

  def test_nothing_waits_with_no_count(self):
    self.arm(IOS, False)
    self.assertIsNone(self.boot(1))

  def test_an_owner_restart_in_the_same_boot_counts_once(self):
    self.boot(1)
    self.boot(1, uptime=40.)
    self.boot(1, uptime=90.)
    self.assertEqual(self.count(), 1)
    self.boot(2)
    self.boot(2, uptime=60.)
    self.assertEqual(self.count(), 2)
    self.assertTrue(self.charging())
    # the boot that turned it off is not counted either, if the owner restarts after the user turns it back on
    self.boot(3)
    self.assertFalse(self.charging())
    self.arm(IOS, True)
    self.boot(3, uptime=60.)
    self.assertEqual(self.count(), 0)

  def test_nothing_is_counted_unless_ios_and_charging(self):
    for link, charge in ((OFF, True), (USB, True), (IOS, False)):
      with self.subTest(link=link, charge=charge):
        self.params.remove(cg.BOOTS)
        self.arm(link, charge)
        for n in range(4):
          self.boot(n)
        self.assertIsNone(self.params.get(cg.BOOTS))
        self.assertEqual(self.charging(), charge)
        self.assertIsNone(self.alert())

  def test_a_corrupt_or_missing_state_is_count_zero(self):
    for text in (None, '{not json', '[1, 2]', '{"count": "two", "boot": 3}', '{"count": -4}'):
      with self.subTest(text=text):
        path = self.store / cg.BOOTS
        if text is None:
          path.unlink(missing_ok=True)
        else:
          path.write_text(text)
        self.boot(1)
        self.assertEqual(self.count(), 1)
        self.assertTrue(self.charging())


class TestOwnerStart(unittest.TestCase):
  def _main(self, agnos):
    order = []
    owner = types.SimpleNamespace(main=lambda: order.append('owner'))

    def thread(target, name, daemon):
      self.assertIs(target, jetlink_adapter.adb_guard)
      self.assertTrue(daemon)
      return types.SimpleNamespace(start=lambda: order.append(name))
    with mock.patch.object(jetlink_adapter, '_AGNOS', agnos), \
         mock.patch.object(jetlink_adapter, '_adapter_class', lambda: owner), \
         mock.patch.object(jetlink_adapter.threading, 'Thread', thread), \
         mock.patch.object(cg, 'run', lambda: order.append('guard')):
      jetlink_adapter.main()
    return order

  def test_the_guards_run_before_the_owner_on_a_comma(self):
    # the ADB guard (#584) is a thread: JetLink's owner never returns
    self.assertEqual(self._main(True), ['guard', 'adb_guard', 'owner'])
    self.assertEqual(self._main(False), ['owner'])

  def test_a_failing_guard_does_not_stop_the_owner(self):
    def boom():
      raise RuntimeError('boom')
    with mock.patch.object(cg, 'on_owner_start', boom), mock.patch.object(cg, 'cloudlog') as log:
      cg.run(object(), lambda: 'boot-1', lambda: 5.)
      cg.run(object(), lambda: 1 / 0, lambda: 5.)
    self.assertEqual(log.exception.call_count, 2)


if __name__ == "__main__":
  unittest.main()
