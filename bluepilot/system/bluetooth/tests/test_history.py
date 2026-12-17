import json
import unittest
from unittest.mock import Mock, patch

from bluepilot.system import software_history as sh
from bluepilot.system.bluetooth import history, session

TARGET = "5a1e0c4b" + "0" * 32
PLAN = {"from": {}, "to": {"commit": TARGET}, "direction": "older", "commits": 3, "submodules": [], "panda": "unchanged",
        "pandaReason": "", "fetch": False, "notes": []}


class TestHistory(unittest.TestCase):
  def setUp(self):
    self.parked = self.enterContext(patch.object(history.pairing, "parked", return_value=True))
    self.flags = {"IsOffroad": True}
    self.params = Mock()
    self.params.get_bool.side_effect = lambda key: self.flags.get(key, False)
    self.plan = self.enterContext(patch.object(history.sh, "plan", return_value=PLAN))
    self.return_plan = self.enterContext(patch.object(history.sh, "return_plan", return_value=PLAN))
    self.start = self.enterContext(patch.object(history.sh, "start"))
    self.snapshot = self.enterContext(patch.object(history.sh, "snapshot", return_value={"revision": 1}))
    self.authorized = Mock(return_value=True)
    self.history = history.History(self.params, self.authorized)

  def command(self, operation, argument=0, fragment=b""):
    return self.history.command(operation, argument, fragment, lambda value: value)

  def test_checkout_runs_the_armed_commit(self):
    armed = self.command(history.HISTORY_ARM, 0, TARGET.encode())
    self.assertEqual((armed["action"], armed["plan"], armed["expiresIn"]), (sh.CHECKOUT, PLAN, history.ARM_SECONDS))
    reply = self.command(history.HISTORY_CONFIRM, armed["token"])
    self.assertTrue(reply["done"])
    self.start.assert_called_once_with(sh.CHECKOUT, TARGET)
    self.plan.assert_called_with(TARGET)  # checked again at confirm

  def test_return(self):
    armed = self.command(history.HISTORY_ARM, 1)
    self.assertEqual(armed["action"], sh.RETURN)
    self.assertTrue(self.command(history.HISTORY_CONFIRM, armed["token"])["done"])
    self.start.assert_called_once_with(sh.RETURN, "")

  def test_a_refused_plan_is_a_reply(self):
    self.plan.side_effect = sh.HistoryError("That commit needs AGNOS 12.3; this comma runs 12.4.")
    self.assertEqual(self.command(history.HISTORY_ARM, 0, TARGET.encode()),
                     {"action": sh.CHECKOUT, "error": "That commit needs AGNOS 12.3; this comma runs 12.4."})
    self.assertIsNone(self.history.armed)

  def test_malformed_arms(self):
    for argument, fragment in ((0, b""), (0, TARGET[:12].encode()), (0, TARGET.upper().encode()), (1, b"x"), (2, b"")):
      with self.subTest(argument=argument, fragment=fragment), self.assertRaises(ValueError):
        self.command(history.HISTORY_ARM, argument, fragment)

  def test_nothing_runs_after_driving_off(self):
    armed = self.command(history.HISTORY_ARM, 0, TARGET.encode())
    self.flags["IsOffroad"] = False
    with self.assertRaises(PermissionError):
      self.command(history.HISTORY_CONFIRM, armed["token"])
    self.parked.return_value, self.flags["IsOffroad"] = False, True
    for operation, argument in ((history.HISTORY_ARM, 1), (history.HISTORY_REFRESH, 0)):
      with self.assertRaises(PermissionError):
        self.command(operation, argument)
    self.start.assert_not_called()

  def test_a_token_runs_once_and_expires(self):
    armed = self.command(history.HISTORY_ARM, 0, TARGET.encode())
    with self.assertRaises(ValueError):
      self.command(history.HISTORY_CONFIRM, armed["token"] ^ 1)
    with self.assertRaises(ValueError):  # a wrong token disarms
      self.command(history.HISTORY_CONFIRM, armed["token"])
    armed = self.command(history.HISTORY_ARM, 0, TARGET.encode())
    with patch.object(history.time, "monotonic", return_value=1e12):
      self.assertIn("expired", self.command(history.HISTORY_CONFIRM, armed["token"])["error"])
    self.start.assert_not_called()

  def test_the_comma_changed_since_arming(self):
    armed = self.command(history.HISTORY_ARM, 0, TARGET.encode())
    self.plan.side_effect = sh.HistoryError(sh.BUSY)
    self.assertEqual(self.command(history.HISTORY_CONFIRM, armed["token"])["error"], sh.BUSY)
    self.start.assert_not_called()

  def test_reading_needs_no_park(self):
    self.parked.return_value, self.authorized.return_value = False, False
    self.assertEqual(self.command(history.HISTORY, 25), {"revision": 1})
    self.snapshot.assert_called_once_with(offset=25)
    with self.assertRaises(PermissionError):
      self.command(history.HISTORY_REFRESH)

  def test_refresh(self):
    self.assertEqual(self.command(history.HISTORY_REFRESH), b"")
    self.start.assert_called_once_with(sh.REFRESH)

  def test_session_advertises_and_routes(self):
    self.assertTrue(session.MORE_CAPABILITIES & session.HISTORY_CAPABILITY)
    self.assertIn(history.HISTORY_ARM, session.FRAGMENT_OPERATIONS)
    self.assertTrue(session.remote_allowed(history.HISTORY, 0))
    for operation in (history.HISTORY_REFRESH, history.HISTORY_ARM, history.HISTORY_CONFIRM):
      self.assertFalse(session.remote_allowed(operation, 0))
    self.assertEqual(json.loads(json.dumps(PLAN)), PLAN)


if __name__ == "__main__":
  unittest.main()
