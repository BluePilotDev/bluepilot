import unittest
from unittest.mock import Mock, patch

from bluepilot.system import software_repair as sr
from bluepilot.system.bluetooth import repairs

NOW = 1_800_000_000.0
TARGET = "6dda9787" + "0" * 32
RESULT = {"branch": "bp-dev", "url": "github.com/example/bluepilot", "head": "8482dbe4" + "0" * 32, "target": TARGET,
          "ahead": 2, "behind": 3, "changed": 1, "staged": True}
PREVIEW = {"action": sr.PREVIEW, "state": sr.DONE, "step": "", "started": NOW - 30, "finished": NOW - 20, "error": "",
           "result": RESULT}


class TestRepairs(unittest.TestCase):
  def setUp(self):
    self.parked = self.enterContext(patch.object(repairs.pairing, "parked", return_value=True))
    self.flags = {"IsOffroad": True, "UpdateAvailable": False, "DisableUpdates": False}
    self.params = Mock()
    self.params.get_bool.side_effect = lambda key: self.flags.get(key, False)
    self.job = None
    self.enterContext(patch.object(repairs.sr, "job", side_effect=lambda: self.job))
    self.busy = self.enterContext(patch.object(repairs.sr, "busy", return_value=False))
    self.prebuilt = self.enterContext(patch.object(repairs.sr, "prebuilt", return_value=False))
    self.start = self.enterContext(patch.object(repairs.sr, "start"))
    self.pid = self.enterContext(patch.object(repairs, "updater_pid", return_value=4242))
    self.enterContext(patch.object(repairs.updater, "read_status", return_value=None))
    self.enterContext(patch.object(repairs.updater, "wall_time", return_value=NOW))
    self.kill = self.enterContext(patch.object(repairs.os, "kill"))
    self.authorized = Mock(return_value=True)
    self.repairs = repairs.Repairs(self.params, self.authorized)

  def number(self, action):
    return repairs.ACTIONS.index(action) + 1

  def run_repair(self, action):
    armed = self.repairs.arm(self.number(action))
    self.assertTrue("token" in armed, armed)
    return armed, self.repairs.confirm(armed["token"])

  def test_everything_is_refused_while_driving(self):
    for parked, offroad in ((False, True), (True, False)):
      self.parked.return_value, self.flags["IsOffroad"] = parked, offroad
      with self.subTest(parked=parked, offroad=offroad):
        self.assertEqual(set(repairs.availability(self.params).values()), {repairs.PARK_FIRST})
        with self.assertRaises(PermissionError):
          self.repairs.arm(self.number(sr.OWNERSHIP))
        with self.assertRaises(PermissionError):
          repairs.preview(self.params)
    self.start.assert_not_called()

  def test_a_repair_armed_while_parked_does_not_run_after_driving_off(self):
    armed = self.repairs.arm(self.number(sr.OWNERSHIP))
    self.flags["IsOffroad"] = False
    with self.assertRaises(PermissionError):
      self.repairs.confirm(armed["token"])
    self.start.assert_not_called()

  def test_each_repair_starts_its_job(self):
    self.flags["UpdateAvailable"] = True
    for action in (sr.OWNERSHIP, sr.DISCARD, sr.REBUILD):
      with self.subTest(action=action):
        self.start.reset_mock()
        _, done = self.run_repair(action)
        self.assertTrue(done["done"], done)
        self.start.assert_called_once_with(action, "")

  def test_restart_signals_the_updater(self):
    _, done = self.run_repair(repairs.RESTART)
    self.assertTrue(done["done"])
    self.kill.assert_called_once_with(4242, repairs.signal.SIGTERM)
    self.start.assert_not_called()

  def test_unavailable_repairs_say_why(self):
    self.flags["DisableUpdates"] = True
    self.prebuilt.return_value = True
    actions = repairs.availability(self.params)
    self.assertEqual(actions[repairs.RESTART], "Updates are turned off.")
    self.assertEqual(actions[sr.DISCARD], "No update is downloaded.")
    self.assertEqual(actions[sr.REBUILD], "This build came prebuilt.")
    self.assertEqual(actions[sr.RESET], "Ask origin first.")
    self.assertIsNone(actions[sr.OWNERSHIP])
    self.assertEqual(self.repairs.arm(self.number(sr.REBUILD)), {"action": sr.REBUILD, "error": "This build came prebuilt."})
    self.busy.return_value = True
    self.assertEqual(set(repairs.availability(self.params).values()), {repairs.BUSY})

  def test_reset_goes_to_the_previewed_commit(self):
    self.job = PREVIEW
    armed, done = self.run_repair(sr.RESET)
    self.assertEqual(armed["preview"]["target"], TARGET)
    self.assertEqual((armed["preview"]["ahead"], armed["preview"]["changed"], armed["preview"]["staged"]), (2, 1, True))
    self.assertTrue(done["done"], done)
    self.start.assert_called_once_with(sr.RESET, TARGET)

  def test_reset_needs_a_recent_preview(self):
    for job in (None, {**PREVIEW, "state": sr.FAILED}, {**PREVIEW, "finished": NOW - repairs.PREVIEW_SECONDS - 1},
                {**PREVIEW, "result": {**RESULT, "target": "not a commit"}}):
      self.job = job
      with self.subTest(job=job):
        self.assertEqual(self.repairs.arm(self.number(sr.RESET)), {"action": sr.RESET, "error": "Ask origin first."})
    self.start.assert_not_called()

  def test_reset_refuses_when_origin_moved_after_arming(self):
    self.job = PREVIEW
    armed = self.repairs.arm(self.number(sr.RESET))
    self.job = {**PREVIEW, "result": {**RESULT, "target": "1" * 40}}
    self.assertEqual(self.repairs.confirm(armed["token"])["error"], "Origin's commit changed. Ask origin again.")
    self.start.assert_not_called()

  def test_tokens_are_single_use_and_expire(self):
    armed = self.repairs.arm(self.number(sr.OWNERSHIP))
    with self.assertRaises(ValueError):
      self.repairs.confirm(armed["token"] ^ 1)
    with self.assertRaises(ValueError):
      self.repairs.confirm(armed["token"])  # the wrong token cleared it
    with patch.object(repairs.time, "monotonic", return_value=100):
      armed = self.repairs.arm(self.number(sr.OWNERSHIP))
    with patch.object(repairs.time, "monotonic", return_value=100 + repairs.ARM_SECONDS):
      self.assertTrue("expired" in self.repairs.confirm(armed["token"])["error"])
    self.start.assert_not_called()
    with self.assertRaises(ValueError):
      self.repairs.arm(len(repairs.ACTIONS) + 1)

  def test_snapshot_passes_only_known_fields(self):
    self.job = {**PREVIEW, "result": {**RESULT, "secret": "x", "ahead": -1, "url": "u" * 500}, "extra": 1}
    view = repairs.snapshot(self.params)
    self.assertEqual(view["revision"], 1)
    self.assertNotIn("extra", view["job"])
    self.assertNotIn("secret", view["job"]["result"])
    self.assertNotIn("ahead", view["job"]["result"])
    self.assertEqual(len(view["job"]["result"]["url"]), repairs.TEXT_LIMIT)
    self.assertIsNone(view["actions"][sr.RESET])

  def test_commands_need_an_authorized_session(self):
    document = Mock(side_effect=lambda value: value)
    self.assertEqual(self.repairs.command(repairs.REPAIRS, 0, document)["revision"], 1)
    self.assertEqual(self.repairs.command(repairs.REPAIR_PREVIEW, 0, document), b"")
    self.start.assert_called_once_with(sr.PREVIEW)
    self.authorized.return_value = False
    with self.assertRaises(PermissionError):
      self.repairs.command(repairs.REPAIRS, 0, document)


if __name__ == "__main__":
  unittest.main()
