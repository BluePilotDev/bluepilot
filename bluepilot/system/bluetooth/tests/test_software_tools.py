import json
import unittest
from contextlib import nullcontext
from unittest.mock import Mock, call, patch

from bluepilot.system.bluetooth import software_tools as sw


class TestSoftwareTools(unittest.TestCase):
  def setUp(self):
    self.values: dict = {"GitBranch": "bp-dev", "GitCommit": "1000000", "UpdaterAvailableBranches": "bp-dev,next,../invalid,bad name",
                   "UpdaterTargetBranch": "bp-dev", "UpdaterNewDescription": "8 / bp-dev / 123abcd / Dec 19",
                   "UpdateAvailable": True, "IsOffroad": True, "ShowAdvancedControls": True, "UpdaterState": "idle"}
    self.params = Mock()
    self.params.get.side_effect = self.values.get
    self.params.get_bool.side_effect = lambda key: bool(self.values.get(key))
    self.model = "tizi"
    self.authorized = Mock(return_value=True)
    self.enterContext(patch.object(sw.pairing, "pairing_lock", return_value=nullcontext()))
    self.enterContext(patch.object(sw.pairing, "parked", return_value=True))
    self.enterContext(patch.object(sw.pairing, "count_settings_write"))
    self.enterContext(patch.object(sw.software_repair, "busy", return_value=False))
    self.enterContext(patch.object(sw.setup, "read", side_effect=lambda p: "20.6" if str(p) == "/VERSION" else "comma " + self.model))
    self.enterContext(patch.object(sw.update_notes, "read_agnos_version", return_value="20.7"))
    self.enterContext(patch.object(sw.software, "updater_pid", return_value=42))
    self.enterContext(patch.object(sw.software, "_read_request", return_value=None))
    self.update = self.enterContext(patch.object(sw.software, "request_update"))
    self.key = self.enterContext(patch.object(sw.github_key, "read_state", return_value=sw.github_key.KeyState(on_device=True)))
    self.clock = self.enterContext(patch.object(sw.time, "monotonic", return_value=10))
    self.worker = self.enterContext(patch.object(sw, "_work"))
    self.enterContext(patch.object(sw, "_job", None))
    self.tools = sw.Tools(self.params, self.authorized, "paired")

  def review(self, action):
    return self.tools.command(sw.ARM, sw.ACTIONS.index(action))

  def test_snapshot_and_display_text(self):
    self.values.update(UpdaterNewReleaseNotes="<p>News</p><li>Display</li>", BPUpdaterStatus={"error": {"text": "token=hidden"}},
                       BPUpdaterHistory=[{"kind": sw.updater.FOUND, "t": 1800000000, "detail": "password=hidden", "title": "found"}])
    status = self.tools.command(sw.TOOLS, 0)
    self.assertEqual(status["notes"], "News\n* Display")
    self.assertNotIn("hidden", json.dumps(status))
    self.assertEqual(status["branches"], ["bp-dev", "next"])
    self.assertTrue(status["state"]["backupFirst"])
    self.assertEqual(status["state"]["candidate"], "123abcd")
    self.assertEqual(len(status["events"]), 1)

  def test_branch_index_bound_to_listing_and_hardware(self):
    with self.assertRaises(ValueError):
      self.tools.command(sw.ARM, sw.BRANCH_BASE)
    self.tools.command(sw.TOOLS, 0)
    choice = self.tools.command(sw.ARM, sw.BRANCH_BASE + 1)
    self.assertEqual(choice["branch"], "next")
    self.values["UpdaterAvailableBranches"] = "next,bp-dev"
    self.assertTrue(self.tools.command(sw.CONFIRM, choice["token"])["accepted"])
    self.params.put.assert_called_once_with("UpdaterTargetBranch", "next", block=True)
    self.update.assert_called_once_with(self.params, 0, "paired")
    self.model = "mici"
    self.values["IsTestedBranch"] = True
    self.assertFalse(self.tools.command(sw.TOOLS, 0)["branches"])

  def test_branch_removed_and_check_failure(self):
    self.tools.command(sw.TOOLS, 0)
    plan = self.tools.command(sw.ARM, sw.BRANCH_BASE + 1)
    self.values["UpdaterAvailableBranches"] = "bp-dev"
    self.assertRegex(self.tools.command(sw.CONFIRM, plan["token"])["error"], "Software changed")
    self.params.put.assert_not_called()
    self.values["UpdaterAvailableBranches"] = "bp-dev,next"
    plan = self.tools.command(sw.ARM, sw.BRANCH_BASE + 1)
    self.update.side_effect = PermissionError()
    self.assertRegex(self.tools.command(sw.CONFIRM, plan["token"])["error"], "Could not start")
    self.assertEqual(self.params.put.call_args, call("UpdaterTargetBranch", "bp-dev", block=True))

  def test_install_rechecks_key_after_backup(self):
    plan = self.review("install")
    self.worker.side_effect = lambda *_: setattr(self.key, "return_value", sw.github_key.KeyState(on_device=True, backed_up=True, backup_current=True))
    self.assertTrue(self.tools.command(sw.CONFIRM, plan["token"])["accepted"])
    self.assertEqual(self.worker.call_args.args[0], "backup")
    self.params.put_bool.assert_called_once_with("DoReboot", True, block=True)

  def test_failed_or_unverified_backup_stops_both_reboot_paths(self):
    for action in ("install", "automatic"):
      for failure in (OSError(), None):
        self.worker.side_effect = failure
        self.assertRegex(self.tools.command(sw.CONFIRM, self.review(action)["token"])["error"], "backup failed|conditions changed")
    self.params.put_bool.assert_not_called()

  def test_stale_build_and_busy_updater_refused(self):
    plan = self.review("install")
    self.values["UpdaterNewDescription"] = "8 / bp-dev / 0000000 / Dec 19"
    self.assertRegex(self.tools.command(sw.CONFIRM, plan["token"])["error"], "Software changed")
    self.values["UpdaterState"] = "fetching"
    for action in sw.ACTIONS[:-1]:
      self.assertRegex(self.review(action)["error"], "updater to finish")
    self.params.put_bool.assert_not_called()
    self.worker.assert_not_called()

  def test_one_use_expiry_and_parked_guard(self):
    plan = self.review("uninstall")
    self.clock.return_value += sw.ARM_SECONDS
    self.assertRegex(self.tools.command(sw.CONFIRM, plan["token"])["error"], "Confirmation expired")
    plan = self.review("uninstall")
    self.values["IsOffroad"] = False
    with self.assertRaises(PermissionError):
      self.tools.command(sw.CONFIRM, plan["token"])
    self.values["IsOffroad"] = True
    self.assertRegex(self.tools.command(sw.CONFIRM, plan["token"])["error"], "Confirmation expired")
    self.authorized.return_value = False
    with self.assertRaises(PermissionError):
      self.review("backup")
    self.params.put_bool.assert_not_called()

  def test_automatic_is_positive_and_requires_advanced(self):
    self.values.update(ShowAdvancedControls=False, UpdateAvailable=False)
    self.assertRegex(self.review("automatic")["error"], "Advanced Controls")
    self.values["ShowAdvancedControls"] = True
    self.tools.command(sw.CONFIRM, self.review("automatic")["token"])
    self.assertEqual(self.params.put_bool.call_args_list, [call("DisableUpdates", True, block=True), call("DoReboot", True, block=True)])

  def test_wrong_branch_blocks_both_paths_that_can_install(self):
    self.values["UpdaterTargetBranch"] = "next"
    for action in ("install", "automatic"):
      self.assertRegex(self.review(action)["error"], "another branch")
    self.params.put_bool.assert_not_called()

  def test_jobs_are_fixed_and_single_flight(self):
    with patch.object(sw.WORKER, "submit") as submit:
      submit.return_value.done.return_value = False
      self.assertRegex(self.review("restore")["error"], "No backup")
      plan = self.review("utility")
      self.assertTrue(self.tools.command(sw.CONFIRM, plan["token"])["accepted"])
      self.assertEqual(submit.call_args.args[1], "utility")
      self.assertRegex(self.review("test")["error"], "current software operation")
      self.assertTrue(self.tools.command(sw.TOOLS, 0)["busy"])
      self.assertRegex(self.tools.command(sw.CONFIRM, plan["token"])["error"], "Confirmation expired")
      submit.assert_called_once()


class TestSoftwareWorker(unittest.TestCase):
  def test_utilities_drop_privileges_and_never_accept_a_path_or_run_as_root(self):
    with (patch.object(sw.os, "geteuid", return_value=0), patch.object(sw.submodules, "_as_owner", return_value={}) as owner,
          patch.object(sw.subprocess, "run") as run):
      with self.assertRaises(PermissionError):
        sw._work("utility", lambda: True)
      owner.return_value = {"user": 1000, "group": 1000}
      for action, allowed in (("unknown", True), ("backup", False)):
        with self.assertRaises(PermissionError):
          sw._work(action, lambda allowed=allowed: allowed)
      run.assert_not_called()
      self.assertEqual(sw._work("utility", lambda: True), "Comma Utility saved on the comma.")
      self.assertEqual(run.call_args.kwargs["user"], 1000)
      self.assertEqual(run.call_args.args[0][1:], ["-m", "bluepilot.system.software_job", "utility"])
