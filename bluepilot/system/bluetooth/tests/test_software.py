import datetime
import math
from pathlib import Path
import signal
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from bluepilot.system.bluetooth import software
from bluepilot.system.updated import status as updater


class TestCompanionSoftware(unittest.TestCase):
  def setUp(self):
    self.values = {"IsOffroad": True, "UpdaterState": "idle", "UpdaterFetchAvailable": True}
    self.params = Mock()
    self.params.get.side_effect = self.values.get
    self.params.get_bool.side_effect = lambda key: bool(self.values.get(key))
    self.status = updater.Status(pid=321)
    self.enterContext(patch.object(updater, "read_status", return_value=self.status))
    self.pid = self.enterContext(patch.object(software, "updater_pid", return_value=321))
    self.parked = self.enterContext(patch.object(software.pairing, "parked", return_value=True))
    self.kill = self.enterContext(patch.object(software.os, "kill"))
    self.clock = self.enterContext(patch.object(software.time, "monotonic", return_value=30))
    state = Path(self.enterContext(TemporaryDirectory()))
    boot_id = state / "boot"
    boot_id.write_text("test-boot")
    self.enterContext(patch.multiple(software.setup, STATE=state, BOOT_ID=boot_id))

  def test_check_and_download_use_only_the_parked_updater(self):
    software.request_update(self.params, 0, "test-bond")
    self.kill.assert_called_once_with(321, signal.SIGUSR1)
    self.kill.reset_mock()
    self.clock.return_value += software.REQUEST_COOLDOWN
    software.request_update(self.params, 1, "test-bond")
    self.kill.assert_called_once_with(321, signal.SIGHUP)

  def test_receipt_is_scoped_to_the_current_boot_and_bond(self):
    with patch.object(updater, "wall_time", return_value=1_770_000_000):
      software.request_update(self.params, 0, "test-bond")
    for service in ("test-bond", "other-bond"):
      with self.subTest(service=service), self.assertRaises(PermissionError):
        software.request_update(self.params, 1, service)
    self.kill.assert_called_once()
    self.assertIsNone(software.snapshot(self.params)["request"])
    self.assertIsNone(software.snapshot(self.params, "other-bond")["request"])
    before = software.snapshot(self.params, "test-bond")
    self.assertEqual(before["request"], {"action": "check", "at": 1_770_000_000, "waiting": True})
    self.assertEqual(before["actions"], {"check": False, "download": False})
    self.clock.return_value += software.REQUEST_COOLDOWN
    after = software.snapshot(self.params, "test-bond")
    self.assertEqual(after["actions"], {"check": True, "download": True})
    self.assertEqual(after["request"], {**before["request"], "waiting": False})
    software.setup.BOOT_ID.write_text("next-boot")
    self.assertIsNone(software.snapshot(self.params, "test-bond")["request"])

  def test_failed_signal_never_produces_a_receipt(self):
    self.kill.side_effect = ProcessLookupError
    with self.assertRaises(ProcessLookupError):
      software.request_update(self.params, 0, "test-bond")
    self.assertIsNone(software.snapshot(self.params, "test-bond")["request"])

  def test_rejects_onroad_busy_disabled_staged_and_wrong_process(self):
    self.parked.return_value = False
    with self.assertRaises(PermissionError):
      software.request_update(self.params, 0, "test-bond")
    self.parked.return_value = True
    for param, value, action in (
      ("UpdaterState", "checking...", 0), ("DisableUpdates", True, 0), ("UpdateAvailable", True, 1),
      ("IsOffroad", False, 0), ("UpdaterFetchAvailable", False, 1),
    ):
      with self.subTest(param=param), patch.dict(self.values, {param: value}), self.assertRaises(PermissionError):
        software.request_update(self.params, action, "test-bond")
    self.pid.return_value = None
    with self.assertRaises(PermissionError):
      software.request_update(self.params, 0, "test-bond")
    self.kill.assert_not_called()

  def test_software_snapshot_bounds_progress_and_redacts_history_content(self):
    self.status.phase = updater.DOWNLOADING
    self.status.percent = 23
    self.status.rate = math.inf
    self.values.update({"GitBranch": "bp-dev", "LastUpdateTime": datetime.datetime(2026, 1, 1)})
    event = updater.Event(1_770_000_000, updater.FAILURE, "Sensitive text", "private origin")
    with patch.object(updater, "read_history", return_value=[event]), patch.object(software.setup, "read", return_value="8.0"):
      value = software.snapshot(self.params)
    self.assertEqual(value["installed"]["branch"], "bp-dev")
    self.assertEqual(value["lastCheck"], "2026-01-01T00:00:00+00:00")
    self.assertEqual(value["history"], [{"time": 1_770_000_000, "label": "Update attempt failed"}])
    self.assertEqual(value["percent"], 23)
    self.assertIsNone(value["rate"])
    self.assertEqual(value["actions"], {"check": False, "download": False})

  def test_offline_is_not_reported_as_a_failure(self):
    self.params.get.side_effect = {**self.values, "UpdateFailedCount": 9}.get
    with patch.object(updater, "read_history", return_value=[]), patch.object(software.setup, "read", return_value=""):
      self.assertEqual((software.snapshot(self.params)["failures"], software.snapshot(self.params)["offline"]), (9, False))
      self.status.check = {"result": updater.OFFLINE}
      value = software.snapshot(self.params)
    self.assertEqual((value["failures"], value["offline"], value["relation"]), (0, True, None))
