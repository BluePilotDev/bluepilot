from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

from openpilot.common.params import UnknownKeyName

from bluepilot.system.bluetooth import device_actions, log_sources
from bluepilot.system.hardware import companion_power
from bluepilot.system.manager import companion_restart


class FakeParams:
  """Params with a dict behind it, for the actions that keep state."""
  def __init__(self, values=None):
    self.values = {"IsOffroad": True, **(values or {})}

  def get(self, key):
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.values.get(key))

  def put(self, key, value):
    self.values[key] = value

  def put_bool(self, key, value):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


class TestDeviceActions(unittest.TestCase):
  def setUp(self):
    self.crashes = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(log_sources, "_crash_root", return_value=self.crashes))
    self.parked = self.enterContext(patch.object(device_actions.pairing, "parked", return_value=True))
    self.offroad = True
    self.params = Mock()
    self.params.get_bool.side_effect = lambda key: self.offroad if key == "IsOffroad" else False
    self.authorized = Mock(return_value=True)
    self.run = self.enterContext(patch.object(device_actions.subprocess, "run",
                                              return_value=subprocess.CompletedProcess([], 0, "loaded\n")))
    self.actions = device_actions.Actions(self.params, self.authorized)

  def number(self, action):
    return device_actions.ACTIONS.index(action) + 1

  def test_clear_places_checks_consent_again_at_confirmation(self):
    self.assertEqual(self.number("clear_places"), 11)
    with (patch.object(device_actions.setup, "drive_places_enabled", return_value=False) as enabled,
          patch("bluepilot.backend.route_places.clear_labels", return_value=3) as clear):
      first = self.actions.arm(11)
      enabled.return_value = True
      self.assertIn("error", self.actions.confirm(first["token"]))
      self.assertIn("error", self.actions.arm(11))
      clear.assert_not_called()
      enabled.return_value = False
      self.assertTrue(self.actions.confirm(self.actions.arm(11)["token"])["done"])
      clear.assert_called_once()

  def test_actions_are_refused_while_onroad(self):
    for parked, offroad in ((False, True), (True, False), (False, False)):
      self.parked.return_value, self.offroad = parked, offroad
      with self.subTest(parked=parked, offroad=offroad):
        self.assertEqual(set(device_actions.availability(self.params).values()), {device_actions.PARK_FIRST})
        for action in device_actions.ACTIONS:
          with self.assertRaises(PermissionError):
            self.actions.arm(self.number(action))
    self.params.put_bool.assert_not_called()

  def test_an_armed_action_does_not_run_after_the_car_starts(self):
    armed = self.actions.arm(self.number("reboot"))
    self.offroad = False
    with self.assertRaises(PermissionError):
      self.actions.confirm(armed["token"])
    self.offroad = True
    with self.assertRaises(ValueError):
      self.actions.confirm(armed["token"])
    self.params.put_bool.assert_not_called()

  def test_confirmation_needs_the_armed_token_once(self):
    armed = self.actions.arm(self.number("reboot"))
    with self.assertRaises(ValueError):
      self.actions.confirm(armed["token"] ^ 1)
    armed = self.actions.arm(self.number("reboot"))
    self.assertTrue(self.actions.confirm(armed["token"])["done"])
    self.params.put_bool.assert_called_once_with("DoReboot", True)
    with self.assertRaises(ValueError):
      self.actions.confirm(armed["token"])

  def test_an_expired_confirmation_does_nothing(self):
    with patch.object(device_actions.time, "monotonic", return_value=100):
      armed = self.actions.arm(self.number("reboot"))
    with patch.object(device_actions.time, "monotonic", return_value=100 + device_actions.ARM_SECONDS):
      self.assertIn("error", self.actions.confirm(armed["token"]))
    self.params.put_bool.assert_not_called()

  def test_restart_openpilot_runs_outside_the_companion_service(self):
    armed = self.actions.arm(self.number("restart_openpilot"))
    self.actions.confirm(armed["token"])
    command = self.run.call_args.args[0]
    self.assertEqual(command[:4], ["systemd-run", "--quiet", "--collect", "--on-active=2"])
    self.assertEqual(command[-3:], ["systemctl", "restart", device_actions.OPENPILOT_UNIT])
    self.run.return_value = subprocess.CompletedProcess([], 0, "not-found\n")
    self.assertIn("error", self.actions.arm(self.number("restart_openpilot")))

  def test_restarting_the_ui_asks_manager(self):
    armed = self.actions.arm(self.number("restart_ui"))
    self.assertTrue(self.actions.confirm(armed["token"])["done"])
    self.params.put.assert_called_once_with(device_actions.RESTART_REQUEST, "ui")

  def test_restarting_one_process_names_it_when_armed(self):
    self.actions.processes = lambda: ["pandad", "ui"]
    with self.assertRaises(ValueError):
      self.actions.arm(device_actions.PROCESS_ACTION)  # no process index
    with self.assertRaises(ValueError):
      self.actions.arm(self.number("reboot") | 1 << 8)  # an index on another action
    with self.assertRaises(ValueError):
      self.actions.arm(device_actions.PROCESS_ACTION | 3 << 8)  # past the list
    armed = self.actions.arm(device_actions.PROCESS_ACTION | 1 << 8)
    self.assertEqual(armed["process"], "pandad")
    result = self.actions.confirm(armed["token"])
    self.assertEqual((result["done"], result["process"]), (True, "pandad"))
    self.params.put.assert_called_once_with(device_actions.RESTART_REQUEST, "pandad")

  def test_without_the_manager_hook_process_restarts_are_unavailable(self):
    self.params.get.side_effect = UnknownKeyName("unknown param")
    self.assertEqual(self.actions.arm(self.number("restart_ui")), {"action": "restart_ui", "error": device_actions.UI_REASON})
    self.actions.processes = lambda: ["ui"]
    self.assertEqual(self.actions.arm(device_actions.PROCESS_ACTION | 1 << 8)["error"], device_actions.PROCESS_REASON)

  def run_action(self, actions, action, process=None):
    number = self.number(action) | ((actions.processes().index(process) + 1) << 8 if process else 0)
    armed = actions.arm(number)
    return armed if "error" in armed else actions.confirm(armed["token"])

  def test_power_save_is_held_off_until_let_go(self):
    self.enterContext(patch.object(companion_power.route_power, "active", return_value=False))
    params = FakeParams()
    actions = device_actions.Actions(params, self.authorized)
    self.assertEqual(device_actions.availability(params)["power_save_on"], "Power save is already automatic.")
    self.assertTrue(self.run_action(actions, "power_save_off")["done"])
    self.assertTrue(companion_power.held(params))
    self.assertIn("error", self.run_action(actions, "power_save_off"))
    self.assertTrue(self.run_action(actions, "power_save_on")["done"])
    self.assertFalse(companion_power.held(params))

  def test_stopping_and_starting_a_process(self):
    params = FakeParams()
    actions = device_actions.Actions(params, self.authorized, lambda: ["hardwared", "pandad", "ui"])
    for protected in ("hardwared", "pandad"):
      self.assertIn("keeps the comma reachable", self.run_action(actions, "stop_process", protected)["error"])
    self.assertTrue(self.run_action(actions, "stop_process", "ui")["done"])
    self.assertEqual(companion_restart.stopped(params), ["ui"])
    self.assertEqual(self.run_action(actions, "stop_process", "ui")["error"], "ui is already stopped.")
    self.assertEqual(self.run_action(actions, "restart_process", "ui")["error"], "ui is stopped. Start it instead.")
    self.assertTrue(self.run_action(actions, "start_process", "ui")["done"])
    self.assertEqual(companion_restart.stopped(params), [])
    self.assertNotIn(companion_restart.STOPPED, params.values)

  def test_starting_a_process_that_exited_restarts_it(self):
    params = FakeParams()
    actions = device_actions.Actions(params, self.authorized, lambda: ["ui"])
    self.assertTrue(self.run_action(actions, "start_process", "ui")["done"])
    self.assertEqual(params.values[device_actions.RESTART_REQUEST], "ui")

  def test_without_the_new_keys_power_and_stop_are_unavailable(self):
    self.params.get.side_effect = UnknownKeyName("unknown param")
    reasons = device_actions.availability(self.params)
    self.assertEqual((reasons["power_save_off"], reasons["power_save_on"]), (device_actions.POWER_REASON, device_actions.POWER_REASON))
    self.assertEqual((reasons["stop_process"], reasons["start_process"]), (device_actions.STOP_REASON, device_actions.STOP_REASON))

  def test_clearing_crash_logs_removes_only_regular_files(self):
    self.assertIn("error", self.actions.arm(self.number("clear_crashes")))
    (self.crashes / "error.log").write_text("Traceback\n")
    (self.crashes / "keep").mkdir()
    outside = Path(self.enterContext(tempfile.TemporaryDirectory())) / "outside.log"
    outside.write_text("not ours\n")
    (self.crashes / "link.log").symlink_to(outside)
    armed = self.actions.arm(self.number("clear_crashes"))
    self.assertEqual(self.actions.confirm(armed["token"])["detail"], "Removed 1 crash log.")
    self.assertTrue(outside.exists())
    self.assertEqual(sorted(path.name for path in self.crashes.iterdir()), ["keep", "link.log"])

  def test_resetting_calibration_clears_what_the_device_screen_clears(self):
    armed = self.actions.arm(self.number("reset_calibration"))
    self.params.remove.assert_not_called()
    self.assertTrue(self.actions.confirm(armed["token"])["done"])
    self.assertEqual([call.args[0] for call in self.params.remove.call_args_list],
                     ["CalibrationParams", "LiveTorqueParameters", "LiveParametersV2", "LiveDelay"])
    self.params.put_bool.assert_called_once_with("OnroadCycleRequested", True)

  def test_a_revoked_session_cannot_arm_or_confirm(self):
    armed = self.actions.arm(self.number("reboot"))
    self.authorized.return_value = False
    with self.assertRaises(PermissionError):
      self.actions.confirm(armed["token"])
    with self.assertRaises(PermissionError):
      self.actions.arm(self.number("reboot"))


if __name__ == "__main__":
  unittest.main()
