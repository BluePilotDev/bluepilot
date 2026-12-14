"""Restart, reboot, cleanup and calibration reset for a paired comma, refused unless it is parked and offroad.

Each action takes two commands: arm returns a short-lived token for the phone's confirmation dialog, and confirm
runs it. Both check that the comma is parked and offroad, so an action armed while parked cannot run after the car
starts.

restart_process restarts one manager process. Its arm number is PROCESS_ACTION plus (index + 1) << 8, where index
points into the "restartable" list of the last health snapshot; the armed reply names the process it will restart.
Manager does the restart (bluepilot/system/manager/companion_restart.py) and checks again that it is offroad.
"""
import os
import secrets
import subprocess
import time

from bluepilot.system.bluetooth import pairing
from bluepilot.system.bluetooth.log_sources import crash_files

ACTIONS = ("restart_openpilot", "restart_ui", "reboot", "clear_crashes", "restart_process", "reset_calibration")
PROCESS_ACTION = ACTIONS.index("restart_process") + 1
RESTART_REQUEST = "BPCompanionRestartProcess"
OPENPILOT_UNIT = "comma.service"
ARM_SECONDS = 20
PARK_FIRST = "Park the comma and wait for it to go offroad."
UI_REASON = "The manager does not restart one process. Restart openpilot to restart the UI."
PROCESS_REASON = "This BluePilot cannot restart one process. Restart openpilot instead."
# What the comma's own Device screen clears to reset calibration (selfdrive/ui/layouts/settings/device.py)
CALIBRATION_PARAMS = ("CalibrationParams", "LiveTorqueParameters", "LiveParametersV2", "LiveDelay")


def parked(params):
  return pairing.parked() and bool(params.get_bool("IsOffroad"))


def _unit_loaded(unit):
  try:
    result = subprocess.run(["systemctl", "show", "-p", "LoadState", "--value", unit], capture_output=True, text=True,
                            timeout=2, check=False)
  except (OSError, subprocess.SubprocessError):
    return False
  return result.stdout.strip() == "loaded"


def restart_supported(params):
  try:
    params.get(RESTART_REQUEST)
  except Exception:  # an older params_keys.h without the key
    return False
  return True


def availability(params):
  """{action: reason or None}. A reason means the action is unavailable now."""
  if not parked(params):
    return dict.fromkeys(ACTIONS, PARK_FIRST)
  return {
    "restart_openpilot": None if _unit_loaded(OPENPILOT_UNIT) else "openpilot does not run as a service on this device.",
    "restart_ui": None if restart_supported(params) else UI_REASON,
    "reboot": None,
    "clear_crashes": None if crash_files() else "There are no crash logs.",
    "restart_process": None if restart_supported(params) else PROCESS_REASON,
    "reset_calibration": None,
  }


class Actions:
  def __init__(self, params, authorized, processes=tuple):
    self.params = params
    self.authorized = authorized
    self.processes = processes  # the restartable process names the phone last saw
    self.armed = None

  def _check(self):
    if not self.authorized() or not parked(self.params):
      self.armed = None
      raise PermissionError(PARK_FIRST)

  def arm(self, number):
    self._check()
    process, index = None, (number >> 8) - 1
    number &= 0xFF
    if not 1 <= number <= len(ACTIONS) or (number == PROCESS_ACTION) != (index >= 0):
      raise ValueError("Unknown device action")
    action = ACTIONS[number - 1]
    if action == "restart_process":
      names = list(self.processes())
      if index >= len(names):
        raise ValueError("Read the device health again")
      process = names[index]
    reason = availability(self.params)[action]
    if reason is not None:
      return {"action": action, "error": reason}
    token = secrets.randbelow((1 << 24) - 1) + 1
    self.armed = (token, action, time.monotonic() + ARM_SECONDS, process)
    return {"action": action, "token": token, "expiresIn": ARM_SECONDS, **({"process": process} if process else {})}

  def confirm(self, token):
    self._check()
    armed, self.armed = self.armed, None
    if armed is None or armed[0] != token:
      raise ValueError("Confirm the action again")
    _, action, until, process = armed
    if time.monotonic() >= until:
      return {"action": action, "error": "The confirmation expired. Try again."}
    if availability(self.params)[action] is not None:
      return {"action": action, "error": availability(self.params)[action]}
    return {"action": action, "done": True, "detail": self._run(action, process), **({"process": process} if process else {})}

  def _run(self, action, process=None):
    if action == "restart_openpilot":
      # A timer outside this service: restarting openpilot also stops the Companion Bluetooth service.
      subprocess.run(["systemd-run", "--quiet", "--collect", "--on-active=2", f"--unit=bluepilot-companion-restart-{secrets.token_hex(4)}",
                      "systemctl", "restart", OPENPILOT_UNIT], capture_output=True, timeout=4, check=True)
      return "openpilot restarts in 2 seconds. Bluetooth reconnects once it is back."
    if action in ("restart_ui", "restart_process"):
      name = "ui" if action == "restart_ui" else process
      self.params.put(RESTART_REQUEST, name)
      return f"{name} restarts within a few seconds."
    if action == "reboot":
      self.params.put_bool("DoReboot", True)
      return "The comma is rebooting."
    if action == "clear_crashes":
      removed = 0
      for path in crash_files():
        try:
          os.unlink(path)
          removed += 1
        except OSError:
          pass
      return f"Removed {removed} crash {'log' if removed == 1 else 'logs'}."
    if action == "reset_calibration":
      for key in CALIBRATION_PARAMS:
        self.params.remove(key)
      self.params.put_bool("OnroadCycleRequested", True)
      return "Calibration was reset. The comma calibrates again on the next drive."
    raise ValueError("Unknown device action")
