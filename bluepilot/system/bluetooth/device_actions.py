"""Restart, reboot, cleanup, calibration reset, power save and process control for a paired comma, refused unless it
is parked and offroad.

Each action takes two commands: arm returns a short-lived token for the phone's confirmation dialog, and confirm
runs it. Both check that the comma is parked and offroad, so an action armed while parked cannot run after the car
starts. New actions go at the end of ACTIONS: the phone sends each one's position.

restart_process, stop_process and start_process act on one manager process. Their arm number is the action's plus
(index + 1) << 8, where index points into the "restartable" list of the last health snapshot; the armed reply names the
process. Manager does the work (bluepilot/system/manager/companion_restart.py) and checks again that it is offroad.
start_process starts a process the phone stopped, or one that exited (a restart, which also reaps it).

power_save_off holds the parked comma out of power save until the next drive; power_save_on lets it go back
(bluepilot/system/hardware/companion_power.py).
"""
import os
import secrets
import subprocess
import time

from bluepilot.system.bluetooth import pairing, setup
from bluepilot.system.bluetooth.log_sources import crash_files
from bluepilot.system.hardware import companion_power
from bluepilot.system.manager import companion_restart

ACTIONS = ("restart_openpilot", "restart_ui", "reboot", "clear_crashes", "restart_process", "reset_calibration",
           "power_save_off", "power_save_on", "stop_process", "start_process", "clear_places")
PROCESS_ACTIONS = frozenset(("restart_process", "stop_process", "start_process"))
PROCESS_ACTION = ACTIONS.index("restart_process") + 1
RESTART_REQUEST = "BPCompanionRestartProcess"
OPENPILOT_UNIT = "comma.service"
ARM_SECONDS = 20
PARK_FIRST = "Park the comma and wait for it to go offroad."
UI_REASON = "The manager does not restart one process. Restart openpilot to restart the UI."
PROCESS_REASON = "This BluePilot cannot restart one process. Restart openpilot instead."
STOP_REASON = "This BluePilot cannot stop one process. Update it on the comma."
POWER_REASON = "This BluePilot cannot hold the comma out of power save. Update it on the comma."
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
  power = companion_power.supported(params)
  held = power and companion_power.manual_hold(params)
  stop = restart_supported(params) and companion_restart.stop_supported(params)
  return {
    "restart_openpilot": None if _unit_loaded(OPENPILOT_UNIT) else "openpilot does not run as a service on this device.",
    "restart_ui": None if restart_supported(params) else UI_REASON,
    "reboot": None,
    "clear_crashes": None if crash_files() else "There are no crash logs.",
    "restart_process": None if restart_supported(params) else PROCESS_REASON,
    "reset_calibration": None,
    "power_save_off": POWER_REASON if not power else "The comma is already held at full power." if held else None,
    "power_save_on": POWER_REASON if not power else None if held else "Power save is already automatic.",
    "stop_process": None if stop else STOP_REASON,
    "start_process": None if stop else STOP_REASON,
    "clear_places": "Turn off Drive place names on the comma first." if setup.drive_places_enabled() else None,
  }


def process_reason(params, action, name):
  """Why this process action cannot run on this process now, or None."""
  stopped = name in companion_restart.stopped(params)
  if action == "stop_process":
    if name in companion_restart.PROTECTED:
      return f"{name} keeps the comma reachable. Restart it instead."
    return f"{name} is already stopped." if stopped else None
  if action == "restart_process" and stopped:
    return f"{name} is stopped. Start it instead."
  return None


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
    if not 1 <= number <= len(ACTIONS) or (ACTIONS[number - 1] in PROCESS_ACTIONS) != (index >= 0):
      raise ValueError("Unknown device action")
    action = ACTIONS[number - 1]
    if action in PROCESS_ACTIONS:
      names = list(self.processes())
      if index >= len(names):
        raise ValueError("Read the device health again")
      process = names[index]
    reason = availability(self.params)[action] or (process_reason(self.params, action, process) if process else None)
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
    reason = availability(self.params)[action] or (process_reason(self.params, action, process) if process else None)
    if reason is not None:
      return {"action": action, "error": reason, **({"process": process} if process else {})}
    try:
      detail = self._run(action, process)
    except (OSError, ValueError):
      if action != "clear_places":
        raise
      return {"action": action, "error": "Could not clear all names. Leave lookups off and try again."}
    return {"action": action, "done": True, "detail": detail, **({"process": process} if process else {})}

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
    if action == "stop_process":
      companion_restart.set_stopped(self.params, [*companion_restart.stopped(self.params), process])
      return f"{process} stops within a few seconds and stays stopped until you start it or the car starts."
    if action == "start_process":
      stopped = companion_restart.stopped(self.params)
      if process in stopped:
        companion_restart.set_stopped(self.params, [name for name in stopped if name != process])
      else:
        self.params.put(RESTART_REQUEST, process)  # one that exited: manager reaps it and starts it again
      return f"{process} starts within a few seconds."
    if action == "power_save_off":
      self.params.put_bool(companion_power.FULL_POWER, True)
      return "The comma stays at full power until the next drive or a reboot."
    if action == "power_save_on":
      self.params.remove(companion_power.FULL_POWER)
      return "Power save is automatic again: the comma enters it while the car is off and its screen is dark."
    if action == "reboot":
      self.params.put_bool("DoReboot", True)
      return "The comma is rebooting."
    if action == "clear_places":
      from bluepilot.backend.route_places import clear_labels
      count = clear_labels()
      return f"Cleared place names for {count} drives. Reconnect to refresh the drive list."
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
