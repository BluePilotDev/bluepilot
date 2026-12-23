"""Restarts and stops manager processes that the paired Companion asked for, only while the comma is offroad.

Restart: the Companion's Bluetooth service writes the process name to REQUEST and manager reads it on its next loop.
Upstream manager never starts a process again once it has exited, so a crashed process stays down until openpilot
restarts; this stops it (reaping one that already died) and leaves the start to the ensure_running call that follows.

Stop: the service keeps the names in STOPPED and manager passes them to ensure_running as not_run, which stops them
and leaves them down until the phone starts them again. STOPPED clears when the car starts and when manager starts, and
manager ignores it once the car has started, so nothing the phone stopped stays down for a drive. PROTECTED cannot be
stopped: without pandad the car never reads as started, so nothing would clear the stop; without hardwared manager stops
kicking the AGNOS power watchdog; bp_bluetooth is the phone's own way back to the comma.
"""
from openpilot.common.params import UnknownKeyName
from openpilot.common.swaglog import cloudlog
from openpilot.system.manager.process import DaemonProcess

REQUEST = "BPCompanionRestartProcess"
STOPPED = "BPCompanionStoppedProcesses"
PROTECTED = frozenset(("pandad", "hardwared", "bp_bluetooth"))


def handle_request(params, processes, started: bool) -> str | None:
  """Stops the requested process so ensure_running starts it again. Returns the name it stopped."""
  try:
    name = params.get(REQUEST)
  except Exception:  # an older params_keys.h without the key
    return None
  if not name:
    return None
  params.remove(REQUEST)
  process = processes.get(name) if isinstance(name, str) else None
  if started:
    cloudlog.warning(f"Companion restart of {name} refused: onroad")
    return None
  if process is None or isinstance(process, DaemonProcess) or process.proc is None:
    cloudlog.warning(f"Companion restart of {name} refused: not a running manager process")
    return None
  cloudlog.warning(f"Companion restarts {name}")
  process.stop(block=True)
  return name


def stop_supported(params) -> bool:
  """Whether this build declares STOPPED (an older params_keys.h raises UnknownKeyName)."""
  try:
    params.get(STOPPED)
  except UnknownKeyName:
    return False
  return True


def stopped(params) -> list[str]:
  """The names the phone stopped, as it wrote them."""
  try:
    value = params.get(STOPPED)
  except UnknownKeyName:
    return []
  return [name for name in value.split(",") if name] if isinstance(value, str) else []


def set_stopped(params, names) -> None:
  names = sorted(set(names))
  if names:
    params.put(STOPPED, ",".join(names))
  else:
    params.remove(STOPPED)


def held_stopped(params, processes, started: bool) -> list[str]:
  """The processes manager keeps down for the phone: none once the car has started, and only manager's own processes."""
  if started:
    return []
  return [name for name in stopped(params)
          if name in processes and name not in PROTECTED and not isinstance(processes[name], DaemonProcess)]
