"""Restarts one manager process that the paired Companion asked for, only while the comma is offroad.

The Companion's Bluetooth service writes the process name to REQUEST and manager reads it on its next loop. Upstream
manager never starts a process again once it has exited, so a crashed process stays down until openpilot restarts;
this stops it (reaping one that already died) and leaves the start to the ensure_running call that follows.
"""
from openpilot.common.swaglog import cloudlog
from openpilot.system.manager.process import DaemonProcess

REQUEST = "BPCompanionRestartProcess"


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
