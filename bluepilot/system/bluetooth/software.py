"""Parked software status and typed updater requests for a paired Companion."""
import datetime
import json
import math
import os
from pathlib import Path
import re
import signal
import time

from bluepilot.system.bluetooth import pairing, setup
from bluepilot.system.updated import status as updater

UPDATER_TITLE = b"openpilot.system.updated.updated"
EVENT_LABELS = {
  updater.FOUND: "Update found",
  updater.DOWNLOADED: "Update prepared",
  updater.INSTALLED: "Update installed",
  updater.FAILURE: "Update attempt failed",
  updater.RECOVERED: "Updater recovered",
  updater.LOCAL: "Local build kept",
  updater.REPAIRED: "Updater repaired file ownership",
  updater.AGNOS_EVENT: "AGNOS update",
}
BRANCH = re.compile(r"[A-Za-z0-9][A-Za-z0-9._/-]{0,95}")
COMMIT = re.compile(r"[0-9a-fA-F]{7,64}")
REQUEST_COOLDOWN = 10


def updater_pid(status):
  pid = status.pid if status else None
  if type(pid) is not int or pid <= 1:
    return None
  try:
    cmdline = Path(f"/proc/{pid}/cmdline").read_bytes().rstrip(b"\0 ")
  except OSError:
    return None
  return pid if cmdline == UPDATER_TITLE else None


def _branch(value):
  return value if isinstance(value, str) and BRANCH.fullmatch(value) else ""


def _ready_commit(description):
  parts = description.split(" / ") if isinstance(description, str) else []
  commit = parts[2].strip() if len(parts) >= 3 else ""
  return commit[:12] if COMMIT.fullmatch(commit) else ""


def _number(value, minimum=0, maximum=1e15):
  return value if type(value) in (int, float) and minimum <= value <= maximum and math.isfinite(value) else None


def _working(params, status):
  return (status is not None and status.phase in updater.WORK_PHASES) or params.get("UpdaterState") not in (None, "", "idle")


def _request_path():
  return setup.STATE / "software-request.json"


def _read_request():
  try:
    request = json.loads(setup.read(_request_path()))
    boot_id = setup.read(setup.BOOT_ID)
    if (boot_id and request["boot"] == boot_id and request["action"] in ("check", "download")
        and _number(request["at"]) is not None and _number(request["monotonic"]) is not None):
      return request
  except (KeyError, TypeError, ValueError):
    pass
  return None


def _cooldown(request):
  return request is not None and 0 <= time.monotonic() - request["monotonic"] < REQUEST_COOLDOWN


def snapshot(params, service=None):
  status = updater.read_status(params)
  disabled = params.get_bool("DisableUpdates")
  running = updater_pid(status) is not None
  phase = status.phase if status and status.phase in updater.WORK_PHASES else updater.IDLE
  busy = running and _working(params, status)
  prepared = params.get_bool("UpdateAvailable")
  available = params.get_bool("UpdaterFetchAvailable")
  at = params.get("LastUpdateTime")
  last_request = _read_request()
  waiting = _cooldown(last_request)
  can_request = running and not disabled and not busy and not waiting and params.get_bool("IsOffroad")
  receipt = None
  if service is not None and last_request and last_request.get("service") == str(service):
    receipt = {"action": last_request["action"], "at": last_request["at"], "waiting": waiting}
  if isinstance(at, datetime.datetime) and at.tzinfo is None:
    at = at.replace(tzinfo=datetime.UTC)
  relation = status.check.get("result") if status else None
  offline = relation == updater.OFFLINE  # origin couldn't be reached: not a failure
  failures = 0 if offline else _number(params.get("UpdateFailedCount"), maximum=10000) or 0
  commit = params.get("GitCommit")
  return {
    "revision": 1,
    "installed": {
      "bluepilot": setup.read(setup.BASE / "BPVERSION")[:24],
      "agnos": setup.read(Path("/VERSION"))[:24],
      "branch": _branch(params.get("GitBranch")),
      "commit": commit[:12] if isinstance(commit, str) and COMMIT.fullmatch(commit) else "",
    },
    "targetBranch": _branch(params.get("UpdaterTargetBranch")),
    "candidateCommit": _ready_commit(params.get("UpdaterNewDescription")) if prepared else "",
    "running": running, "disabled": disabled, "busy": busy,
    "phase": phase, "available": available, "prepared": prepared, "failures": failures, "offline": offline,
    "lastCheck": at.isoformat() if isinstance(at, datetime.datetime) else None,
    "request": receipt,
    "relation": relation if relation in (updater.KEPT_LOCAL, updater.DIVERGED) else None,
    "percent": _number(status.percent, maximum=100) if status and busy else None,
    "doneBytes": _number(status.done_bytes) if status and busy else None,
    "rate": _number(status.rate) if status and busy else None,
    "agnosTarget": _branch(status.agnos.get("to"))[:24] if status and phase == updater.AGNOS else None,
    "actions": {"check": can_request, "download": can_request and available and not prepared},
    "history": [
      {"time": int(event.t), "label": EVENT_LABELS[event.kind]}
      for event in reversed(updater.read_history(params)[-20:])
      if event.kind in EVENT_LABELS and _number(event.t, minimum=updater.VALID_TIME) is not None
    ],
  }


def request_update(params, action, service):
  # The caller holds the pairing lock across the cooldown check and handoff.
  if action not in (0, 1) or not pairing.parked() or not params.get_bool("IsOffroad"):
    raise PermissionError("Park the comma to manage software")
  status = updater.read_status(params)
  if params.get_bool("DisableUpdates") or _working(params, status):
    raise PermissionError("Wait for an enabled, idle updater")
  if _cooldown(_read_request()):
    raise PermissionError("Wait before requesting another update operation")
  if action == 1 and (not params.get_bool("UpdaterFetchAvailable") or params.get_bool("UpdateAvailable")):
    raise PermissionError("There is no pending update to download")
  # Target the updater from this boot. The caller supplies neither a PID nor a signal.
  pid = updater_pid(status)
  if pid is None or not pairing.parked() or not params.get_bool("IsOffroad"):
    raise PermissionError("Updater unavailable")
  os.kill(pid, signal.SIGUSR1 if action == 0 else signal.SIGHUP)
  setup.put(_request_path(), json.dumps({
    "action": "check" if action == 0 else "download",
    "service": str(service), "boot": setup.read(setup.BOOT_ID),
    "at": updater.wall_time(), "monotonic": time.monotonic(),
  }))


def submodule_listing():
  from bluepilot.system.updated import submodules

  return submodules.listing()


def sync_submodules(params, index):
  """Bring one submodule (its 1-based place in the listing) or all of them (0) to the checkout's pinned commits."""
  from bluepilot.system.updated import submodules

  if not pairing.parked() or not params.get_bool("IsOffroad"):
    raise PermissionError("Park the comma to sync submodules")
  if _working(params, updater.read_status(params)):
    raise PermissionError("Wait for the updater to finish")
  if index == 0:
    submodules.start("all")
    return
  modules = submodules.listing()["submodules"]
  if not 0 < index <= len(modules):
    raise ValueError("Unknown submodule")
  submodules.start(modules[index - 1]["path"])
