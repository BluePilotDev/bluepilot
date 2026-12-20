"""Local, paired Software actions. The comma chooses the branches, paths and install target.

126 reads the tools. 127 previews an action, 128 consumes a short-lived confirmation on this same session.
Keep check/download (20), repairs and commit history on their original commands.
"""
from concurrent.futures import Future, ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import secrets
import subprocess
import sys
import time

from bluepilot.system import github_key, software_repair
from bluepilot.system.bluetooth import log_redaction, pairing, repairs, setup, software
from bluepilot.system.updated import status as updater, submodules
from openpilot.selfdrive.ui.bp.lib import update_notes

TOOLS, ARM, CONFIRM = 126, 127, 128
COMMANDS = (TOOLS, ARM, CONFIRM)
ACTIONS = ("install", "automatic", "backup", "keep", "restore", "test", "utility", "uninstall", "branch")
BRANCH_BASE = 256
ARM_SECONDS = 30
WORKER = ThreadPoolExecutor(max_workers=1, thread_name_prefix="software-tool")
_job: Future | None = None


def branches(params) -> list[str]:
  # Apply the same hardware restrictions as the two on-device branch pickers.
  model = setup.read(Path("/sys/firmware/devicetree/base/model")).strip("\0").split("comma ")[-1]
  if model not in ("mici", "tizi", "tici") or (model == "mici" and params.get_bool("IsTestedBranch")):
    return []
  names = (params.get("UpdaterAvailableBranches") or "").split(",")
  return list(dict.fromkeys(n for n in names if software.BRANCH.fullmatch(n) and ".." not in n and
                            (model != "tici" or n.endswith("-tici"))))


def _state(params) -> dict:
  state = github_key.read_state()
  prepared = params.get_bool("UpdateAvailable")
  description = params.get("UpdaterNewDescription") if prepared else ""
  installed = setup.read(Path("/VERSION"))
  target = update_notes.read_agnos_version(update_notes.FINALIZED) if prepared else ""
  fields = description.split(" / ") if description else []
  return {
    "installed": software._ready_commit(params.get("UpdaterCurrentDescription")) or (params.get("GitCommit") or "")[:12],
    "candidate": software._ready_commit(description), "candidateBranch": fields[1] if len(fields) >= 3 else "",
    "target": params.get("UpdaterTargetBranch") or params.get("GitBranch") or "",
    "automatic": not params.get_bool("DisableUpdates"), "prepared": prepared,
    "agnos": target if target != installed else "",
    "backupFirst": bool(prepared and state.needs_backup and (not target or not installed or target != installed)),
    "key": {"present": state.on_device, "kept": state.kept, "saved": state.backed_up, "current": state.backup_current},
  }


def _reasons(params, state: dict, options: list[str]) -> dict:
  if not repairs.parked(params):
    return dict.fromkeys(ACTIONS, repairs.PARK_FIRST)
  if (_job and not _job.done()) or software_repair.busy():
    return dict.fromkeys(ACTIONS, "Wait for the current software operation to finish.")
  if params.get_bool("DoReboot") or params.get_bool("DoUninstall"):
    return dict.fromkeys(ACTIONS, "The comma is restarting or uninstalling.")
  status = updater.read_status(params)
  if software._working(params, status):
    return dict.fromkeys(ACTIONS, "Wait for the updater to finish.")
  key = state["key"]
  missing = None if key["present"] else "No GitHub SSH key on this comma."
  install = None
  if not state["prepared"] or not state["candidate"]:
    install = "Download an update first."
  elif state["candidateBranch"] and state["target"] != state["candidateBranch"]:
    install = "The download is for another branch. Check for updates again."
  branch = None
  if not options:
    branch = "No branches available on this comma."
  elif not state["automatic"] or not software.updater_pid(status):
    branch = "Enable updates and wait for the updater to start."
  elif software._cooldown(software._read_request()):
    branch = "Wait for the previous check to finish."
  automatic = None if params.get_bool("ShowAdvancedControls") else "Turn on Show Advanced Controls first."
  if state["prepared"] and install:
    automatic = automatic or install
  return {
    "branch": branch, "install": install, "backup": missing, "test": missing,
    "automatic": automatic,
    "keep": missing or ("The key already survives a reboot." if key["kept"] else None),
    "restore": None if key["saved"] else "No backup on this comma.",
    "utility": None, "uninstall": None,
  }


def _extra(params) -> dict:
  identifiers = log_redaction.device_identifiers(params)

  def safe(value, limit):
    text = re.sub(r"\b(?:https?|ssh)://\S+", "[link]", value if isinstance(value, str) else "")
    return log_redaction.redact(text, identifiers)[:limit]

  status = updater.read_status(params)
  error = status.error if status and status.error else {}
  reason = error.get("text") or error.get("reason") or (status.check.get("reason") if status and status.check else "")
  notes = params.get("UpdaterNewReleaseNotes") if params.get_bool("UpdateAvailable") else None
  if isinstance(notes, bytes):
    notes = notes.decode("utf-8", "replace")
  return {
    "notes": safe(update_notes.html_to_markdown(notes).strip() if notes else "", 8000), "error": safe(reason, 1500),
    "nextCheck": software._number(status.next_check) if status else None,
    "events": [{"time": int(event.t), "label": software.EVENT_LABELS[event.kind], "detail": safe(event.detail, 220)}
               for event in reversed(updater.read_history(params)) if event.kind in software.EVENT_LABELS and
               software._number(event.t, minimum=updater.VALID_TIME) is not None],
  }


def _work(action: str, allowed) -> str:
  # The Bluetooth daemon runs as root. Writing the files as root locks the device UI out of its own key.
  messages = {"utility": "Comma Utility saved on the comma.", "backup": "Key backed up on the comma.",
              "keep": "The key will survive a reboot.", "restore": "Key restored. GitHub accepted the key.",
              "test": "GitHub accepted the key."}
  if action not in messages or not allowed():
    raise PermissionError("Permission changed")
  owner = submodules._as_owner(setup.BASE)
  if owner.get("user", os.geteuid()) == 0:
    raise PermissionError("The software checkout needs a non-root owner")
  result = subprocess.run([sys.executable, "-m", "bluepilot.system.software_job", action], cwd=setup.BASE, timeout=150,
                          stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
                          **owner)
  if result.returncode == 2 and action in ("test", "restore"):
    return ("Key restored. " if action == "restore" else "") + "GitHub refused the key or could not be reached."
  result.check_returncode()
  return messages[action]


class Tools:
  def __init__(self, params, authorized, service):
    self.params, self.authorized, self.service = params, authorized, service
    self.armed = None
    self.job: Future | None = None
    self.options: list[str] = []

  def _allowed(self):
    return self.authorized() and repairs.parked(self.params)

  def _snapshot(self):
    state = _state(self.params)
    self.options = branches(self.params)
    message = ""
    if self.job and self.job.done():
      message = "Operation failed on the comma." if self.job.exception() else self.job.result()
    result = {"revision": 1, "state": state, "branches": self.options, "actions": _reasons(self.params, state, self.options),
              "busy": bool(self.job and not self.job.done()), "message": message, **_extra(self.params)}
    # Leave space for JSON escaping, even with long translated notes and unusually many remote branches.
    while len(json.dumps(result)) > 64000:
      if len(result["notes"]) > 500:
        result["notes"] = result["notes"][:len(result["notes"]) // 2] + "…"
      elif len(result["events"]) > 1:
        result["events"] = result["events"][:len(result["events"]) // 2]
      else:
        self.options = result["branches"] = self.options[:len(self.options) // 2]
        if not self.options:
          raise ValueError("Software status too large")
    return result

  def _arm(self, number: int):
    self.armed = None
    branch = ""
    if 0 <= number < ACTIONS.index("branch"):
      action = ACTIONS[number]
    elif BRANCH_BASE <= number < BRANCH_BASE + len(self.options):
      action, branch = "branch", self.options[number - BRANCH_BASE]
    else:
      raise ValueError("Unknown software tool")
    state = _state(self.params)
    options = branches(self.params)
    reason = _reasons(self.params, state, options)[action]
    if reason or (branch and branch not in options):
      return {"error": reason or "The list of branches changed."}
    token = secrets.randbelow(0xffffff) + 1
    self.armed = (token, action, branch, state, time.monotonic() + ARM_SECONDS)
    return {"action": action, "state": state, "branch": branch, "token": token, "expiresIn": ARM_SECONDS}

  def _confirm(self, token: int):
    global _job
    armed, self.armed = self.armed, None
    if not armed or armed[0] != token or time.monotonic() >= armed[4]:
      return {"error": "Confirmation expired. Review the action again."}
    _, action, branch, state, _ = armed
    p = self.params
    with pairing.pairing_lock():
      options = branches(p)
      if not self._allowed() or _state(p) != state or (branch and branch not in options):
        return {"error": "Software changed. Review the action again."}
      if reason := _reasons(p, state, options)[action]:
        return {"error": reason}
      if action == "branch":
        previous = p.get("UpdaterTargetBranch") or ""
        p.put("UpdaterTargetBranch", branch, block=True)
        try:
          software.request_update(p, 0, self.service)
        except (PermissionError, OSError):
          p.put("UpdaterTargetBranch", previous, block=True)
          return {"error": "Could not start the update check."}
      elif action in ("install", "automatic"):
        if state["backupFirst"]:
          try:
            _work("backup", self._allowed)
          except (OSError, subprocess.SubprocessError):
            return {"error": "Key backup failed. The update was not installed."}
        latest = _state(p)
        if (not self._allowed() or latest["backupFirst"] or (state["backupFirst"] and not latest["key"]["current"])
            or any(latest[k] != v for k, v in state.items() if k not in ("key", "backupFirst"))
            or _reasons(p, latest, options)[action]):
          return {"error": "Install conditions changed. Review the update again."}
        if action == "automatic":
          p.put_bool("DisableUpdates", state["automatic"], block=True)
          pairing.count_settings_write()
        p.put_bool("DoReboot", True, block=True)
      elif action == "uninstall":
        p.put_bool("DoUninstall", True, block=True)
      else:
        self.job = _job = WORKER.submit(_work, action, self._allowed)
    return {"action": action, "accepted": True}

  def command(self, operation: int, argument: int):
    if not self._allowed():
      self.armed = None
      raise PermissionError(repairs.PARK_FIRST)
    if operation == TOOLS and argument == 0:
      return self._snapshot()
    if operation == ARM:
      return self._arm(argument)
    if operation == CONFIRM:
      return self._confirm(argument)
    raise ValueError("Unknown software command")
