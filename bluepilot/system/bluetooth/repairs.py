"""The Software panel's repairs for a paired Companion, refused unless the comma is parked and offroad.

Commands (session.py): 89 reads the repairs (a document), 92 asks origin for a reset's preview, 90 arms a repair and 91
confirms it with the armed token, as device_actions.py does. The repairs themselves are bluepilot/system/
software_repair.py's jobs, run as the checkout's owner one at a time, the same ones the comma's own Repair & Utilities
page starts; restart updater sends the updater SIGTERM and the manager starts it again.

Reset goes to the commit of the last preview, which must be done and recent. The armed reply names that commit and
what the reset removes, so what the phone shows in its confirmation is what runs.
"""
import math
import os
import re
import secrets
import signal
import time

from bluepilot.system import software_repair as sr
from bluepilot.system.bluetooth import pairing
from bluepilot.system.bluetooth.software import updater_pid
from bluepilot.system.updated import status as updater

REPAIRS, REPAIR_ARM, REPAIR_CONFIRM, REPAIR_PREVIEW = 89, 90, 91, 92
COMMANDS = (REPAIRS, REPAIR_ARM, REPAIR_CONFIRM, REPAIR_PREVIEW)
RESTART = "restart_updater"
ACTIONS = (RESTART, sr.OWNERSHIP, sr.DISCARD, sr.REBUILD, sr.RESET)
ARM_SECONDS = 20
PREVIEW_SECONDS = 10 * 60  # a reset goes to origin's commit as it was at most this long ago
PARK_FIRST = "Park the comma and wait for it to go offroad."
BUSY = "A repair or submodule sync is running."
COMMIT = re.compile(r"[0-9a-f]{40}")
TEXT_LIMIT = 200
RESULT_TEXT = ("branch", "url", "backup")
RESULT_COMMITS = ("head", "target")
RESULT_COUNTS = ("ahead", "behind", "changed", "submodules", "paths")


def parked(params) -> bool:
  return pairing.parked() and bool(params.get_bool("IsOffroad"))


def _text(value) -> str:
  return value[:TEXT_LIMIT] if isinstance(value, str) else ""


def _time(value) -> float | None:
  return value if type(value) in (int, float) and math.isfinite(value) and value >= 0 else None


def job_view(job: dict | None) -> dict | None:
  """The last repair, with only the fields and types the phone reads."""
  if not job:
    return None
  raw = job.get("result")
  if not isinstance(raw, dict):
    raw = {}
  result: dict = {key: _text(raw[key]) for key in RESULT_TEXT if isinstance(raw.get(key), str)}
  result.update({key: raw[key] for key in RESULT_COMMITS if isinstance(raw.get(key), str) and COMMIT.fullmatch(raw[key])})
  result.update({key: raw[key] for key in RESULT_COUNTS if type(raw.get(key)) is int and raw[key] >= 0})
  if type(raw.get("staged")) is bool:
    result["staged"] = raw["staged"]
  return {"action": job["action"], "state": job["state"], "step": _text(job.get("step")),
          "started": _time(job.get("started")), "finished": _time(job.get("finished")), "error": _text(job.get("error")),
          "result": result}


def fresh_preview(job: dict | None, now: float) -> dict | None:
  """The last preview's result when it finished within PREVIEW_SECONDS and names origin's commit."""
  if not job or job.get("action") != sr.PREVIEW or job.get("state") != sr.DONE:
    return None
  result = job.get("result")
  if not isinstance(result, dict):
    return None
  finished = _time(job.get("finished"))
  if finished is None or not 0 <= now - finished <= PREVIEW_SECONDS or not COMMIT.fullmatch(str(result.get("target"))):
    return None
  return result


def availability(params, job: dict | None = None, now: float | None = None) -> dict:
  """{action: reason or None}. A reason means the repair is unavailable now."""
  if not parked(params):
    return dict.fromkeys(ACTIONS, PARK_FIRST)
  if sr.busy():
    return dict.fromkeys(ACTIONS, BUSY)
  now = updater.wall_time() if now is None else now
  restart = None
  if params.get_bool("DisableUpdates"):
    restart = "Updates are turned off."
  elif updater_pid(updater.read_status(params)) is None:
    restart = "The updater isn't running."
  return {
    RESTART: restart,
    sr.OWNERSHIP: None,
    sr.DISCARD: None if params.get_bool("UpdateAvailable") else "No update is downloaded.",
    sr.REBUILD: "This build came prebuilt." if sr.prebuilt() else None,
    sr.RESET: None if fresh_preview(job, now) else "Ask origin first.",
  }


def snapshot(params) -> dict:
  job = sr.job()
  return {
    "revision": 1,
    "job": job_view(job),
    "busy": sr.busy(),
    "prebuilt": sr.prebuilt(),
    "downloaded": bool(params.get_bool("UpdateAvailable")),
    "actions": availability(params, job),
  }


def preview(params) -> None:
  """Asks origin which commit a reset would go to; the result arrives in the next snapshot."""
  if not parked(params):
    raise PermissionError(PARK_FIRST)
  sr.start(sr.PREVIEW)


class Repairs:
  def __init__(self, params, authorized):
    self.params = params
    self.authorized = authorized
    self.armed = None

  def _check(self) -> None:
    if not self.authorized() or not parked(self.params):
      self.armed = None
      raise PermissionError(PARK_FIRST)

  def arm(self, number: int) -> dict:
    self._check()
    if not 1 <= number <= len(ACTIONS):
      raise ValueError("Unknown repair")
    action = ACTIONS[number - 1]
    job = sr.job()
    reason = availability(self.params, job)[action]
    if reason is not None:
      return {"action": action, "error": reason}
    detail, target = {}, ""
    if action == sr.RESET and job:  # availability found a fresh preview
      view = job_view({**job, "result": fresh_preview(job, updater.wall_time()) or {}})
      detail = {"preview": view["result"]} if view else {}
      target = detail.get("preview", {}).get("target", "")
    token = secrets.randbelow((1 << 24) - 1) + 1
    self.armed = (token, action, time.monotonic() + ARM_SECONDS, target)
    return {"action": action, "token": token, "expiresIn": ARM_SECONDS, **detail}

  def confirm(self, token: int) -> dict:
    self._check()
    armed, self.armed = self.armed, None
    if armed is None or armed[0] != token:
      raise ValueError("Confirm the repair again")
    _, action, until, target = armed
    if time.monotonic() >= until:
      return {"action": action, "error": "The confirmation expired. Try again."}
    job = sr.job()
    reason = availability(self.params, job)[action]
    if reason is None and action == sr.RESET and (fresh_preview(job, updater.wall_time()) or {}).get("target") != target:
      reason = "Origin's commit changed. Ask origin again."
    if reason is not None:
      return {"action": action, "error": reason}
    return {"action": action, "done": True, "detail": self._run(action, target)}

  def _run(self, action: str, target: str) -> str:
    if action == RESTART:
      pid = updater_pid(updater.read_status(self.params))
      if pid is None:
        raise PermissionError("The updater isn't running.")
      os.kill(pid, signal.SIGTERM)  # the manager starts it again
      return "The updater restarts within a few seconds."
    sr.start(action, target if action == sr.RESET else "")
    return {
      sr.OWNERSHIP: "Repairing file ownership.",
      sr.DISCARD: "Removing the downloaded update.",
      sr.REBUILD: "Clearing the build. The comma reboots and rebuilds.",
      sr.RESET: "Resetting to origin. The comma reboots when it's done.",
    }[action]

  def command(self, operation: int, argument: int, start_document):
    if not self.authorized():
      raise PermissionError("Park and pair before repairing software")
    if operation == REPAIRS and argument == 0:
      return start_document(snapshot(self.params))
    if operation == REPAIR_PREVIEW and argument == 0:
      preview(self.params)
      return b""
    if operation == REPAIR_ARM:
      return start_document(self.arm(argument))
    if operation == REPAIR_CONFIRM:
      return start_document(self.confirm(argument))
    raise ValueError("Unknown repair command")
