"""Software History for a paired Companion, refused unless the comma is parked and offroad.

Commands (session.py): 120 reads the listing (its argument the offset into the commits), 121 asks origin for the
branch again, 122 arms a checkout (argument 0, the commit's 40 hex characters as the command's data) or a return to
latest (argument 1), and 123 confirms it with the armed token, as repairs.py does. The jobs are
bluepilot/system/software_history.py's, the same ones the comma's own Software > History starts.

The armed reply carries the plan, what the phone shows in its confirmation; confirm runs that commit, and refuses when
the comma's state has changed since.
"""
import re
import secrets
import time

from bluepilot.system import software_history as sh
from bluepilot.system.bluetooth import pairing

HISTORY, HISTORY_REFRESH, HISTORY_ARM, HISTORY_CONFIRM = 120, 121, 122, 123
COMMANDS = (HISTORY, HISTORY_REFRESH, HISTORY_ARM, HISTORY_CONFIRM)
ARM_SECONDS = 20
COMMIT = re.compile(rb"[0-9a-f]{40}")
PARK_FIRST = sh.PARK_FIRST


def parked(params) -> bool:
  return pairing.parked() and bool(params.get_bool("IsOffroad"))


class History:
  def __init__(self, params, authorized):
    self.params = params
    self.authorized = authorized
    self.armed = None

  def _check(self) -> None:
    if not self.authorized() or not parked(self.params):
      self.armed = None
      raise PermissionError(PARK_FIRST)

  def arm(self, argument: int, fragment: bytes) -> dict:
    self._check()
    if argument == 0 and COMMIT.fullmatch(fragment):
      action, target = sh.CHECKOUT, fragment.decode()
    elif argument == 1 and not fragment:
      action, target = sh.RETURN, ""
    else:
      raise ValueError("Unknown History command")
    try:
      plan = sh.plan(target) if action == sh.CHECKOUT else sh.return_plan()
    except sh.sr.RepairError as e:  # software_history's own import of it
      self.armed = None
      return {"action": action, "error": str(e)}
    token = secrets.randbelow((1 << 24) - 1) + 1
    self.armed = (token, action, target, time.monotonic() + ARM_SECONDS)
    return {"action": action, "token": token, "expiresIn": ARM_SECONDS, "plan": plan}

  def confirm(self, token: int) -> dict:
    self._check()
    armed, self.armed = self.armed, None
    if armed is None or armed[0] != token:
      raise ValueError("Confirm the change again")
    _, action, target, until = armed
    if time.monotonic() >= until:
      return {"action": action, "error": "The confirmation expired. Try again."}
    try:
      # the plan's checks again: the comma may have changed since it was armed
      sh.plan(target) if action == sh.CHECKOUT else sh.return_plan()
      sh.start(action, target)
    except (sh.sr.RepairError, PermissionError, ValueError, OSError) as e:
      return {"action": action, "error": str(e)}
    detail = (f"Checking out {target[:7]}. The comma restarts when it's ready." if action == sh.CHECKOUT
              else "Returning to the latest commit. The comma restarts when it's ready.")
    return {"action": action, "done": True, "detail": detail}

  def command(self, operation: int, argument: int, fragment: bytes, start_document):
    if operation == HISTORY:  # reading, a remote access session too
      return start_document(sh.snapshot(offset=argument))
    if not self.authorized():
      raise PermissionError("Park and pair before changing software")
    if operation == HISTORY_REFRESH and argument == 0:
      self._check()
      sh.start(sh.REFRESH)
      return b""
    if operation == HISTORY_ARM:
      return start_document(self.arm(argument, fragment))
    if operation == HISTORY_CONFIRM:
      return start_document(self.confirm(argument))
    raise ValueError("Unknown History command")
