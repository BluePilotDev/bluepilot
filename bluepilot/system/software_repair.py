"""BluePilot: the Software panel's repair actions, for the comma 3X's Repair & Utilities page (and later the Companion).

- ownership: gives everything in the checkout another user (root) owns back to the checkout's owner. The updater
  does this itself before each attempt (updated_bp.py); this runs it on request.
- discard: removes the downloaded update (/data/safe_staging), so the next start doesn't install it.
- rebuild: clears scons's signatures and cache and reboots, so the next start builds everything again. Only for a
  checkout that builds at each start: a prebuilt one has no build to redo.
- preview: fetches origin's commit for the checked-out branch and says what a reset would remove: the local commits
  origin doesn't have, the changed and untracked files, a downloaded update.
- reset: makes the checkout origin's commit, the one the preview found, and reboots. First it removes the downloaded
  update and saves everything it is about to drop (local commits, changes, untracked files) as a commit on a
  bp-backup/<date> branch, so `git checkout bp-backup/...` brings it all back. A submodule with changes, or on a
  commit no branch holds, gets the same backup branch in its own repository. Ignored files (the build) stay;
  submodules go to the new pins, fetched before anything is reset. If the submodules can't be brought there, the
  checkout goes back to its old commit. /data (settings, drives, the GitHub key's backup) is never touched.

Each runs as its own process (`python -m bluepilot.system.software_repair ACTION [ARG]`), as the checkout's owner,
like the submodule sync (updated/submodules.py), so leaving the page doesn't stop one. One job runs at a time (a lock
in .git, which the submodule sync also respects), and the last one is kept in .git/bp-repair.json for the UI to read. Jobs that touch the staging area stop
the updater and hold its overlay lock while they work; the manager starts the updater again, and it waits for the
lock. This module's name has no "updated" in it on purpose: the updater stops a process holding its lock whose
command line names it (updated_bp.stop_leftover_updater). Every job refuses to run while the car is on.
"""
import fcntl
import json
import os
import subprocess
import sys
import time
from contextlib import contextmanager
from pathlib import Path

from openpilot.bluepilot.system.updated import submodules as sm

OWNERSHIP, DISCARD, REBUILD, PREVIEW, RESET = "ownership", "discard", "rebuild", "preview", "reset"
ACTIONS = (OWNERSHIP, DISCARD, REBUILD, PREVIEW, RESET)
RUNNING, DONE, FAILED = sm.RUNNING, sm.DONE, sm.FAILED

STOCK_TITLE = "openpilot.system.updated.updated"
STAGING_ROOT = "/data/safe_staging"
OVERLAY_LOCK = "/tmp/safe_staging_overlay.lock"
SCONS_CACHE = "/data/scons_cache"
FETCH_TIMEOUT = 120
GIT_TIMEOUT = 120
SUBMODULE_TIMEOUT = 30 * 60
UPDATER_STOP_S = 20.0
LOCK_WAIT_S = 2.0  # how long a new job waits for its lock: a reader's probe holds it for an instant
BACKUP_PREFIX = "bp-backup/"
BACKUP_DATE = "%Y-%m-%d-%H%M%S"  # the backup branch's name after the prefix: when it was made
BACKUP_IDENTITY = {"GIT_AUTHOR_NAME": "BluePilot", "GIT_AUTHOR_EMAIL": "bluepilot@localhost",
                   "GIT_COMMITTER_NAME": "BluePilot", "GIT_COMMITTER_EMAIL": "bluepilot@localhost"}


class RepairError(Exception):
  pass


Busy = sm.Busy  # another repair or a submodule sync is running


# -- the device ----------------------------------------------------------------------------------------------------

class Device:
  """What a job does outside the checkout. Tests replace it."""

  def offroad(self) -> bool:
    from openpilot.common.params import Params

    return Params().get_bool("IsOffroad")

  def reboot(self) -> None:
    from openpilot.common.params import Params

    Params().put_bool("DoReboot", True, block=True)

  def update_gone(self) -> None:
    """The downloaded update is gone: the panel shows so before the updater's next check says it."""
    from openpilot.common.params import Params

    Params().put_bool("UpdateAvailable", False, block=True)

  @contextmanager
  def updater_stopped(self):
    """Stops the updater and holds its overlay lock until the block ends. The manager starts it again; until the lock
    is free it exits at once, and the manager waits longer each time."""
    with open(OVERLAY_LOCK, "a") as lock:
      deadline = time.monotonic() + UPDATER_STOP_S
      while True:
        subprocess.run(["pkill", "-TERM", "-f", STOCK_TITLE], check=False)
        try:
          fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
          break
        except BlockingIOError:
          if time.monotonic() > deadline:
            raise RepairError("The updater didn't stop") from None
          time.sleep(0.5)
      try:
        yield
      finally:
        fcntl.flock(lock, fcntl.LOCK_UN)

  def staged(self) -> bool:
    return os.path.isdir(os.path.join(STAGING_ROOT, "finalized"))

  def dismount(self, base: Path) -> None:
    """Takes the updater's overlay down; it makes it again from this checkout."""
    merged = os.path.join(STAGING_ROOT, "merged")
    if os.path.ismount(merged):
      _sudo(["umount", "-l", merged])
    (base / ".overlay_init").unlink(missing_ok=True)

  def clear_staging(self, base: Path) -> None:
    self.dismount(base)
    _sudo(["rm", "-rf", STAGING_ROOT])

  def repair_ownership(self, base: Path) -> int:
    from openpilot.bluepilot.system.updated.updated_bp import repair_ownership

    owner = base.stat()
    if owner.st_uid == 0:  # giving everything to the folder's owner would give it all to root
      raise RepairError("The checkout's folder belongs to root")
    return len(repair_ownership(str(base), owner.st_uid, owner.st_gid))

  def clear_build(self, base: Path) -> None:
    _sudo(["rm", "-rf", str(base / ".sconsign.dblite"), SCONS_CACHE])


def _sudo(cmd: list[str]) -> None:
  result = subprocess.run(["sudo", "-n", *cmd], capture_output=True, text=True, timeout=GIT_TIMEOUT, check=False)
  if result.returncode:
    lines = (result.stderr or result.stdout).strip().splitlines()
    raise RepairError(lines[-1] if lines else f"{cmd[0]} failed")


# -- state ---------------------------------------------------------------------------------------------------------

def _state_file(base: Path) -> Path:
  return sm._git_dir(base) / "bp-repair.json"


def _lock_path(base: Path) -> Path:
  return sm._git_dir(base) / "bp-repair.lock"


def _locked(base: Path) -> bool:
  return sm.held(_lock_path(base))


def job(base: Path | None = None) -> dict | None:
  """The last or running job: {"action", "state", "step", "started", "finished", "error", "result"}; running only
  while its lock is held."""
  base = base or sm._basedir()
  try:
    data = json.loads(_state_file(base).read_text())
  except (OSError, ValueError):
    return None
  if not isinstance(data, dict) or data.get("state") not in (RUNNING, DONE, FAILED) or data.get("action") not in ACTIONS:
    return None
  if data["state"] == RUNNING and not _locked(base):
    data = {**data, "state": FAILED, "error": data.get("error") or "The job stopped before it finished"}
  return data


def busy(base: Path | None = None) -> bool:
  """A repair or a submodule sync is running."""
  base = base or sm._basedir()
  return _locked(base) or sm._locked(base)


def prebuilt(base: Path | None = None) -> bool:
  return ((base or sm._basedir()) / "prebuilt").exists()


def start(action: str, arg: str = "", base: Path | None = None) -> None:
  """Starts a job in the background as the checkout's owner. reset needs the origin commit its preview found."""
  base = base or sm._basedir()
  if action not in ACTIONS:
    raise ValueError("Unknown repair")
  if action == RESET and not sm.COMMIT.fullmatch(arg):
    raise ValueError("Reset needs the commit to reset to")
  if action == REBUILD and prebuilt(base):
    raise ValueError("This build came prebuilt")
  if busy(base):
    raise Busy("A repair or submodule sync is already running")
  subprocess.Popen([sys.executable, "-m", "bluepilot.system.software_repair", action, *([arg] if arg else [])], cwd=base,
                   stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                   start_new_session=True, **sm._as_owner(base))


# -- git -----------------------------------------------------------------------------------------------------------

def _network_env(base: Path) -> dict:
  from openpilot.bluepilot.system.updated.updated_bp import network_env

  configured = subprocess.run(["git", "config", "core.sshCommand"], cwd=base, capture_output=True, check=False).returncode == 0
  return {**os.environ, **network_env(os.environ, configured)}


def _git(base: Path, *args: str, env: dict | None = None, timeout: float = GIT_TIMEOUT) -> str:
  try:
    # --no-optional-locks: as in submodules._git, a read must not rewrite an index
    result = subprocess.run(["git", "--no-optional-locks", *args], cwd=base, capture_output=True, text=True, timeout=timeout, check=False, env=env)
  except subprocess.TimeoutExpired:
    raise RepairError(f"git {args[0]} took longer than {int(timeout)} s") from None
  if result.returncode:
    from openpilot.bluepilot.system.updated.updated_bp import failure_reason

    raise RepairError(failure_reason(result.stderr or result.stdout) or f"git {args[0]} failed")
  return result.stdout.strip()


def branch(base: Path) -> str:
  try:
    return _git(base, "symbolic-ref", "--quiet", "--short", "HEAD")
  except RepairError:
    raise RepairError("The checkout isn't on a branch") from None


def backup_name(now: float) -> str:
  return BACKUP_PREFIX + time.strftime(BACKUP_DATE, time.localtime(now))


def save_backup(base: Path, name: str) -> str:
  """A commit of the checkout as it is (HEAD, its changes and untracked files, not ignored ones) on branch `name`.
  Returns the commit; HEAD itself when nothing has changed."""
  index = sm._git_dir(base) / "bp-backup-index"
  env = {**os.environ, **BACKUP_IDENTITY, "GIT_INDEX_FILE": str(index)}
  try:
    _git(base, "read-tree", "HEAD", env=env)
    _git(base, "add", "-A", env=env, timeout=10 * 60)
    tree = _git(base, "write-tree", env=env)
  finally:
    index.unlink(missing_ok=True)
  head = _git(base, "rev-parse", "HEAD")
  commit = head
  if tree != _git(base, "rev-parse", "HEAD^{tree}"):
    commit = _git(base, "commit-tree", tree, "-p", head, "-m", "BluePilot: the checkout before Reset to origin", env=env)
  _git(base, "branch", "-f", name, commit)
  return commit


def changed_files(base: Path) -> int:
  return len([line for line in _git(base, "status", "--porcelain", "--ignore-submodules=dirty").splitlines() if line])


def _submodule_paths(base: Path) -> list[Path]:
  """Each checked-out submodule, nested ones included, parents first."""
  out = _git(base, "submodule", "foreach", "--quiet", "--recursive", "echo \"$displaypath\"")
  return [base / line for line in out.splitlines() if line and (base / line / ".git").exists()]


def _at_risk(repo: Path) -> bool:
  """A forced submodule update would lose something here: changes, untracked files, or a commit no ref holds."""
  if _git(repo, "status", "--porcelain", "--ignore-submodules=all"):
    return True
  return not _git(repo, "for-each-ref", "--count=1", "--contains", "HEAD")


def submodules_at_risk(base: Path) -> list[str]:
  return [str(path.relative_to(base)) for path in _submodule_paths(base) if _at_risk(path)]


def _pins(repo: Path, commit: str) -> list[tuple[str, str]]:
  """(path, commit) for each submodule `commit` pins."""
  pins = []
  for line in _git(repo, "ls-tree", "-r", commit).splitlines():
    meta, _, path = line.partition("\t")
    mode, kind, pinned = meta.split(" ")
    if mode == "160000" and kind == "commit":
      pins.append((path, pinned))
  return pins


def _urls(repo: Path, commit: str) -> dict[str, str]:
  """path: url for each submodule in `commit`'s .gitmodules; relative URLs left out (they follow the remote)."""
  try:
    out = _git(repo, "config", "--blob", f"{commit}:.gitmodules", "--get-regexp", r"^submodule\..*\.(path|url)$")
  except RepairError:
    return {}
  paths: dict[str, str] = {}
  urls: dict[str, str] = {}
  for line in out.splitlines():
    key, _, value = line.partition(" ")
    name, field = key.removeprefix("submodule.").rsplit(".", 1)
    (paths if field == "path" else urls)[name] = value
  return {path: urls[name] for name, path in paths.items() if name in urls and not urls[name].startswith(("./", "../"))}


def fetch_pins(repo: Path, commit: str, env: dict) -> None:
  """Brings each checked-out submodule's pin at `commit` into that submodule, nested ones too, so the reset's own
  submodule update needs no network for them. It fetches from the URL `commit` gives the submodule, which may have
  moved since the checkout's was set. Best effort: a pin it can't get is left to the update, and a failure there
  takes the checkout back to its old commit."""
  urls = _urls(repo, commit)
  for path, pinned in _pins(repo, commit):
    sub = repo / path
    if not (sub / ".git").exists():
      continue  # a new submodule: the update clones it
    try:
      _git(sub, "cat-file", "-e", f"{pinned}^{{commit}}")
    except RepairError:
      try:
        _git(sub, "fetch", "--no-tags", "-q", urls.get(path, "origin"), pinned, env=env, timeout=SUBMODULE_TIMEOUT)
      except RepairError:
        continue
    fetch_pins(sub, pinned, env)


# -- jobs ----------------------------------------------------------------------------------------------------------

class Job:
  def __init__(self, action: str, base: Path, device: Device):
    self.action, self.base, self.device = action, base, device
    from openpilot.bluepilot.system.updated.status import wall_time

    self.state = {"action": action, "state": RUNNING, "step": "", "started": wall_time(), "finished": None, "error": "",
                  "result": {}}

  def write(self) -> None:
    target = _state_file(self.base)
    temp = target.with_suffix(".new")
    temp.write_text(json.dumps(self.state, separators=(",", ":")))
    temp.replace(target)

  def step(self, text: str) -> None:
    self.state["step"] = text
    self.write()

  def ownership(self) -> None:
    self.step("Repairing file ownership")
    with self.device.updater_stopped():
      self.device.dismount(self.base)  # overlayfs: the checkout must not change under a mounted overlay
      self.state["result"] = {"paths": self.device.repair_ownership(self.base)}

  def discard(self) -> None:
    self.step("Removing the downloaded update")
    with self.device.updater_stopped():
      self.device.clear_staging(self.base)
    self.device.update_gone()

  def rebuild(self) -> None:
    if prebuilt(self.base):
      raise RepairError("This build came prebuilt")
    self.step("Clearing the build")
    self.device.clear_build(self.base)
    self.step("Rebooting")
    self.device.reboot()

  def preview(self) -> None:
    name = branch(self.base)
    self.step("Asking origin")
    url = sm.display_url(_git(self.base, "remote", "get-url", "origin"))
    _git(self.base, "fetch", "--no-tags", "origin", f"+refs/heads/{name}:refs/remotes/origin/{name}",
         env=_network_env(self.base), timeout=FETCH_TIMEOUT)
    target = _git(self.base, "rev-parse", f"refs/remotes/origin/{name}")
    head = _git(self.base, "rev-parse", "HEAD")
    self.state["result"] = {
      "branch": name, "url": url, "head": head, "target": target,
      "ahead": int(_git(self.base, "rev-list", "--count", f"{target}..{head}")),
      "behind": int(_git(self.base, "rev-list", "--count", f"{head}..{target}")),
      "changed": changed_files(self.base), "submodules": len(submodules_at_risk(self.base)),
      "staged": self.device.staged(),
    }

  def reset(self, target: str) -> None:
    name = branch(self.base)
    try:
      _git(self.base, "cat-file", "-e", f"{target}^{{commit}}")
    except RepairError:
      raise RepairError("Origin's commit isn't here; check again") from None
    from openpilot.bluepilot.system.updated.status import wall_time

    backup = backup_name(wall_time())
    self.state["result"] = {"branch": name, "target": target}
    env = _network_env(self.base)
    self.step("Fetching submodules")
    fetch_pins(self.base, target, env)  # the network, before anything is reset
    with self.device.updater_stopped():
      self.step("Removing the downloaded update")
      self.device.clear_staging(self.base)
      self.step("Repairing file ownership")
      self.device.repair_ownership(self.base)
      self.step("Saving a backup")
      head = _git(self.base, "rev-parse", "HEAD")
      for sub in _submodule_paths(self.base):
        if _at_risk(sub):
          save_backup(sub, backup)
      save_backup(self.base, backup)
      self.state["result"]["backup"] = backup
      self.step("Resetting to origin")
      _git(self.base, "reset", "-q", "--hard", target)
      _git(self.base, "clean", "-q", "-fd")
      _git(self.base, "branch", "-q", f"--set-upstream-to=origin/{name}")
      self.step("Syncing submodules")
      try:
        _git(self.base, "submodule", "sync", "-q", "--recursive")
        _git(self.base, "submodule", "update", "-q", "--init", "--recursive", "--force", env=env, timeout=SUBMODULE_TIMEOUT)
      except RepairError as error:
        # back to the old commit and its submodules, which are all here: no build of new code on old pins
        _git(self.base, "reset", "-q", "--hard", head)
        _git(self.base, "submodule", "update", "-q", "--init", "--recursive", "--force", timeout=SUBMODULE_TIMEOUT)
        raise RepairError(f"{error}. The checkout is back on its old commit") from None
    self.device.update_gone()
    self.step("Rebooting")
    self.device.reboot()

  def run(self, arg: str = "") -> int:
    from openpilot.bluepilot.system.updated.status import wall_time

    try:
      if not self.device.offroad():
        raise RepairError("Park first")
      if sm._locked(self.base):  # a sync that started first; one that starts later sees this job's lock
        raise RepairError("A submodule sync is running")
      if self.action == RESET:
        self.reset(arg)
      else:
        getattr(self, self.action)()
      self.state.update({"state": DONE, "finished": wall_time()})
    except (RepairError, OSError, subprocess.SubprocessError) as error:
      self.state.update({"state": FAILED, "finished": wall_time(), "error": str(error) or type(error).__name__})
    self.write()
    return 0 if self.state["state"] == DONE else 1


def run(action: str, arg: str = "", base: Path | None = None, device: Device | None = None) -> int:
  base = base or sm._basedir()
  with open(_lock_path(base), "a") as lock:
    if not sm.take(lock, LOCK_WAIT_S):
      return 1  # the job holding the lock owns the state file; start() refuses while it runs
    return Job(action, base, device or Device()).run(arg)


if __name__ == "__main__":
  if len(sys.argv) in (2, 3) and sys.argv[1] in ACTIONS:
    sys.exit(run(sys.argv[1], sys.argv[2] if len(sys.argv) == 3 else ""))
  print(json.dumps(job(), indent=2))
