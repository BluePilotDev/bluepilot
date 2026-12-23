"""BluePilot: the checkout's submodules, for the Software panel and the Companion app.

Lists each submodule with the commit the checkout pins, the commit it has checked out and whether it has local
changes, and brings one or all of them to the pinned commit (`git submodule update --init --recursive`). Nothing
here moves a pin: that is a commit to the superproject.

The sync runs as its own process (`python -m bluepilot.system.updated.submodules sync PATH|all`), as the checkout's
owner, so the root Companion service and the UI start the same job and leave no root-owned files behind. One job
runs at a time (a lock in .git), none while a Software repair runs (software_repair.py's lock), and its progress is
kept in .git/bp-submodules.json for both to read.
"""
import time
import fcntl
import json
import os
import pwd
import re
import subprocess
import sys
from pathlib import Path

GIT_TIMEOUT = 20
SYNC_TIMEOUT = 30 * 60
COMMIT = re.compile(r"[0-9a-f]{40}")
CURRENT, DIFFERS, MISSING = "current", "differs", "missing"
RUNNING, DONE, FAILED = "running", "done", "failed"
LOCK_WAIT_S = 2.0  # how long a new sync waits for its lock: a reader's probe holds it for an instant
REPAIR_LOCK = "bp-repair.lock"  # software_repair.py's


def _basedir() -> Path:
  from openpilot.common.basedir import BASEDIR

  return Path(BASEDIR)


def _git_dir(base: Path) -> Path:
  git = base / ".git"
  if git.is_file():
    text = git.read_text().strip()
    if text.startswith("gitdir:"):
      return (base / text.removeprefix("gitdir:").strip()).resolve()
  return git


def _state_file(base: Path) -> Path:
  return _git_dir(base) / "bp-submodules.json"


def _owner(base: Path):
  return pwd.getpwuid(base.stat().st_uid)


def _as_owner(base: Path) -> dict:
  """subprocess options that run a command as the checkout's owner, from root; nothing when already the owner."""
  owner = _owner(base)
  if os.geteuid() == owner.pw_uid:
    return {}
  env = {**os.environ, "HOME": owner.pw_dir, "USER": owner.pw_name}
  return {"user": owner.pw_uid, "group": owner.pw_gid, "extra_groups": [], "env": env}


def _git(base: Path, *args: str, cwd: Path | None = None, timeout: float = GIT_TIMEOUT) -> str:
  # --no-optional-locks: a read (git status) must not rewrite an index. The launcher installs a downloaded update only
  # when nothing under .git is newer than the updater's marker, so a rewritten index makes it skip the install.
  result = subprocess.run(["git", "--no-optional-locks", *args], cwd=cwd or base, capture_output=True, text=True, timeout=timeout,
                          check=False, **_as_owner(base))
  if result.returncode:
    raise RuntimeError((result.stderr or result.stdout).strip().splitlines()[-1:] or ["git failed"])
  return result.stdout


def display_url(url: str) -> str:
  """host/owner/repo without a scheme, user or credentials; a relative URL as written."""
  url = url.strip()
  if url.startswith(("../", "./")):
    return url
  url = re.sub(r"^[a-z+]+://", "", url)
  url = re.sub(r"^[^@/]+@", "", url)
  return url.replace(":", "/", 1).removesuffix(".git") if "/" in url else url


def _declared(base: Path) -> list[tuple[str, str, str]]:
  """(name, path, url) for each submodule in .gitmodules, in file order."""
  try:
    out = _git(base, "config", "-f", ".gitmodules", "--get-regexp", r"^submodule\..*\.(path|url)$")
  except (RuntimeError, OSError, subprocess.TimeoutExpired):
    return []
  paths: dict[str, str] = {}
  urls: dict[str, str] = {}
  for line in out.splitlines():
    key, _, value = line.partition(" ")
    name, field = key.removeprefix("submodule.").rsplit(".", 1)
    (paths if field == "path" else urls)[name] = value
  return [(name, path, urls.get(name, "")) for name, path in paths.items()]


def _pinned(base: Path) -> dict[str, str]:
  pins = {}
  for line in _git(base, "ls-files", "--stage").splitlines():
    meta, _, path = line.partition("\t")
    mode, commit, _ = meta.split(" ", 2)
    if mode == "160000":
      pins[path] = commit
  return pins


def _entry(base: Path, name: str, path: str, url: str, pinned: str | None) -> dict:
  where = base / path
  entry = {"name": name, "path": path, "url": display_url(url), "pinned": pinned or "", "checkedOut": "",
           "state": MISSING, "dirty": False, "pinnedPresent": False}
  if not (where / ".git").exists():
    return entry
  try:
    head = _git(base, "rev-parse", "HEAD", cwd=where).strip()
  except (RuntimeError, OSError, subprocess.TimeoutExpired):
    return entry
  entry["checkedOut"] = head if COMMIT.fullmatch(head) else ""
  entry["state"] = CURRENT if pinned and head == pinned else DIFFERS
  try:
    entry["dirty"] = bool(_git(base, "status", "--porcelain", "--untracked-files=no", cwd=where).strip())
  except (RuntimeError, OSError, subprocess.TimeoutExpired):
    pass
  if pinned:
    try:
      _git(base, "cat-file", "-e", f"{pinned}^{{commit}}", cwd=where)
      entry["pinnedPresent"] = True
    except (RuntimeError, OSError, subprocess.TimeoutExpired):
      pass
  return entry


def job(base: Path | None = None) -> dict | None:
  """The last or running sync: {"state", "target", "started", "finished", "error"}; running only while its lock is held."""
  base = base or _basedir()
  try:
    data = json.loads(_state_file(base).read_text())
  except (OSError, ValueError):
    return None
  if not isinstance(data, dict) or data.get("state") not in (RUNNING, DONE, FAILED):
    return None
  if data["state"] == RUNNING and not _locked(base):
    data = {**data, "state": FAILED, "error": data.get("error") or "The sync stopped before it finished"}
  return data


def listing(base: Path | None = None) -> dict:
  base = base or _basedir()
  try:
    pins = _pinned(base)
  except (RuntimeError, OSError, subprocess.TimeoutExpired):
    pins = {}
  modules = [_entry(base, name, path, url, pins.get(path)) for name, path, url in _declared(base)]
  return {"revision": 1, "submodules": modules, "job": job(base)}


def _lock_path(base: Path) -> Path:
  return _git_dir(base) / "bp-submodules.lock"


def held(path: Path) -> bool:
  """Another process holds the lock at `path`. Probing takes it for an instant, so whoever takes it for a job waits
  a moment for it (take())."""
  # Read-only, so a root caller never creates the lock file the owner's job has to open for writing.
  try:
    fd = os.open(path, os.O_RDONLY)
  except OSError:
    return False
  try:
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    fcntl.flock(fd, fcntl.LOCK_UN)
    return False
  except BlockingIOError:
    return True
  finally:
    os.close(fd)


def take(lock, wait_s: float) -> bool:
  """Takes the lock on an open file for a job, trying for `wait_s`: a probe (held()) holds it only for an instant."""
  deadline = time.monotonic() + wait_s
  while True:
    try:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
      return True
    except BlockingIOError:
      if time.monotonic() > deadline:
        return False
      time.sleep(0.05)


def _locked(base: Path) -> bool:
  return held(_lock_path(base))


def repairing(base: Path | None = None) -> bool:
  """A Software repair (software_repair.py) is running."""
  return held(_git_dir(base or _basedir()) / REPAIR_LOCK)


def _write_state(base: Path, state: dict) -> None:
  target = _state_file(base)
  temp = target.with_suffix(".new")
  temp.write_text(json.dumps(state, separators=(",", ":")))
  temp.replace(target)


class Busy(PermissionError):
  """A sync or a Software repair is running. Its own class, so a caller tells it from a real EPERM from Popen."""


def start(target: str, base: Path | None = None) -> None:
  """Start a sync of one submodule path, or "all", in the background as the checkout's owner."""
  base = base or _basedir()
  paths = {path for _, path, _ in _declared(base)}
  if target != "all" and target not in paths:
    raise ValueError("Unknown submodule")
  if _locked(base) or repairing(base):
    raise Busy("A repair or submodule sync is already running")
  subprocess.Popen([sys.executable, "-m", "bluepilot.system.updated.submodules", "sync", target], cwd=base,
                   stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                   start_new_session=True, **_as_owner(base))


def sync(target: str, base: Path | None = None) -> int:
  base = base or _basedir()
  from bluepilot.system.updated.status import wall_time
  from bluepilot.system.updated.updated_bp import failure_reason, network_env

  with open(_lock_path(base), "a") as lock:
    state = {"state": RUNNING, "target": target, "started": wall_time(), "finished": None, "error": ""}
    if not take(lock, LOCK_WAIT_S):
      return 1  # another sync holds it; its own state stays
    if repairing(base):  # a repair that started first; one that starts later sees this sync's lock
      state.update({"state": FAILED, "finished": state["started"], "error": "A Software repair is running"})
      _write_state(base, state)
      return 1
    _write_state(base, state)
    ssh_configured = subprocess.run(["git", "config", "core.sshCommand"], cwd=base, capture_output=True,
                                    check=False).returncode == 0
    env = {**os.environ, **network_env(os.environ, ssh_configured)}
    command = ["git", "submodule", "update", "--init", "--recursive", "--progress"]
    if target != "all":
      command += ["--", target]
    try:
      result = subprocess.run(command, cwd=base, env=env, capture_output=True, text=True, timeout=SYNC_TIMEOUT, check=False)
      ok = result.returncode == 0
      error = "" if ok else failure_reason(result.stderr or result.stdout)
    except subprocess.TimeoutExpired:
      ok, error = False, "The sync took longer than 30 minutes"
    state.update({"state": DONE if ok else FAILED, "finished": wall_time(), "error": error})
    _write_state(base, state)
    return 0 if ok else 1


if __name__ == "__main__":
  if len(sys.argv) == 3 and sys.argv[1] == "sync":
    sys.exit(sync(sys.argv[2]))
  print(json.dumps(listing(), indent=2))
