"""BluePilot: Software > History, for the comma's Software panel and the Companion app.

Lists the branch's commits (its own, `git log --first-parent`, newest first) with the running commit and the
submodule pins each one moves, and runs one of them: a detached checkout with its submodules, then a restart. "Return
to latest" goes back onto the branch at origin's newest commit. docs/SOFTWARE_HISTORY.md has the design.

Reading (snapshot, plan) only runs git with --no-optional-locks and writes nothing. The jobs (refresh, checkout,
return) each run as their own process (`python -m bluepilot.system.software_history ACTION [COMMIT]`) as the
checkout's owner, like software_repair.py's, and hold its lock, so no repair, submodule sync or other History job
runs beside one. The last job is kept in /data/bp_history/job.json, outside the checkout, where the boot guard
(history_guard.py) also writes after a restart. Every job refuses to run while the car is on.

A checkout keeps the updater from undoing it: DisableUpdates is set (every version's updater honors it), the staged
update is removed, and the boot guard is installed in /data/continue.sh to take the comma back if the commit doesn't
start. A fetch that fails changes nothing; a checkout that fails goes back to the commit it was on.
"""
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

from openpilot.bluepilot.system import history_guard as hg
from openpilot.bluepilot.system import software_repair as sr
from openpilot.bluepilot.system.updated import submodules as sm

REFRESH, CHECKOUT, RETURN = hg.REFRESH, hg.CHECKOUT, hg.RETURN
ACTIONS = (REFRESH, CHECKOUT, RETURN)
RUNNING, DONE, FAILED = hg.RUNNING, hg.DONE, hg.FAILED
FETCHING, SUBMODULES, CHECKING_OUT, REBOOTING, BUILDING = hg.FETCHING, hg.SUBMODULES, hg.CHECKING_OUT, hg.REBOOTING, hg.BUILDING
PAGE = 25
MAX_PAGE = 50
SUBJECT_LIMIT = 160
TEXT_LIMIT = 200
FETCH_TIMEOUT = 180
SUBMODULE_TIMEOUT = 30 * 60
LFS_TIMEOUT = 15 * 60
LOCK_WAIT_S = 2.0
PANDA, OPENDBC, SAFETY = "panda", "opendbc_repo", "opendbc/safety"
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")
AGNOS_VERSION = re.compile(r'^\s*export\s+AGNOS_VERSION=["\']?([^"\'\s]+)', re.M)
LFS_POINTER = re.compile(r"\Aversion https://git-lfs\.github\.com/spec/v1\noid sha256:([0-9a-f]{64})\nsize ([0-9]+)\n\Z")
PARK_FIRST = "Park the comma and wait for it to go offroad."
BUSY = "A repair, submodule sync or History job is running."
NO_BRANCH = "The checkout isn't on a branch History knows."


class HistoryError(sr.RepairError):
  pass


# -- the device ----------------------------------------------------------------------------------------------------

class Device(sr.Device):
  """What a History job does outside the checkout. Tests replace it."""
  home = hg.HOME
  continue_sh = hg.CONTINUE

  def updates_disabled(self) -> bool:
    from openpilot.common.params import Params

    return Params().get_bool("DisableUpdates")

  def set_updates_disabled(self, value: bool) -> None:
    from openpilot.common.params import Params

    Params().put_bool("DisableUpdates", value, block=True)

  def python(self) -> str:
    """The interpreter continue.sh runs the guard with: this one, which runs openpilot."""
    return sys.executable if os.path.isabs(sys.executable) else "python3"

  def boot_id(self) -> str:
    try:
      return BOOT_ID.read_text().strip()
    except OSError:
      return ""


# -- git -----------------------------------------------------------------------------------------------------------

GIT_TIMEOUT = 120


def _run(base: Path, args: tuple, env: dict | None = None, timeout: float = GIT_TIMEOUT) -> subprocess.CompletedProcess:
  """git as the checkout's owner: the Companion service reads as root, and git refuses a repository root doesn't own.
  --no-optional-locks: a read must not rewrite an index (see submodules._git)."""
  options: dict = sm._as_owner(base)
  if options:
    options["env"] = {**(env or os.environ), "HOME": options["env"]["HOME"], "USER": options["env"]["USER"]}
  elif env is not None:
    options = {"env": env}
  return subprocess.run(["git", "--no-optional-locks", *args], cwd=base, capture_output=True, text=True, timeout=timeout,
                        check=False, **options)


def _git(base: Path, *args: str, env: dict | None = None, timeout: float = GIT_TIMEOUT) -> str:
  """Raises HistoryError, with the updater's words for a network failure."""
  try:
    result = _run(base, args, env, timeout)
  except subprocess.TimeoutExpired:
    raise HistoryError(f"git {args[0]} took longer than {int(timeout)} s") from None
  if result.returncode:
    from openpilot.bluepilot.system.updated.updated_bp import failure_reason

    raise HistoryError(failure_reason(result.stderr or result.stdout) or f"git {args[0]} failed")
  return result.stdout.strip()


def _ok(base: Path, *args: str) -> bool:
  try:
    return _run(base, args).returncode == 0
  except subprocess.TimeoutExpired:
    return False


def _rev(base: Path, ref: str) -> str:
  try:
    result = _run(base, ("rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}"))
  except subprocess.TimeoutExpired:
    return ""
  return result.stdout.strip() if result.returncode == 0 else ""


def _head(base: Path) -> str:
  return _rev(base, "HEAD")


def _pins_list(repo: Path, commit: str) -> list[tuple[str, str]]:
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
  result = _run(repo, ("config", "--blob", f"{commit}:.gitmodules", "--get-regexp", r"^submodule\..*\.(path|url)$"))
  paths: dict[str, str] = {}
  urls: dict[str, str] = {}
  for line in result.stdout.splitlines() if result.returncode == 0 else []:
    key, _, value = line.partition(" ")
    name, field = key.removeprefix("submodule.").rsplit(".", 1)
    (paths if field == "path" else urls)[name] = value
  return {path: urls[name] for name, path in paths.items() if name in urls and not urls[name].startswith(("./", "../"))}


def _lfs_changed(base: Path, a: str, b: str) -> list[str]:
  return [line for line in _git(base, "diff", "--name-only", a, b, "--", ":(attr:filter=lfs)").splitlines() if line]


def _have(base: Path, commit: str) -> bool:
  return _ok(base, "cat-file", "-e", f"{commit}^{{commit}}")


def _ancestor(base: Path, a: str, b: str) -> bool:
  return _ok(base, "merge-base", "--is-ancestor", a, b)


def branch_of(base: Path, record: dict | None) -> str:
  """The branch History lists: the one recorded when the comma left it, else the one checked out."""
  if record:
    return record["branch"]
  try:
    return _git(base, "symbolic-ref", "--quiet", "--short", "HEAD")
  except HistoryError:
    return ""


def tip_of(base: Path, branch: str) -> str:
  """origin's commit for the branch as last fetched, or the local branch's when that is ahead or apart from it."""
  if not branch:
    return ""
  remote, local = _rev(base, f"refs/remotes/origin/{branch}"), _rev(base, f"refs/heads/{branch}")
  if remote and (not local or _ancestor(base, local, remote)):
    return remote
  return local or remote


def destination(base: Path, branch: str, previous: str) -> str:
  """Where Return to latest goes: origin's newest commit, unless the commit before History is ahead of it or apart
  from it (a deploy by git push), when the local branch stays where it is."""
  remote = _rev(base, f"refs/remotes/origin/{branch}")
  if remote and (not previous or _ancestor(base, previous, remote)):
    return remote
  return _rev(base, f"refs/heads/{branch}") or previous


def describe(base: Path, commit: str) -> dict:
  out = _git(base, "show", "-s", "--format=%ct%x1f%s", commit)
  when, _, subject = out.partition("\x1f")
  return {"commit": commit, "subject": subject[:SUBJECT_LIMIT], "date": int(when) if when.isdigit() else 0}


def _declared_order(base: Path) -> dict[str, int]:
  return {path: i for i, (_, path, _) in enumerate(sm._declared(base))}


def page(base: Path, tip: str, offset: int = 0, limit: int = PAGE) -> tuple[list[dict], int]:
  """(commits, total): `limit` of the branch's own commits from `offset`, newest first, each with the submodule
  paths whose pins it moves against its first parent."""
  if not tip:
    return [], 0
  total = int(_git(base, "rev-list", "--first-parent", "--count", tip) or 0)
  out = _git(base, "log", "--first-parent", "--diff-merges=first-parent", "--raw", "--no-abbrev", "--no-renames",
             "--format=%x1e%H%x1f%ct%x1f%P%x1f%s", f"--skip={offset}", "-n", str(limit), tip)
  order = _declared_order(base)
  commits = []
  for chunk in out.split("\x1e"):
    lines = chunk.strip("\n").splitlines()
    if not lines:
      continue
    commit, when, parents, subject = (lines[0].split("\x1f", 3) + ["", "", ""])[:4]
    moved = []
    for raw in lines[1:]:
      meta, _, path = raw.partition("\t")
      modes = meta.lstrip(":").split(" ")[:2]
      if "160000" in modes and path not in moved:
        moved.append(path)
    moved.sort(key=lambda p: (order.get(p, len(order)), p))
    commits.append({"commit": commit, "date": int(when) if when.isdigit() else 0, "subject": subject[:SUBJECT_LIMIT],
                    "merge": len(parents.split()) > 1, "submodules": moved})
  return commits, total


def _pins(base: Path, commit: str) -> dict[str, str]:
  return dict(_pins_list(base, commit))


def agnos_version(base: Path, commit: str) -> str:
  try:
    m = AGNOS_VERSION.search(_git(base, "show", f"{commit}:launch_env.sh"))
  except sr.RepairError:
    return ""
  return m.group(1) if m else ""


# -- what has to hold before a job -------------------------------------------------------------------------------

def busy(base: Path) -> bool:
  return sr.busy(base)


# A few files marked LFS are committed as plain blobs (openpilot/common/tests/fixtures/*.npz). When git hashes them
# again, as after an updater reset in the same second as the index write, the LFS filter (lfs.py on the comma) turns
# them into pointers that don't match the commit, and a filter that can't run fails the status. So the status hashes
# the bytes as they are, the updater's way, and a large file whose bytes are what its pointer names isn't a change.
NO_LFS_FILTER = ("-c", "filter.lfs.clean=", "-c", "filter.lfs.smudge=", "-c", "filter.lfs.process=",
                 "-c", "filter.lfs.required=false")
POINTER_MAX = 200  # bytes: an LFS pointer is about 130


def _is_pointer_content(base: Path, path: str, blob: str) -> bool:
  """Whether the file at path is the large file the pointer blob names: its size and sha256."""
  try:
    if int(_git(base, "cat-file", "-s", blob)) > POINTER_MAX:
      return False
    m = LFS_POINTER.match(_git(base, "cat-file", "blob", blob) + "\n")
    if not m or (base / path).stat().st_size != int(m.group(2)):
      return False
    digest = hashlib.sha256()
    with open(base / path, "rb") as f:
      for chunk in iter(lambda: f.read(1 << 20), b""):
        digest.update(chunk)
    return digest.hexdigest() == m.group(1)
  except (sr.RepairError, ValueError, OSError):
    return False


def _changes(base: Path) -> list[str]:
  """Tracked files with changes (submodules apart), with the LFS filter off."""
  out = _git(base, *NO_LFS_FILTER, "status", "--porcelain=v2", "--untracked-files=no", "--ignore-submodules=all")
  changes = []
  for line in out.splitlines():
    kind, _, rest = line.partition(" ")
    if kind == "1":  # 1 XY sub mH mI mW hH hI path
      fields = rest.split(" ", 7)
      xy, index_blob, path = fields[0], fields[6], fields[7]
      if xy == ".M" and _is_pointer_content(base, path, index_blob):
        continue
      changes.append(path)
    elif kind == "2":  # 2 XY sub mH mI mW hH hI score path<TAB>orig
      changes.append(rest.split(" ", 8)[8].split("\t")[0])
    elif kind == "u":  # u XY sub m1 m2 m3 mW h1 h2 h3 path
      changes.append(rest.split(" ", 9)[9])
  return changes


def local_changes(base: Path) -> list[str]:
  """Tracked files with changes (submodules apart): a checkout would carry them along or stop on them."""
  return _changes(base)


def submodule_problems(base: Path, commit: str = "HEAD", prefix: str = "") -> list[str]:
  """Submodules (nested ones too) that aren't on the commit `commit` pins, or have changes."""
  problems = []
  for path, pinned in _pins_list(base, commit):
    sub = base / path
    name = f"{prefix}{path}"
    if not (sub / ".git").exists():
      continue  # not cloned: the update clones it, nothing is lost
    if _head(sub) != pinned:
      problems.append(f"{name} isn't on the commit the checkout pins")
      continue
    try:
      if _changes(sub):
        problems.append(f"{name} has changes")
        continue
    except sr.RepairError:
      problems.append(f"{name} can't be read")
      continue
    problems += submodule_problems(sub, pinned, f"{name}/")
  return problems


def missing_submodules(base: Path, commit: str) -> list[str]:
  """Submodules `commit` pins that this checkout has never cloned."""
  return [path for path, _ in _pins_list(base, commit) if not (base / path / ".git").exists()]


def fetch_pins(repo: Path, commit: str, env: dict, prefix: str = "") -> None:
  """Every submodule pin of `commit`, nested ones too, fetched into that submodule if it isn't there, from the URL
  `commit`'s .gitmodules gives it. A pin that can't be had stops here: nothing has changed yet."""
  urls = _urls(repo, commit)
  for path, pinned in _pins_list(repo, commit):
    sub = repo / path
    name = f"{prefix}{path}"
    if not (sub / ".git").exists():
      raise HistoryError(f"That commit needs {name}, which this checkout has never cloned")
    if not _have(sub, pinned):
      try:
        _git(sub, "fetch", "--no-tags", "-q", urls.get(path, "origin"), pinned, env=env, timeout=SUBMODULE_TIMEOUT)
      except sr.RepairError as e:
        raise HistoryError(f"Couldn't fetch {name} {hg.short(pinned)}: {e}") from None
      if not _have(sub, pinned):
        raise HistoryError(f"Couldn't fetch {name} {hg.short(pinned)}")
    fetch_pins(sub, pinned, env, f"{name}/")


def _pins_present(repo: Path, commit: str) -> bool:
  for path, pinned in _pins_list(repo, commit):
    sub = repo / path
    if not (sub / ".git").exists() or not _have(sub, pinned) or not _pins_present(sub, pinned):
      return False
  return True


def _lfs_store(base: Path) -> Path:
  return Path(_git(base, "rev-parse", "--path-format=absolute", "--git-common-dir")) / "lfs" / "objects"


def lfs_missing(base: Path, running: str, target: str) -> list[str]:
  """The target's large files that differ from the running commit's and aren't in the local LFS store."""
  store = _lfs_store(base)
  missing = []
  for path in _lfs_changed(base, running, target):
    try:
      m = LFS_POINTER.match(_git(base, "cat-file", "blob", f"{target}:{path}") + "\n")
    except sr.RepairError:
      continue  # removed at the target
    if m and not (store / m.group(1)[:2] / m.group(1)[2:4] / m.group(1)).is_file():
      missing.append(path)
  return missing


def prefetch_lfs(base: Path, target: str, env: dict) -> None:
  """Downloads the target's large files into the LFS store without touching the checkout: the LFS client's pull,
  run on a temporary index of the target. Its files stay pointers there; the store is what the checkout reads."""
  git_dir = Path(_git(base, "rev-parse", "--path-format=absolute", "--git-common-dir"))
  client = git_dir / "lfs.py" if (git_dir / "lfs.py").is_file() else base / "lfs.py"
  if not client.is_file():
    raise HistoryError("This checkout has no LFS client to download the commit's large files")
  index = git_dir / "bp-history-index"
  temp_env = {**env, "GIT_INDEX_FILE": str(index)}
  try:
    _git(base, "read-tree", target, env=temp_env)
    result = subprocess.run([sys.executable, str(client), "pull"], cwd=base, env=temp_env, capture_output=True, text=True,
                            timeout=LFS_TIMEOUT, check=False)
    if result.returncode:
      lines = (result.stderr or result.stdout).strip().splitlines()
      raise HistoryError(f"Couldn't download the commit's large files: {lines[-1][:160] if lines else 'lfs failed'}")
  except subprocess.TimeoutExpired:
    raise HistoryError("Downloading the commit's large files took too long") from None
  finally:
    index.unlink(missing_ok=True)


def lfs_pointers_left(base: Path, paths: list[str]) -> list[str]:
  left = []
  for path in paths:
    try:
      with open(base / path, "rb") as f:
        if f.read(40).startswith(b"version https://git-lfs"):
          left.append(path)
    except OSError:
      continue
  return left


def static_reason(base: Path, device: Device, branch: str) -> str | None:
  """Why no checkout can run on this comma at all, or None."""
  if not branch:
    return NO_BRANCH
  if sr.prebuilt(base):
    return "This build came prebuilt. History checks out builds that compile at each start."
  if not hg.hookable(device.continue_sh):
    return "This comma's start script (/data/continue.sh) can't take History's boot guard."
  return None


def _require(base: Path, device: Device, branch: str, guard: bool = True) -> None:
  """What a checkout (guard) or a return needs: parked, a known branch, no changes the switch would carry or lose."""
  if not device.offroad():
    raise HistoryError(PARK_FIRST)
  if reason := static_reason(base, device, branch) if guard else (None if branch else NO_BRANCH):
    raise HistoryError(reason)
  if changes := local_changes(base):
    more = f" and {len(changes) - 1} more" if len(changes) > 1 else ""
    raise HistoryError(f"The checkout has changes: {changes[0]}{more}. Commit or discard them first.")
  if problems := submodule_problems(base):
    raise HistoryError(f"{problems[0]}. Sync the submodules first.")


# -- reading -------------------------------------------------------------------------------------------------------

def _job_view(home: Path, base: Path, running: str, device: Device) -> dict | None:
  job = hg.read_job(home)
  if job is None:
    return None
  view = {key: job.get(key) for key in ("action", "state", "phase")}
  view.update({"step": str(job.get("step") or "")[:TEXT_LIMIT], "error": str(job.get("error") or "")[:TEXT_LIMIT],
               "target": job["target"] if hg.is_commit(job.get("target")) else "",
               "started": job.get("started") if type(job.get("started")) in (int, float) else None,
               "finished": job.get("finished") if type(job.get("finished")) in (int, float) else None})
  if view["state"] == RUNNING:
    restarted = job.get("boot") and job.get("boot") != device.boot_id()
    if view["phase"] in (REBOOTING, BUILDING) and restarted:
      # this runs on a comma that has started since: on the target, the job is done
      if view["target"] and running == view["target"]:
        note = str(job.get("note") or "")
        view.update(state=DONE, phase=DONE, step=(f"Running {hg.short(running)}" + (f". {note}" if note else ""))[:TEXT_LIMIT])
      else:
        view.update(state=FAILED, phase=FAILED, error=f"The comma started on {hg.short(running)}, not {hg.short(str(view['target']))}")
    elif view["phase"] not in (REBOOTING, BUILDING) and not sr._locked(base):
      view.update(state=FAILED, phase=FAILED, error=view["error"] or "The job stopped before it finished")
  return view


def availability(base: Path, device: Device, branch: str, record: dict | None, running: str) -> dict:
  """{action: reason or None}. A reason means the action is unavailable now."""
  if not device.offroad():
    return dict.fromkeys(ACTIONS, PARK_FIRST)
  if busy(base):
    return dict.fromkeys(ACTIONS, BUSY)
  on_branch = bool(branch) and _rev(base, "HEAD") == _rev(base, f"refs/heads/{branch}") and not record
  return {
    REFRESH: None if branch else NO_BRANCH,
    CHECKOUT: static_reason(base, device, branch),
    RETURN: None if branch and (record or not on_branch) else "The comma runs the branch already.",
  }


def snapshot(base: Path | None = None, device: Device | None = None, offset: int = 0, limit: int = PAGE) -> dict:
  base, device = base or sm._basedir(), device or Device()
  record = hg.read_record(device.home)
  branch = branch_of(base, record)
  running = _head(base)
  tip = tip_of(base, branch)
  limit = max(1, min(limit, MAX_PAGE))
  try:
    commits, total = page(base, tip or running, max(0, offset), limit)
  except sr.RepairError:
    commits, total = [], 0
  previous = record["previous"] if record else ""
  for c in commits:
    c["running"] = c["commit"] == running
    c["previous"] = c["commit"] == previous
  detached = not _ok(base, "symbolic-ref", "--quiet", "HEAD")
  return {
    "revision": 1,
    "branch": branch,
    "running": {"commit": running, "detached": detached},
    "tip": tip,
    "offset": max(0, offset), "limit": limit, "total": total,
    "commits": commits,
    "rollback": {key: record[key] for key in ("target", "previous", "started", "confirmed", "boots", "updatesWereOff")}
                if record else None,
    "job": _job_view(device.home, base, running, device),
    "updatesDisabled": device.updates_disabled(),
    "actions": availability(base, device, branch, record, running),
  }


def _panda(base: Path, before: dict[str, str], after: dict[str, str]) -> tuple[str, str]:
  """Whether the panda firmware the target builds differs: ("reflash" | "unchanged" | "unknown", why)."""
  if before.get(PANDA) != after.get(PANDA):
    return "reflash", "The panda submodule moves"
  a, b = before.get(OPENDBC), after.get(OPENDBC)
  if a == b:
    return "unchanged", "Neither panda nor opendbc's safety code changes"
  repo = base / OPENDBC
  if not a or not b or not _have(repo, a) or not _have(repo, b):
    return "unknown", "opendbc's commit isn't here yet; the checkout fetches it"
  changed = not _ok(repo, "diff", "--quiet", a, b, "--", SAFETY)
  return ("reflash", "opendbc's safety code changes") if changed else ("unchanged", "opendbc moves, its safety code doesn't")


def _plan(base: Path, running: str, target: str, notes: list[str]) -> dict:
  before, after = _pins(base, running), _pins(base, target)
  order = _declared_order(base)
  moved = sorted((p for p in set(before) | set(after) if before.get(p) != after.get(p)),
                 key=lambda p: (order.get(p, len(order)), p))
  if target == running:
    direction = "same"
  elif _ancestor(base, target, running):
    direction = "older"
  elif _ancestor(base, running, target):
    direction = "newer"
  else:
    direction = "older" if describe(base, target)["date"] < describe(base, running)["date"] else "newer"
  older, newer = (target, running) if direction == "older" else (running, target)
  commits = int(_git(base, "rev-list", "--first-parent", "--count", f"{older}..{newer}") or 0)
  panda, why = _panda(base, before, after)
  try:
    lfs = bool(lfs_missing(base, running, target))
  except sr.RepairError:
    lfs = False
  return {
    "from": describe(base, running), "to": describe(base, target), "direction": direction, "commits": commits,
    "submodules": [{"path": p, "from": before.get(p, ""), "to": after.get(p, "")} for p in moved],
    "panda": panda, "pandaReason": why, "fetch": lfs or not _pins_present(base, target), "notes": notes,
  }


def plan(target: str, base: Path | None = None, device: Device | None = None) -> dict:
  """What checking out `target` changes, for the confirmation. Raises HistoryError with the reason it can't."""
  base, device = base or sm._basedir(), device or Device()
  if not hg.is_commit(target):
    raise HistoryError("That isn't a commit")
  record = hg.read_record(device.home)
  branch = branch_of(base, record)
  _require(base, device, branch)
  if busy(base):
    raise HistoryError(BUSY)
  running = _head(base)
  if target == running:
    raise HistoryError("The comma runs that commit already.")
  if not _have(base, target):
    raise HistoryError("That commit isn't on the comma. Check origin first.")
  tip, local = tip_of(base, branch), _rev(base, f"refs/heads/{branch}")
  if not (tip and _ancestor(base, target, tip)) and not (local and _ancestor(base, target, local)):
    raise HistoryError(f"That commit isn't on {branch}.")
  if (want := agnos_version(base, target)) and (have := agnos_version(base, running)) and want != have:
    raise HistoryError(f"That commit needs AGNOS {want}; this comma runs {have}.")
  if missing := missing_submodules(base, target):
    raise HistoryError(f"That commit needs {missing[0]}, which this checkout has never cloned.")
  previous = record["previous"] if record else running
  if record and target == record["previous"]:
    notes = [f"This is the commit before History: the comma goes back onto {branch} and updates go back on"
             + (" as they were." if not record["updatesWereOff"] else ", off as they were.")]
  else:
    notes = ["Updates stay off until you return to the latest commit.",
             f"The comma restarts and builds {hg.short(target)}. That takes a few minutes.",
             f"If it doesn't start after {hg.MAX_FAILED_STARTS} tries, the comma goes back to {hg.short(previous)} on its own."]
  return _plan(base, running, target, notes)


def return_plan(base: Path | None = None, device: Device | None = None) -> dict:
  base, device = base or sm._basedir(), device or Device()
  record = hg.read_record(device.home)
  branch = branch_of(base, record)
  _require(base, device, branch, guard=False)
  if busy(base):
    raise HistoryError(BUSY)
  running = _head(base)
  previous = record["previous"] if record else _rev(base, f"refs/heads/{branch}")
  if not record and running == previous:
    raise HistoryError("The comma runs the branch already.")
  dest = destination(base, branch, previous) or previous
  notes = [f"The comma asks origin for {branch} first and goes to its newest commit, which may be newer than this one.",
           f"If origin can't be reached it goes back to {hg.short(previous)}, the commit before History."]
  if record:
    notes.append("Updates go back " + ("off, as they were." if record["updatesWereOff"] else "on."))
  return _plan(base, running, dest, notes)


# -- jobs ----------------------------------------------------------------------------------------------------------

def start(action: str, commit: str = "", base: Path | None = None) -> None:
  """Starts a job in the background as the checkout's owner."""
  base = base or sm._basedir()
  if action not in ACTIONS:
    raise ValueError("Unknown History action")
  if action == CHECKOUT and not hg.is_commit(commit):
    raise ValueError("Checkout needs the commit to check out")
  if busy(base):
    raise sr.Busy(BUSY)
  subprocess.Popen([sys.executable, "-m", "bluepilot.system.software_history", action, *([commit] if commit else [])],
                   cwd=base, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                   start_new_session=True, **sm._as_owner(base))


class Job:
  def __init__(self, action: str, base: Path, device: Device):
    self.action, self.base, self.device = action, base, device
    self.state = {"action": action, "state": RUNNING, "phase": FETCHING, "step": "", "target": "", "started": hg.now(),
                  "finished": None, "error": ""}

  def write(self) -> None:
    hg.write_job(self.device.home, self.state)

  def phase(self, phase: str, step: str) -> None:
    self.state.update(phase=phase, step=step)
    self.write()

  def step(self, text: str) -> None:
    self.state["step"] = text
    self.write()

  def _fetch_branch(self, branch: str) -> None:
    _git(self.base, "fetch", "--no-tags", "--no-recurse-submodules", "origin",
         f"+refs/heads/{branch}:refs/remotes/origin/{branch}", env=sr._network_env(self.base), timeout=FETCH_TIMEOUT)

  def refresh(self) -> None:
    branch = branch_of(self.base, hg.read_record(self.device.home))
    if not branch:
      raise HistoryError(NO_BRANCH)
    self.phase(FETCHING, f"Asking origin for {branch}")
    self._fetch_branch(branch)
    self.state["target"] = _rev(self.base, f"refs/remotes/origin/{branch}")
    self.step(f"origin's {branch} is at {hg.short(self.state['target'])}")

  def _install_guard(self) -> None:
    home = self.device.home
    home.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(hg.__file__, home / hg.GUARD)
    hg.install_hook(hg.hook_line(home, self.device.python()), self.device.continue_sh)

  def _lfs(self, running: str, target: str) -> None:
    changed = _lfs_changed(self.base, running, target)
    if changed and lfs_pointers_left(self.base, changed):
      self.step("Writing the large files")
      hg.lfs_pull(self.base, LFS_TIMEOUT)
      if left := lfs_pointers_left(self.base, changed):
        raise HistoryError(f"{left[0]} is still an LFS pointer")

  def _prepare(self, running: str, target: str, env: dict) -> None:
    """The network: every submodule pin and large file of the target, before anything changes."""
    self.phase(SUBMODULES, "Fetching the submodules' commits")
    fetch_pins(self.base, target, env)
    if missing := lfs_missing(self.base, running, target):
      self.step(f"Downloading {len(missing)} large file{'s' * (len(missing) != 1)}")
      prefetch_lfs(self.base, target, env)
      if lfs_missing(self.base, running, target):
        raise HistoryError("The commit's large files didn't all download")

  def _switch(self, running: str, target: str, branch: str, env: dict, attach: bool) -> None:
    """Checks out target (on the branch when attach), submodules and large files; on any failure, back to running."""
    was_ref = _rev(self.base, f"refs/heads/{branch}")
    with self.device.updater_stopped():
      self.step("Removing the downloaded update")
      self.device.clear_staging(self.base)
      self.step(f"Checking out {hg.short(target)}")
      try:
        if attach:
          _git(self.base, "checkout", "-q", "-B", branch, target)
          _git(self.base, "branch", "-q", f"--set-upstream-to=origin/{branch}")
        else:
          _git(self.base, "checkout", "-q", "--detach", target)
        self.step("Syncing submodules")
        _git(self.base, "submodule", "sync", "-q", "--recursive")
        _git(self.base, "submodule", "update", "-q", "--init", "--recursive", env=env, timeout=SUBMODULE_TIMEOUT)
        self._lfs(running, target)
      except (sr.RepairError, hg.GuardError, OSError) as error:
        self.step(f"Going back to {hg.short(running)}")
        try:
          hg.git(self.base, "checkout", "-q", "-f", "--detach", running)
          if was_ref and _rev(self.base, f"refs/heads/{branch}") != was_ref:
            hg.git(self.base, "branch", "-q", "-f", branch, was_ref)  # a checkout -B that got that far
          hg.attach(self.base, branch if was_ref == running else "", running, submodule_timeout=SUBMODULE_TIMEOUT,
                    lfs_timeout=LFS_TIMEOUT)
        except hg.GuardError as back:
          raise HistoryError(f"{error}. Going back to {hg.short(running)} failed too: {back}") from None
        raise HistoryError(f"{error}. The comma stays on {hg.short(running)}") from None

  def _reboot(self) -> None:
    note = self.state.get("note")
    self.state.update(phase=REBOOTING, step="Restarting" + (f". {note}" if note else ""), boot=self.device.boot_id())
    self.write()
    self.device.reboot()

  def checkout(self, target: str) -> None:
    home = self.device.home
    record = hg.read_record(home)
    branch = branch_of(self.base, record)
    self.state["target"] = target
    self.phase(FETCHING, f"Checking {hg.short(target)}")
    _require(self.base, self.device, branch)
    running = _head(self.base)
    if target == running:
      raise HistoryError("The comma runs that commit already.")
    if record and target == record["previous"] and _rev(self.base, f"refs/heads/{branch}") == target:
      self.state["action"] = RETURN
      return self.return_(fetch=False)
    if not _have(self.base, target):
      self.step(f"Asking origin for {branch}")
      self._fetch_branch(branch)
    if not _have(self.base, target):
      raise HistoryError(f"{hg.short(target)} isn't on origin's {branch}.")
    tip = tip_of(self.base, branch)
    local = _rev(self.base, f"refs/heads/{branch}")
    if not (tip and _ancestor(self.base, target, tip)) and not (local and _ancestor(self.base, target, local)):
      raise HistoryError(f"{hg.short(target)} isn't on {branch}.")
    if (want := agnos_version(self.base, target)) and (have := agnos_version(self.base, running)) and want != have:
      raise HistoryError(f"That commit needs AGNOS {want}; this comma runs {have}.")
    env = sr._network_env(self.base)
    self._prepare(running, target, env)

    updates_off = self.device.updates_disabled()
    new = dict(record) if record else {"version": hg.VERSION, "branch": branch, "previous": running,
                                       "updatesWereOff": updates_off}
    new.update(target=target, started=hg.now(), boots=0, confirmed=False)
    try:
      self.phase(CHECKING_OUT, "Pausing updates")
      hg.write_record(home, new)
      self._install_guard()
      self.device.set_updates_disabled(True)
      self._switch(running, target, branch, env, attach=False)
    except BaseException:
      # back as it was: the old record (an earlier commit already running), or none
      if record:
        hg.write_record(home, record)
      else:
        hg.clear_record(home)
        try:
          hg.remove_hook(self.device.continue_sh)
        except (OSError, hg.GuardError):
          pass  # an inert line: the guard finds no record and removes it at the next start
        self.device.set_updates_disabled(updates_off)
      raise
    self._reboot()

  def return_(self, fetch: bool = True) -> None:
    home = self.device.home
    record = hg.read_record(home)
    branch = branch_of(self.base, record)
    _require(self.base, self.device, branch, guard=False)
    running = _head(self.base)
    previous = record["previous"] if record else _rev(self.base, f"refs/heads/{branch}")
    if not record and running == previous:
      raise HistoryError("The comma runs the branch already.")
    env = sr._network_env(self.base)
    dest, why = previous, ""
    if fetch:
      self.phase(FETCHING, f"Asking origin for {branch}")
      try:
        self._fetch_branch(branch)
        dest = destination(self.base, branch, previous) or previous
      except sr.RepairError as e:
        why = f"Origin couldn't be reached ({e}): back on {hg.short(previous)}, the commit before History."
    if dest != previous and (want := agnos_version(self.base, dest)) and want != agnos_version(self.base, previous):
      why, dest = f"origin's newest commit needs AGNOS {want}: back on {hg.short(previous)}; the updater takes it from there.", previous
    self.state["target"] = dest
    if dest != previous:
      try:
        self._prepare(running, dest, env)
      except sr.RepairError as e:
        why, dest = f"{e}: back on {hg.short(previous)}, the commit before History.", previous
        self.state["target"] = dest
    self.phase(CHECKING_OUT, f"Returning to {hg.short(dest)}")
    self._switch(running, dest, branch, env, attach=True)
    if record:
      self.device.set_updates_disabled(record["updatesWereOff"])
    hg.clear_record(home)
    hg.remove_hook(self.device.continue_sh)
    if why:
      self.state["note"] = why[:TEXT_LIMIT]
    self._reboot()

  def run(self, arg: str = "") -> int:
    try:
      if not self.device.offroad():
        raise HistoryError(PARK_FIRST)
      if sm._locked(self.base):  # a submodule sync that started first
        raise HistoryError("A submodule sync is running")
      if self.action == REFRESH:
        self.refresh()
        self.state.update(state=DONE, phase=DONE, finished=hg.now())
      elif self.action == CHECKOUT:
        self.checkout(arg)  # ends RUNNING in the rebooting phase: the restart, and then the guard, finish it
      else:
        self.return_()
    except (sr.RepairError, hg.GuardError, OSError, subprocess.SubprocessError) as error:
      self.state.update(state=FAILED, phase=FAILED, finished=hg.now(), error=(str(error) or type(error).__name__)[:TEXT_LIMIT])
    self.write()
    return 0 if self.state["state"] != FAILED else 1


def run(action: str, arg: str = "", base: Path | None = None, device: Device | None = None) -> int:
  base = base or sm._basedir()
  with open(sr._lock_path(base), "a") as lock:
    if not sm.take(lock, LOCK_WAIT_S):
      return 1  # whoever holds the lock runs; start() refuses while it does
    return Job(action, base, device or Device()).run(arg)


if __name__ == "__main__":
  if len(sys.argv) in (2, 3) and sys.argv[1] in ACTIONS:
    sys.exit(run(sys.argv[1], sys.argv[2] if len(sys.argv) == 3 else ""))
  print(json.dumps(snapshot(), indent=2))
