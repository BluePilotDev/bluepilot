#!/usr/bin/env python3
"""BluePilot: Software History's boot guard, and the record History keeps while the comma runs an earlier commit.

The earlier commit is usually older than History, so nothing in it knows the record. What must work on any commit
runs outside the checkout: History copies this file to /data/bp_history/guard.py and adds one line to
/data/continue.sh, which AGNOS runs at every start before openpilot's launch scripts. At each start, with a record:

- HEAD isn't the target: the rollback is over (the checkout was changed another way). DisableUpdates goes back to
  what it was, the record and the line go.
- DisableUpdates is off, or /data/bp_history/return exists: a return was asked for (on any version, Software >
  Disable Updates is the way back). The branch is checked out at the commit before History, with its submodules.
- GitCommit is the target: the target's manager has started (the manager writes it after the build), so the target
  builds. Marked, nothing more.
- Otherwise the start is counted. After MAX_FAILED_STARTS starts without the target's manager (a build that failed
  stays on its error screen until the comma restarts), the guard goes back to the commit before History.

Standard library only, params read and written as files: it runs before the checkout's Python is known to work, and
the same file serves whatever commit is checked out. software_history.py imports it for the record and the line.
"""
from __future__ import annotations

import json
import os
import shlex
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HOME = Path("/data/bp_history")
BASEDIR = Path("/data/openpilot")
CONTINUE = Path("/data/continue.sh")
PARAMS = Path("/data/params/d")
RECORD, JOB, RETURN_FLAG, GUARD, LOG = "rollback.json", "job.json", "return", "guard.py", "guard.log"
MARK = "# bp-history"
GUARD_TIMEOUT = 300  # continue.sh's limit for the whole guard; the git steps below fit inside it
GIT_TIMEOUT = 60
SUBMODULE_TIMEOUT = 150
LFS_TIMEOUT = 60
MAX_FAILED_STARTS = 2
VERSION = 1
LOG_LIMIT = 256 * 1024

# job.json, shared with software_history.py
REFRESH, CHECKOUT, RETURN = "refresh", "checkout", "return"
RUNNING, DONE, FAILED = "running", "done", "failed"
FETCHING, SUBMODULES, CHECKING_OUT, REBOOTING, BUILDING = "fetching", "submodules", "checkout", "rebooting", "building"
PHASES = (FETCHING, SUBMODULES, CHECKING_OUT, REBOOTING, BUILDING, DONE, FAILED)


class GuardError(Exception):
  pass


def is_commit(value) -> bool:
  return isinstance(value, str) and len(value) == 40 and all(c in "0123456789abcdef" for c in value)


def short(commit: str) -> str:
  return commit[:7] if isinstance(commit, str) else ""


def now() -> float:
  """The wall clock: the record's and the job's times are shown as dates and kept across restarts, not durations."""
  return time.time()  # noqa: TID251


# -- files ---------------------------------------------------------------------------------------------------------

def write_atomic(path: Path, text: str, mode: int | None = None) -> None:
  """path's new content, whole or not at all: a temporary file beside it, synced, then renamed over it."""
  path.parent.mkdir(parents=True, exist_ok=True)
  fd, temp = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
  try:
    with os.fdopen(fd, "w") as f:
      f.write(text)
      f.flush()
      os.fsync(f.fileno())
    if mode is not None:
      os.chmod(temp, mode)
    os.replace(temp, path)
  except BaseException:
    Path(temp).unlink(missing_ok=True)
    raise


def read_json(path: Path):
  try:
    return json.loads(path.read_text())
  except (OSError, ValueError):
    return None


def read_record(home: Path = HOME) -> dict | None:
  """The rollback record, or None when there is none or it isn't one."""
  data = read_json(home / RECORD)
  if (not isinstance(data, dict) or data.get("version") != VERSION or not isinstance(data.get("branch"), str)
      or not is_commit(data.get("previous")) or not is_commit(data.get("target"))):
    return None
  boots = data.get("boots")
  return {
    "version": VERSION, "branch": data["branch"], "previous": data["previous"], "target": data["target"],
    "started": data["started"] if type(data.get("started")) in (int, float) else 0.0,
    "updatesWereOff": data.get("updatesWereOff") is True,
    "boots": boots if type(boots) is int and boots >= 0 else 0,
    "confirmed": data.get("confirmed") is True,
  }


def write_record(home: Path, record: dict) -> None:
  write_atomic(home / RECORD, json.dumps(record, separators=(",", ":")))


def clear_record(home: Path) -> None:
  (home / RECORD).unlink(missing_ok=True)
  (home / RETURN_FLAG).unlink(missing_ok=True)


def read_job(home: Path = HOME) -> dict | None:
  data = read_json(home / JOB)
  if not isinstance(data, dict) or data.get("action") not in (REFRESH, CHECKOUT, RETURN):
    return None
  if data.get("state") not in (RUNNING, DONE, FAILED) or data.get("phase") not in PHASES:
    return None
  return data


def write_job(home: Path, job: dict) -> None:
  write_atomic(home / JOB, json.dumps(job, separators=(",", ":")))


# -- params, as files ----------------------------------------------------------------------------------------------

def read_param(params: Path, key: str) -> str | None:
  try:
    return (params / key).read_bytes().decode("utf-8", "replace").strip()
  except OSError:
    return None


def put_bool(params: Path, key: str, value: bool) -> None:
  write_atomic(params.resolve() / key, "1" if value else "0")


# -- continue.sh ---------------------------------------------------------------------------------------------------

def hook_line(home: Path = HOME, python: str = "python3") -> str:
  guard, log = shlex.quote(str(home / GUARD)), shlex.quote(str(home / LOG))
  return f"[ -f {guard} ] && timeout {GUARD_TIMEOUT} {shlex.quote(python)} {guard} >> {log} 2>&1 || true  {MARK}"


def _replace_script(path: Path, text: str) -> None:
  """continue.sh's new text, checked by bash -n first. Renamed into place: a running bash keeps reading the old one."""
  fd, temp = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
  try:
    with os.fdopen(fd, "w") as f:
      f.write(text)
      f.flush()
      os.fsync(f.fileno())
    os.chmod(temp, path.stat().st_mode & 0o7777)
    check = subprocess.run(["bash", "-n", temp], capture_output=True, text=True, timeout=10, check=False)
    if check.returncode:
      raise GuardError(f"The new start script doesn't parse: {(check.stderr or '').strip()[:160]}")
    os.replace(temp, path)
  except BaseException:
    Path(temp).unlink(missing_ok=True)
    raise


def hookable(path: Path = CONTINUE) -> bool:
  """continue.sh exists and has an exec line for the guard's line to go before."""
  try:
    return any(line.lstrip().startswith("exec ") for line in path.read_text().splitlines())
  except OSError:
    return False


def install_hook(line: str, path: Path = CONTINUE) -> bool:
  """Puts the guard's line before continue.sh's first exec, replacing an earlier one. True when it changed the file."""
  try:
    text = path.read_text()
  except OSError as e:
    raise GuardError("This comma has no start script (/data/continue.sh) for History's boot guard") from e
  lines = [x for x in text.splitlines(keepends=True) if MARK not in x]
  at = next((i for i, x in enumerate(lines) if x.lstrip().startswith("exec ")), None)
  if at is None:
    raise GuardError("The comma's start script (/data/continue.sh) has no exec line for History's boot guard")
  new = "".join(lines[:at] + [line + "\n"] + lines[at:])
  if new == text:
    return False
  _replace_script(path, new)
  return True


def remove_hook(path: Path = CONTINUE) -> bool:
  try:
    text = path.read_text()
  except OSError:
    return False
  new = "".join(x for x in text.splitlines(keepends=True) if MARK not in x)
  if new == text:
    return False
  _replace_script(path, new)
  return True


# -- git -----------------------------------------------------------------------------------------------------------

def git(base: Path, *args: str, timeout: float = GIT_TIMEOUT) -> str:
  try:
    result = subprocess.run(["git", *args], cwd=base, capture_output=True, text=True, timeout=timeout, check=False,
                            env={**os.environ, "GIT_TERMINAL_PROMPT": "0"})
  except subprocess.TimeoutExpired:
    raise GuardError(f"git {args[0]} took longer than {int(timeout)} s") from None
  if result.returncode:
    lines = (result.stderr or result.stdout).strip().splitlines()
    raise GuardError(lines[-1][:200] if lines else f"git {args[0]} failed")
  return result.stdout.strip()


def head(base: Path) -> str:
  try:
    return git(base, "rev-parse", "HEAD")
  except GuardError:
    return ""


def rev(base: Path, ref: str) -> str:
  try:
    return git(base, "rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}")
  except GuardError:
    return ""


def lfs_paths_changed(base: Path, a: str, b: str) -> list[str]:
  """The large-file (LFS) paths whose content differs between commits a and b."""
  out = git(base, "diff", "--name-only", a, b, "--", ":(attr:filter=lfs)")
  return [line for line in out.splitlines() if line]


def lfs_pull(base: Path, timeout: float) -> None:
  """Turns the checkout's LFS pointers into their files, as the updater does after a checkout: the checkout's own
  client, else git-lfs."""
  script = base / "tools" / "lfs.sh"
  command = [str(script), "pull"] if script.is_file() else ["git", "lfs", "pull"]
  try:
    result = subprocess.run(command, cwd=base, capture_output=True, text=True, timeout=timeout, check=False)
  except (OSError, subprocess.TimeoutExpired) as e:
    raise GuardError(f"The large files didn't download: {e}") from None
  if result.returncode:
    lines = (result.stderr or result.stdout).strip().splitlines()
    raise GuardError(f"The large files didn't download: {lines[-1][:160] if lines else 'lfs failed'}")


def attach(base: Path, branch: str, commit: str, submodule_timeout: float = SUBMODULE_TIMEOUT,
           lfs_timeout: float = LFS_TIMEOUT) -> None:
  """Checks out `commit` on `branch` (detached when the branch is somewhere else), forced, with its submodules and
  large files. For going back to a commit that was checked out before: everything it needs is here."""
  was = head(base)
  if branch and rev(base, f"refs/heads/{branch}") == commit:
    git(base, "checkout", "-q", "-f", branch)
  else:
    git(base, "checkout", "-q", "-f", "--detach", commit)
  git(base, "submodule", "sync", "-q", "--recursive")
  git(base, "submodule", "update", "-q", "--init", "--recursive", "--force", timeout=submodule_timeout)
  if was and was != commit and lfs_paths_changed(base, was, commit):
    lfs_pull(base, lfs_timeout)


# -- the guard -----------------------------------------------------------------------------------------------------

def _log(message: str) -> None:
  print(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {message}", flush=True)


def _finish(home: Path, continue_sh: Path) -> None:
  clear_record(home)
  try:
    remove_hook(continue_sh)
  except (OSError, GuardError) as e:
    _log(f"couldn't remove the guard's line: {e}")


def _job_update(home: Path, record: dict, **fields) -> None:
  job = read_job(home) or {"action": CHECKOUT, "state": RUNNING, "phase": BUILDING, "step": "", "target": record["target"],
                           "started": record["started"], "finished": None, "error": ""}
  job.update(fields)
  try:
    write_job(home, job)
  except OSError as e:
    _log(f"couldn't write the job: {e}")


def _restore_updates(params: Path, off: bool) -> None:
  try:
    put_bool(params, "DisableUpdates", off)
  except OSError as e:
    _log(f"couldn't set DisableUpdates: {e}")


def _go_back(home: Path, base: Path, record: dict, *, action: str, why: str, failed: bool) -> bool:
  """Back to the commit before History. False when that failed: the record stays, and the next start tries again."""
  previous = record["previous"]
  _log(f"{why}: back to {record['branch'] or 'detached'} {short(previous)}")
  ok = True
  try:
    attach(base, record["branch"], previous)
    error = why if failed else ""
    state, phase = (FAILED, FAILED) if failed else (DONE, DONE)
    step = f"Back on {short(previous)}"
  except GuardError as e:
    ok = False
    error, state, phase, step = f"{why}; going back to {short(previous)} failed: {e}", FAILED, FAILED, "Going back failed"
    _log(error)
  if action == RETURN:
    try:
      write_job(home, {"action": RETURN, "state": state, "phase": phase, "step": step, "target": previous,
                       "started": now(), "finished": now(), "error": error})
    except OSError:
      pass
  else:
    _job_update(home, record, state=state, phase=phase, step=step, finished=now(), error=error)
  return ok


def run(home: Path = HOME, base: Path = BASEDIR, continue_sh: Path = CONTINUE, params: Path = PARAMS) -> str:
  """One start's check. Returns what it did, for the log and the tests."""
  record = read_record(home)
  if record is None:
    if (home / RECORD).exists():
      _log("unreadable record: removed, with the guard's line")
    _finish(home, continue_sh)
    return "no record"
  target, previous = record["target"], record["previous"]
  running = head(base)
  if running != target:
    _log(f"running {short(running)}, not the target {short(target)}: the rollback is over")
    _restore_updates(params, record["updatesWereOff"])
    _finish(home, continue_sh)
    job = read_job(home)
    if job and job.get("state") == RUNNING and job.get("target") == target:
      _job_update(home, record, state=FAILED, phase=FAILED, finished=now(),
                  error=f"The comma started on {short(running)}, not {short(target)}")
    return "over"
  if read_param(params, "DisableUpdates") != "1":
    if not _go_back(home, base, record, action=RETURN, why="Updates were turned back on", failed=False):
      return "return failed"
    _finish(home, continue_sh)  # DisableUpdates stays as the user set it
    return "returned"
  if (home / RETURN_FLAG).exists():
    if not _go_back(home, base, record, action=RETURN, why="A return was asked for", failed=False):
      return "return failed"
    _restore_updates(params, record["updatesWereOff"])
    _finish(home, continue_sh)
    return "returned"
  started = read_param(params, "GitCommit") or ""
  if len(started) >= 7 and target.startswith(started[:40]):
    if not record["confirmed"]:
      record["confirmed"] = True
      write_record(home, record)
      _log(f"{short(target)} has started")
    job = read_job(home)
    if job and job.get("state") == RUNNING and job.get("target") == target:
      _job_update(home, record, state=DONE, phase=DONE, step=f"Running {short(target)}", finished=now())
    return "started"
  if record["confirmed"]:
    return "started"
  record["boots"] += 1
  write_record(home, record)
  if record["boots"] > MAX_FAILED_STARTS:
    why = f"{short(target)} didn't start after {MAX_FAILED_STARTS} tries"
    if not _go_back(home, base, record, action=CHECKOUT, why=why, failed=True):
      return "turn back failed"
    _restore_updates(params, record["updatesWereOff"])
    _finish(home, continue_sh)
    return "turned back"
  job = read_job(home)
  if job and job.get("state") == RUNNING and job.get("target") == target:
    _job_update(home, record, phase=BUILDING, step=f"Building {short(target)} (start {record['boots']})")
  _log(f"start {record['boots']} of {short(target)}, {short(previous)} before it")
  return "building"


def _trim_log(home: Path) -> None:
  log = home / LOG
  try:
    if log.stat().st_size > LOG_LIMIT:
      data = log.read_bytes()[-LOG_LIMIT // 2:]
      log.write_bytes(data)
  except OSError:
    pass


def main() -> int:
  _trim_log(HOME)
  try:
    _log(run())
  except Exception as e:  # the start goes on whatever happens here
    _log(f"guard failed: {type(e).__name__}: {e}")
  return 0


if __name__ == "__main__":
  sys.exit(main())
