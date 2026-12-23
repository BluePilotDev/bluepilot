"""
BluePilot: the stock updater (openpilot/system/updated/updated.py), run through this wrapper.

The stock loop, overlay and install path run unchanged: main() hands off to the stock main(). Around it:

- Status and history (status.py): each phase the stock updater goes through (its git commands, the large files, the
  AGNOS download, the copy that is swapped in), with git fetch's own progress, the last check's result against origin
  and the last failure's reason.
- A leftover updater holding the overlay lock (one that outlived the manager that started it, as a tmux restart can
  leave it) is stopped first. The stock updater would otherwise raise "couldn't get overlay lock" and never run.
- A local build is kept: when origin's commit for the branch is older than the running build (an ancestor of it) and
  the running build didn't come from origin (it isn't in origin/<branch>, as after a deploy by git push), origin's
  commit is not an update. The stock updater would download it and the next start would install it over the newer
  build. A build installed from origin still follows origin, a rollback included.
- File ownership is repaired: the stock updater runs as comma and cleans the staging overlay with git clean, which
  can't remove a file in a folder another user (root) owns. Before each attempt, anything in the checkout that isn't
  the updater's own is given back to it (sudo, as the stock updater mounts the overlay), the overlay is taken down
  first and the stock path makes it again. Upstream writes nothing into the checkout as root; a BluePilot process
  run as root once did (Python bytecode), and every update failed until the folder was removed by hand.

- Git never waits forever or for a person: no prompts (an SSH key or password it doesn't have fails at once), ssh
  gives up on a connection that stops answering, an HTTPS transfer that stalls is dropped, and asking origin what it
  has (ls-remote) is limited to LS_REMOTE_TIMEOUT. The stock updater sets none of these, so one stalled connection
  left it "checking" until TCP gave up.
- Each failure is named (failure_reason): an SSH key origin refuses, no DNS, origin not answering, a branch origin
  doesn't have, and so on, shown in the Software panel and the history instead of git's last line.
- The check asks origin (ask_origin). The stock check lists branches with a bare `git ls-remote --heads`, which asks
  the checkout branch's upstream remote, while its fetch is always `git fetch origin <branch>`. A branch that tracks
  another remote (a device set up to follow a fork) was found by the check and then failed to fetch, every attempt.
- A branch origin doesn't have is not a failure (not_on_origin): when origin answers without the target branch, the
  check says so and there is nothing to download. The stock updater would take the missing branch's empty commit for
  an update, fetch a branch origin doesn't have, fail, and retry every five minutes.
- No internet is not a failure (is_offline): when origin can't be reached at all (no DNS, no route, no answer, a
  download that stalls) the attempt is recorded as offline. No failure in the history, no LastUpdateException, no
  "Update failed" alert; the panel says the device is offline. The stock loop still counts the attempt (its retry
  every 5 minutes and its connectivity-needed prompts are unchanged).

The UI signals the updater by its process title (pkill -f openpilot.system.updated.updated), so this one takes the
stock module's name as its title. Every addition is wrapped: if one raises, it is logged and the stock path goes on.
"""
import fcntl
import json
import os
import re
import select
import signal
import subprocess
import time
from collections.abc import Callable
from contextlib import suppress
from pathlib import Path

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.bluepilot.system.updated import status as st
from openpilot.system.updated import updated as up

STOCK_TITLE = "openpilot.system.updated.updated"
LS_REMOTE_TIMEOUT = 90.0
FETCH_IDLE_TIMEOUT = 180.0
TIMED_OUT = "updated_bp: no answer from origin within"
FETCH_TIMED_OUT = "updated_bp: fetch made no progress for"
# for every git command the updater runs; a value already in the environment is kept
GIT_ENV = {
  "GIT_TERMINAL_PROMPT": "0",          # HTTPS: no username prompt for a private repository
  "GIT_HTTP_LOW_SPEED_LIMIT": "1000",  # HTTPS: a transfer under 1 KB/s ...
  "GIT_HTTP_LOW_SPEED_TIME": "60",     # ... for 60 s is dropped
}
# SSH: no passphrase or host key prompt, a connect limit, and a connection that stops answering is closed after a minute.
# Not set when GIT_SSH_COMMAND, GIT_SSH or core.sshCommand already says how to run ssh. ~/.ssh/config still applies.
SSH_COMMAND = "ssh -o BatchMode=yes -o ConnectTimeout=20 -o ServerAliveInterval=15 -o ServerAliveCountMax=4"
# (what git or ssh says, case ignored; what the panel says)
FAILURE_REASONS = (
  ("permission denied (publickey", "Origin refused this device's SSH key"),
  ("host key verification failed", "Origin's SSH host key isn't trusted on this device"),
  ("could not resolve host", "Can't look up origin's address: is the device online?"),
  ("temporary failure in name resolution", "Can't look up origin's address: is the device online?"),
  ("network is unreachable", "No network route to origin"),
  ("no route to host", "No network route to origin"),
  ("connection timed out", "Origin didn't answer: the connection timed out"),
  ("timeout, server", "Origin stopped answering"),
  ("operation too slow", "The download stalled"),
  ("connection refused", "Origin refused the connection"),
  ("connection reset", "The connection to origin was reset"),
  ("could not read username", "Origin is private and this device has no credentials for it"),
  ("terminal prompts disabled", "Origin is private and this device has no credentials for it"),
  ("repository not found", "Origin's repository wasn't found, or this device can't see it"),
  ("couldn't find remote ref", "The branch isn't on origin"),
  ("no space left on device", "The device is out of space"),
)
# what git or ssh says (case ignored) when the device can't reach origin: no internet, not a problem with the updater
OFFLINE_SIGNS = (
  "could not resolve host",  # also ssh's "could not resolve hostname"
  "temporary failure in name resolution",
  "name or service not known",
  "network is unreachable",
  "no route to host",
  "connection timed out",
  "timeout, server",
  "operation too slow",
  "connection reset",
  TIMED_OUT.lower(),
  FETCH_TIMED_OUT.lower(),
)
ORPHAN_STOP_S = 5.0
OWNERSHIP_TIMEOUT = 120.0

_PROGRESS = re.compile(r"^(?:remote: )?(?P<what>[A-Za-z][A-Za-z ]+):\s+(?P<pct>\d+)% \((?P<n>\d+)/(?P<total>\d+)\)"
                       + r"(?:, (?P<size>[\d.]+) (?P<unit>[KMG]?i?B))?(?: \| (?P<rate>[\d.]+) (?P<runit>[KMG]?i?B)/s)?")
_UNITS = {"B": 1, "KiB": 1024, "MiB": 1024 ** 2, "GiB": 1024 ** 3, "KB": 1000, "MB": 1000 ** 2, "GB": 1000 ** 3}
_STAGES = {
  "Enumerating objects": "Origin is listing objects",
  "Counting objects": "Origin is counting objects",
  "Compressing objects": "Origin is packing objects",
  "Receiving objects": "Receiving",
  "Resolving deltas": "Resolving deltas",
  "Updating files": "Writing files",
}


def parse_git_progress(line: str) -> tuple[str, float, int | None, float | None] | None:
  """A git --progress line as (what, percent, bytes received, bytes/s); None for any other line."""
  m = _PROGRESS.match(line.strip())
  if not m:
    return None
  what = _STAGES.get(m.group("what").strip(), m.group("what").strip())
  done = int(float(m.group("size")) * _UNITS.get(m.group("unit"), 1)) if m.group("size") else None
  rate = float(m.group("rate")) * _UNITS.get(m.group("runit"), 1) if m.group("rate") else None
  return what, float(m.group("pct")), done, rate


def run_with_progress(cmd: list[str], cwd: str | None, on_line: Callable[[str], None],
                      idle_timeout: float = FETCH_IDLE_TIMEOUT) -> str:
  """As stock's run() (check_output, stderr into stdout, text): the same output, without the progress lines, and the
  same CalledProcessError on failure. Each line, \\r or \\n ended, goes to on_line as it comes."""
  out: list[str] = []
  with subprocess.Popen(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True) as proc:
    assert proc.stdout is not None
    pending = b""
    try:
      while select.select([proc.stdout], [], [], idle_timeout)[0]:
        if not (chunk := os.read(proc.stdout.fileno(), 4096)):
          break
        pending += chunk
        *lines, pending = re.split(rb"[\r\n]", pending)
        for raw in lines:
          _line(raw, out, on_line)
      else:
        raise subprocess.TimeoutExpired(cmd, idle_timeout)
      rc = proc.wait(timeout=idle_timeout)
    except subprocess.TimeoutExpired:
      with suppress(ProcessLookupError):
        os.killpg(proc.pid, signal.SIGKILL)
      proc.wait()
      rc = -signal.SIGKILL
      _line(pending, out, on_line)
      pending = b""
      out.append(f"{FETCH_TIMED_OUT} {idle_timeout:g} s")
    _line(pending, out, on_line)
  output = "\n".join(out) + ("\n" if out else "")
  if rc != 0:
    raise subprocess.CalledProcessError(rc, cmd, output=output)
  return output


def _line(raw: bytes, out: list[str], on_line: Callable[[str], None]) -> None:
  line = raw.decode("utf8", "replace")
  if not line.strip():
    return
  try:
    on_line(line)
  except Exception:
    cloudlog.exception("updated_bp: progress")
  if parse_git_progress(line) is None:
    out.append(line)


def network_env(environ, ssh_command_configured: bool) -> dict[str, str]:
  """The GIT_ENV and SSH_COMMAND values to add to `environ`: those it doesn't already have."""
  env = {k: v for k, v in GIT_ENV.items() if k not in environ}
  if not ({"GIT_SSH_COMMAND", "GIT_SSH"} & set(environ)) and not ssh_command_configured:
    env["GIT_SSH_COMMAND"] = SSH_COMMAND
  return env


def run_limited(cmd: list[str], cwd: str | None, timeout: float) -> str:
  """As stock's run(), but given up after `timeout` s: git and the ssh it started are killed, and the
  CalledProcessError's output ends with TIMED_OUT."""
  with subprocess.Popen(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, encoding="utf8",
                        start_new_session=True) as proc:
    try:
      out, _ = proc.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
      try:
        os.killpg(proc.pid, signal.SIGKILL)  # its own session: git and its ssh
      except ProcessLookupError:
        pass
      out, _ = proc.communicate()
      raise subprocess.CalledProcessError(-signal.SIGKILL, cmd, output=f"{out or ''}{TIMED_OUT} {timeout:.0f} s\n") from None
  if proc.returncode != 0:
    raise subprocess.CalledProcessError(proc.returncode, cmd, output=out)
  return out


def failure_reason(text: str) -> str:
  """What went wrong, in the panel's words, from the stock updater's exception text ("command failed: [...]" then
  git's output); git's own fatal/error line when it isn't one FAILURE_REASONS knows."""
  if m := re.search(re.escape(TIMED_OUT) + r" (\d+) s", text or ""):
    return f"Origin didn't answer within {m.group(1)} s"
  if m := re.search(re.escape(FETCH_TIMED_OUT) + r" (\d+(?:\.\d+)?) s", text or ""):
    return f"The download stalled for {m.group(1)} s"
  low = (text or "").lower()
  for needle, reason in FAILURE_REASONS:
    if needle in low:
      return reason
  return _first_line(text)


def is_offline(text: str | None) -> bool:
  """Whether a failure only says origin couldn't be reached (OFFLINE_SIGNS)."""
  low = (text or "").lower()
  return any(sign in low for sign in OFFLINE_SIGNS)


def ask_origin(cmd: list[str]) -> list[str]:
  """A `git ls-remote` that names no repository, asking origin: the one the stock fetch uses. Bare, git asks the
  checkout branch's upstream remote, which on a branch that tracks another remote isn't origin."""
  if git_subcommand(cmd) != "ls-remote":
    return cmd
  rest = cmd[cmd.index("ls-remote") + 1:]
  if any(not a.startswith("-") for a in rest):
    return cmd
  return [*cmd, "origin"]


def git_subcommand(cmd: list[str]) -> str:
  """"checkout" for ["git", "-c", "a=b", "checkout", ...]; "" when cmd isn't git."""
  if not cmd or os.path.basename(cmd[0]) != "git":
    return ""
  args = iter(cmd[1:])
  for a in args:
    if a in ("-c", "-C"):
      next(args, None)
    elif not a.startswith("-"):
      return a
  return ""


# -- what this build is against origin ---------------------------------------------------------------------------

def _git_ok(args: list[str], cwd: str) -> bool:
  return subprocess.run(["git", *args], cwd=cwd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0


def _git_out(args: list[str], cwd: str) -> str:
  r = subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True)
  return r.stdout.strip() if r.returncode == 0 else ""


def compare(local: str, remote: str, branch: str, cwd: str) -> tuple[str, int | None, int | None]:
  """(result, ahead, behind) of the local build `local` against origin's `remote` for `branch` (the target branch,
  the one the build is on). ahead/behind are None where origin's commit isn't here yet (not fetched)."""
  if not remote:
    return st.FAILED, None, None
  if remote == local:
    return st.UP_TO_DATE, 0, 0
  have_remote = _git_ok(["cat-file", "-e", f"{remote}^{{commit}}"], cwd)
  ahead = behind = None
  if have_remote:
    counts = _git_out(["rev-list", "--left-right", "--count", f"{remote}...{local}"], cwd).split()
    if len(counts) == 2:
      behind, ahead = int(counts[0]), int(counts[1])
  # installed from origin: the build is in origin/<branch> as the last fetch left it
  from_origin = _git_ok(["merge-base", "--is-ancestor", local, f"refs/remotes/origin/{branch}"], cwd)
  if not from_origin and have_remote:
    if _git_ok(["merge-base", "--is-ancestor", remote, local], cwd):
      return st.KEPT_LOCAL, ahead, behind
    if not _git_ok(["merge-base", "--is-ancestor", local, remote], cwd):
      return st.DIVERGED, ahead, behind
  return st.AVAILABLE, ahead, behind


# -- a leftover updater --------------------------------------------------------------------------------------------

def lock_holder(lock_file: str, proc_locks: str = "/proc/locks") -> int | None:
  """The pid holding the flock on lock_file, from /proc/locks; None if free or unknown."""
  try:
    ino = os.stat(lock_file).st_ino
    with open(proc_locks) as f:
      text = f.read()
  except OSError:
    return None
  for line in text.splitlines():
    fields = line.split()
    if len(fields) < 6 or "->" in fields:  # "->" marks a waiter, not the holder
      continue
    try:
      if fields[1] == "FLOCK" and int(fields[5].split(":")[-1]) == ino:
        return int(fields[4])
    except ValueError:
      continue
  return None


def process_info(pid: int, proc: str = "/proc") -> tuple[str, int] | None:
  """(command line, parent pid) of pid; None if it's gone."""
  try:
    cmdline = Path(proc, str(pid), "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
    stat = Path(proc, str(pid), "stat").read_text()
    return cmdline, int(stat[stat.rindex(")") + 2:].split()[1])
  except (OSError, ValueError, IndexError):
    return None


def is_locked(lock_file: str) -> bool:
  try:
    with open(lock_file, "w") as f:
      fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
      fcntl.flock(f, fcntl.LOCK_UN)
    return False
  except OSError:
    return True


def stop_leftover_updater(lock_file: str, proc: str = "/proc", proc_locks: str = "/proc/locks",
                          kill: Callable[[int, int], None] = os.kill, wait_s: float = ORPHAN_STOP_S) -> int | None:
  """Stops an updater holding the overlay lock that the manager running this one didn't start: returns its pid."""
  if not is_locked(lock_file):
    return None
  pid = lock_holder(lock_file, proc_locks)
  info = process_info(pid, proc) if pid else None
  if pid is None or pid == os.getpid() or info is None:
    return None
  cmdline, ppid = info
  if "updated" not in cmdline or ppid == os.getppid():
    return None  # not an updater, or this manager's own: leave it
  cloudlog.warning(f"updated_bp: stopping leftover updater {pid} (parent {ppid}) holding {lock_file}")
  kill(pid, signal.SIGTERM)
  deadline = time.monotonic() + wait_s
  while time.monotonic() < deadline and process_info(pid, proc) is not None:
    time.sleep(0.1)
  if process_info(pid, proc) is not None:
    kill(pid, signal.SIGKILL)
  return pid


# -- file ownership ------------------------------------------------------------------------------------------------

def foreign_owned(root: str, uid: int, timeout: float = OWNERSHIP_TIMEOUT) -> bool:
  """Whether anything under root belongs to another user. Stops at the first one; a folder this user can't read is
  still found, as itself."""
  out = subprocess.run(["find", root, "-xdev", "!", "-uid", str(uid), "-print", "-quit"],
                       capture_output=True, text=True, timeout=timeout, check=False)
  return bool(out.stdout.strip())


def repair_ownership(root: str, uid: int, gid: int, timeout: float = OWNERSHIP_TIMEOUT,
                     sudo: tuple[str, ...] = ("sudo", "-n")) -> list[str]:
  """Gives everything under root that another user owns to uid:gid, links themselves not their targets. Returns the
  paths it changed. Only those are touched, so their times and everything else stay as they are."""
  out = subprocess.run([*sudo, "find", root, "-xdev", "!", "-uid", str(uid), "-print",
                        "-exec", "chown", "-h", f"{uid}:{gid}", "{}", "+"],
                       capture_output=True, text=True, timeout=timeout, check=True)
  return out.stdout.splitlines()


def ownership_detail(paths: list[str], root: str) -> str:
  first = os.path.relpath(paths[0], root) if paths else ""
  return f"{len(paths)} path{'s' * (len(paths) != 1)}" + (f", first {first}" if first else "")


# -- the wrapper ---------------------------------------------------------------------------------------------------

class UpdaterBP(up.Updater):
  """The stock Updater, with each check's result against origin, a local build kept, and the outcome in history."""
  # Hooks.install sets the real one; until then a writer with no params, whose writes do nothing
  writer: st.StatusWriter = st.StatusWriter(None)

  def __init__(self):
    super().__init__()
    self.result = ""
    self._checked_remote = ""

  def _record(self, fn: Callable[[], None]) -> None:
    try:
      fn()
    except Exception:
      cloudlog.exception("updated_bp: status")

  @property
  def kept_local(self) -> bool:
    return self.result == st.KEPT_LOCAL and self._checked_remote == self.branches.get(self.target_branch, "")

  @property
  def not_on_origin(self) -> bool:
    """Origin answered the last check without the target branch (the stock check leaves it an empty commit)."""
    return self.result == st.NOT_ON_ORIGIN and not self.branches.get(self.target_branch)

  @property
  def update_available(self) -> bool:
    return super().update_available and not self.kept_local and not self.not_on_origin

  @property
  def update_ready(self) -> bool:
    return super().update_ready and not self.kept_local

  def check_for_update(self) -> None:
    super().check_for_update()
    self._record(self._after_check)

  def _after_check(self) -> None:
    w = self.writer
    target = self.target_branch
    remote = self.branches.get(target, "")
    local = self.get_commit_hash(BASEDIR)
    branch = self.get_branch(BASEDIR)
    if not remote and self.has_internet:
      result, ahead, behind = st.NOT_ON_ORIGIN, None, None
    elif branch != target and remote:
      result, ahead, behind = st.SWITCH, None, None
    else:
      # the staging overlay has this build's objects and what earlier fetches brought: counts for an update too
      result, ahead, behind = compare(local, remote, target, up.OVERLAY_MERGED if os.path.isdir(up.OVERLAY_MERGED) else BASEDIR)
    self.result, self._checked_remote = result, remote
    previous = w.status.check
    w.update(check={"at": st.wall_time(), "result": result, "branch": target, "local": local, "remote": remote,
                    "ahead": ahead, "behind": behind, "online": self.has_internet})
    if result in (st.AVAILABLE, st.SWITCH, st.DIVERGED) and previous.get("remote") != remote:
      title = {st.SWITCH: f"{target} found", st.DIVERGED: "Update found, replaces local commits"}.get(result, "Update found")
      w.add_event(st.FOUND, title, f"{target} {remote[:7]}")
    elif result == st.KEPT_LOCAL and (previous.get("result") != st.KEPT_LOCAL or previous.get("local") != local):
      w.add_event(st.LOCAL, "Local build kept", f"{ahead} commit{'s' if ahead != 1 else ''} ahead of origin, {local[:7]}"
                  if ahead is not None else local[:7])
    elif result == st.NOT_ON_ORIGIN and (previous.get("result") != st.NOT_ON_ORIGIN or previous.get("branch") != target):
      w.add_event(st.LOCAL, "Not on origin", target)
    elif result == st.FAILED and not remote:
      w.update(error={"at": st.wall_time(), "text": f"{target} is not on origin"})

  def fetch_update(self) -> None:
    if self.kept_local or self.not_on_origin:
      # origin's commit is older than this build, or origin has no such branch: nothing to download, and no copy to swap
      # in at the next start
      up.set_consistent_flag(False)
      self.params.put_bool("UpdateAvailable", False, block=True)
      return
    super().fetch_update()
    self._record(self._after_fetch)

  def _after_fetch(self) -> None:
    if not self.update_ready:
      return
    new = self.get_commit_hash(up.FINALIZED)
    self.writer.add_event(st.DOWNLOADED, "Ready to install", f"{self.get_branch(up.FINALIZED)} {new[:7]}")

  def set_params(self, update_success: bool, failed_count: int, exception: str | None) -> None:
    # offline: no LastUpdateException and no "Update failed" alert. The count stays the stock loop's.
    super().set_params(update_success, failed_count, None if is_offline(exception) else exception)
    self._record(lambda: self._after_attempt(update_success, failed_count, exception))

  def _after_attempt(self, update_success: bool, failed_count: int, exception: str | None) -> None:
    w = self.writer
    if exception is not None:
      text = exception.strip()[-1200:]
      reason = failure_reason(text)
      if is_offline(text):
        # the failures and the last error are left as they were: being offline says nothing about them
        w.update(check={**w.status.check, "at": st.wall_time(), "result": st.OFFLINE, "online": False, "reason": reason})
        return
      if w.status.failures == 0 or reason != w.status.error.get("reason"):  # a streak's first, or a new cause
        w.add_event(st.FAILURE, "Update failed", reason)
      w.update(failures=w.status.failures + 1, error={"at": st.wall_time(), "text": text, "reason": reason},
               check={**w.status.check, "at": st.wall_time(), "result": st.FAILED})
    elif update_success:
      if w.status.failures > 0:
        w.add_event(st.RECOVERED, "Working again", f"after {w.status.failures} failed attempt{'s' * (w.status.failures != 1)}")
      w.update(failures=0, error={})


def _first_line(text: str) -> str:
  """The most telling line of a failure: git's "fatal:"/"error:" line if there is one, else the first."""
  lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
  for ln in lines:
    if ln.startswith(("fatal:", "error:")):
      return ln[:160]
  return lines[0][:160] if lines else ""


class Hooks:
  """The wrapper's view of the stock module's steps: sets the phase for each and passes everything else through."""

  def __init__(self, writer: st.StatusWriter):
    self.w = writer
    self.stock_run = up.run
    self.stock_init_overlay = up.init_overlay
    self.stock_finalize = up.finalize_update
    self.stock_agnos = up.handle_agnos_update
    self.agnos_to = ""
    self.held = False

  def install(self) -> None:
    UpdaterBP.writer = self.w
    vars(up).update(run=self.run, init_overlay=self.init_overlay, finalize_update=self.finalize_update,
                    handle_agnos_update=self.handle_agnos_update, Updater=UpdaterBP, WaitTimeHelper=_waiter(self.w))

  def _phase(self, phase: str, detail: str = "") -> None:
    try:
      self.w.update(force=True, phase=phase, detail=detail, percent=None, done_bytes=None, rate=None)
    except Exception:
      cloudlog.exception("updated_bp: status")

  def run(self, cmd: list[str], cwd: str | None = None) -> str:
    sub = git_subcommand(cmd)
    if self.held:
      pass  # a step's own git commands (finalize's reset) don't change its phase
    elif sub == "ls-remote":
      self._phase(st.CHECKING, "Asking origin")
      return run_limited(ask_origin(cmd), cwd, LS_REMOTE_TIMEOUT)
    elif sub == "fetch":
      self._phase(st.DOWNLOADING, "Connecting")
      at = cmd.index("fetch") + 1
      # Fetch the branch first. The later submodule update fetches the pins in the selected checkout.
      return run_with_progress(cmd[:at] + ["--progress", "--no-recurse-submodules"] + cmd[at:], cwd, self._fetch_progress)
    elif sub in ("checkout", "reset", "clean"):
      self._phase(st.APPLYING, "Checking out")
    elif sub == "submodule":
      self._phase(st.APPLYING, "Updating submodules")
    elif cmd and (cmd[0].endswith("lfs.sh") or (sub == "lfs" and "pull" in cmd)):
      self._phase(st.LFS, "Downloading large files")
    out = self.stock_run(cmd, cwd)
    if cmd[:2] == ["bash", "-c"] and "AGNOS_VERSION" in cmd[2]:
      self.agnos_to = out.strip()
    return out

  def _fetch_progress(self, line: str) -> None:
    p = parse_git_progress(line)
    if p is None:
      return
    what, pct, done, rate = p
    fields: dict = {"detail": what, "percent": pct}
    if done is not None:
      fields["done_bytes"] = done
    if rate is not None:
      fields["rate"] = rate
    self.w.update(**fields)

  def init_overlay(self) -> None:
    self._phase(st.PREPARING, "Preparing the staging area")
    self.repair_ownership()
    self.stock_init_overlay()

  def repair_ownership(self) -> None:
    uid = os.getuid()
    try:
      if uid == 0 or not foreign_owned(BASEDIR, uid):
        return
      self._phase(st.PREPARING, "Repairing file ownership")
      # overlayfs: the lower layer (this checkout) must not change under a mounted overlay. Take it down, and have
      # the stock path make it again (as it does after a failed attempt).
      up.dismount_overlay()
      up.OVERLAY_INIT.unlink(missing_ok=True)
      paths = repair_ownership(BASEDIR, uid, os.getgid())
      cloudlog.event("updated_bp: file ownership repaired", count=len(paths), paths=paths[:20])
      self.w.add_event(st.REPAIRED, "File ownership repaired", ownership_detail(paths, BASEDIR))
    except Exception:
      cloudlog.exception("updated_bp: file ownership repair")

  def finalize_update(self) -> None:
    self._phase(st.FINALIZING, "Preparing the new version to swap in")
    self.held = True
    try:
      self.stock_finalize()
    finally:
      self.held = False

  def handle_agnos_update(self) -> None:
    from openpilot.common.hardware import HARDWARE
    self._phase(st.AGNOS, "Checking the AGNOS version")
    self.agnos_to = ""
    try:
      from openpilot.common.hardware.comma import agnos
    except Exception:
      self.stock_agnos()
      return
    stock_flash = agnos.flash_agnos_update
    current = HARDWARE.get_os_version()

    def flash(manifest_path: str, target_slot_number: int, log, standalone: bool = False) -> None:
      try:
        with open(manifest_path) as f:
          names = [p["name"] for p in json.load(f)]
      except Exception:
        names = []
      self.w.update(agnos={"from": current, "to": self.agnos_to, "part": "", "index": 0, "count": len(names)},
                    detail=f"Downloading AGNOS {self.agnos_to}", force=True)
      stock_flash(manifest_path, target_slot_number, _AgnosLog(log, self.w, names), standalone)
      self.w.add_event(st.AGNOS_EVENT, f"AGNOS {self.agnos_to} ready", f"written to the other slot, from {current}")

    vars(agnos)["flash_agnos_update"] = flash
    try:
      self.stock_agnos()
    finally:
      agnos.flash_agnos_update = stock_flash


class _AgnosLog:
  """The logger stock's flash_agnos_update writes to: passes everything on, and reads which partition it writes."""

  def __init__(self, log, writer: st.StatusWriter, names: list[str]):
    self._log, self._w, self._names = log, writer, names

  def info(self, msg, *args, **kwargs):
    try:
      m = re.match(r"(Downloading and writing|Already flashed) (\S+)", str(msg))
      if m:
        part = m.group(2)
        index = self._names.index(part) + 1 if part in self._names else 0
        count = len(self._names)
        self._w.update(agnos={**self._w.status.agnos, "part": part, "index": index},
                       detail=f"AGNOS: {part} ({index} of {count})" if index else f"AGNOS: {part}",
                       percent=100.0 * (index - 1) / count if index and count else None, force=True)
    except Exception:
      pass
    return self._log.info(msg, *args, **kwargs)

  def __getattr__(self, name):
    return getattr(self._log, name)


def _waiter(writer: st.StatusWriter):
  class WaitTimeHelperBP(up.WaitTimeHelper):
    """The stock wait between attempts, with the next check's time in the status."""

    def sleep(self, t: float) -> None:
      try:
        writer.update(phase=st.IDLE)
        writer.update(next_check=st.wall_time() + t, force=True)
      except Exception:
        cloudlog.exception("updated_bp: status")
      super().sleep(t)
  return WaitTimeHelperBP


def _note_install(writer: st.StatusWriter) -> None:
  """The launch script swaps a downloaded update in and keeps the old one in old_openpilot until the staging area is
  made again: an install since the last start."""
  old = os.path.join(up.STAGING_ROOT, "old_openpilot")
  if not os.path.isdir(old):
    return
  new = _git_out(["rev-parse", "HEAD"], BASEDIR)
  history = st.read_history(writer._params)
  if any(e.kind == st.INSTALLED and new[:7] in e.detail for e in history[-5:]):
    return
  was = _git_out(["rev-parse", "--short=7", "HEAD"], old)
  branch = _git_out(["rev-parse", "--abbrev-ref", "HEAD"], BASEDIR)
  writer.add_event(st.INSTALLED, "Installed", f"{branch} {new[:7]}" + (f", was {was}" if was else ""))


def start(params: Params) -> st.StatusWriter:
  writer = st.StatusWriter(params)
  previous = st.read_status(params)
  if previous is not None:  # the last check and failures carry over a restart; the phase doesn't
    writer.status.check, writer.status.error, writer.status.failures = previous.check, previous.error, previous.failures
  writer.update(force=True, pid=os.getpid(), started=st.wall_time(), phase=st.PREPARING, detail="Starting", next_check=0.0)
  os.environ.update(network_env(os.environ, bool(_git_out(["config", "core.sshCommand"], BASEDIR))))
  leftover = stop_leftover_updater(up.LOCK_FILE)
  if leftover:
    writer.add_event(st.ORPHAN, "Stopped a leftover updater", f"pid {leftover} held the update lock")
  _note_install(writer)
  Hooks(writer).install()
  return writer


def main() -> None:
  try:
    from setproctitle import setproctitle
    setproctitle(STOCK_TITLE)  # the panels signal the updater by the stock module's name
  except Exception:
    cloudlog.exception("updated_bp: setproctitle")
  try:
    start(Params())
  except Exception:
    cloudlog.exception("updated_bp: running the stock updater without BluePilot's additions")
  up.main()


if __name__ == "__main__":
  main()
