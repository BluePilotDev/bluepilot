"""BluePilot's updater wrapper against real git repositories: an origin, a running build and a staging copy in a
temporary folder (no overlay mount: the staging copy is a clone), and the stock updater's own steps."""
import fcntl
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from typing import cast
from unittest import mock

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.bluepilot.system.updated import status as st
from openpilot.bluepilot.system.updated import updated_bp as ub
from openpilot.system.updated import updated as up


def installed_hooks() -> ub.Hooks:
  """The Hooks whose bound methods install() put on upstream's module."""
  return cast(ub.Hooks, getattr(up.run, "__self__", None))

GIT_ENV = {"GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@t", "GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@t",
           "GIT_CONFIG_GLOBAL": "/dev/null", "GIT_CONFIG_NOSYSTEM": "1"}


def git(cwd, *args) -> str:
  return subprocess.check_output(["git", "-c", "core.hooksPath=/dev/null", *args], cwd=cwd, text=True,
                                 env={**os.environ, **GIT_ENV}, stderr=subprocess.STDOUT).strip()


def commit(cwd, name: str) -> str:
  Path(cwd, name).write_text(name)
  git(cwd, "add", name)
  git(cwd, "commit", "-q", "-m", name)
  return git(cwd, "rev-parse", "HEAD")


class Repos:
  """origin (bare), a build cloned from it, as a device installed it."""

  def __init__(self, root: str, branch: str = "bp-test"):
    self.root, self.branch = root, branch
    self.origin = os.path.join(root, "origin.git")
    self.work = os.path.join(root, "work")  # pushes to origin
    self.build = os.path.join(root, "build")
    git(root, "init", "-q", "--bare", "-b", branch, self.origin)
    git(root, "clone", "-q", self.origin, self.work)
    git(self.work, "checkout", "-q", "-b", branch)
    self.first = commit(self.work, "a")
    git(self.work, "push", "-q", "origin", branch)
    git(root, "clone", "-q", "-b", branch, self.origin, self.build)

  def push(self, name: str) -> str:
    sha = commit(self.work, name)
    git(self.work, "push", "-q", "origin", self.branch)
    return sha

  def head(self, cwd=None) -> str:
    return git(cwd or self.build, "rev-parse", "HEAD")


class TestParsing(unittest.TestCase):
  def test_git_progress(self):
    self.assertEqual(ub.parse_git_progress("Receiving objects:  45% (556/1234), 12.00 MiB | 2.00 MiB/s"),
                     ("Receiving", 45.0, 12 * 1024 ** 2, 2.0 * 1024 ** 2))
    self.assertEqual(ub.parse_git_progress("remote: Compressing objects: 100% (5/5), done."),
                     ("Origin is packing objects", 100.0, None, None))
    self.assertEqual(ub.parse_git_progress("Resolving deltas:  30% (3/10)"), ("Resolving deltas", 30.0, None, None))
    for line in ("From github.com:x/y", " * branch  bp -> FETCH_HEAD", "", "fatal: couldn't find remote ref"):
      self.assertIsNone(ub.parse_git_progress(line))

  def test_git_subcommand(self):
    self.assertEqual(ub.git_subcommand(["git", "-c", "a=", "-c", "b=c", "checkout", "-B", "x"]), "checkout")
    self.assertEqual(ub.git_subcommand(["git", "-C", "/x", "fetch", "origin"]), "fetch")
    self.assertEqual(ub.git_subcommand(["/data/x/tools/lfs.sh", "pull"]), "")

  def test_ls_remote_asks_origin_unless_it_names_a_repository(self):
    self.assertEqual(ub.ask_origin(["git", "ls-remote", "--heads"]), ["git", "ls-remote", "--heads", "origin"])
    self.assertEqual(ub.ask_origin(["git", "-c", "a=b", "ls-remote"]), ["git", "-c", "a=b", "ls-remote", "origin"])
    for cmd in (["git", "ls-remote", "origin", "HEAD"], ["git", "ls-remote", "--heads", "bpc"], ["git", "fetch", "origin"]):
      self.assertEqual(ub.ask_origin(cmd), cmd)

  def test_first_line_prefers_git_s_error(self):
    text = "command failed: ['git', 'fetch']\nremote: hi\nfatal: unable to access 'x': Could not resolve host"
    self.assertEqual(ub._first_line(text), "fatal: unable to access 'x': Could not resolve host")
    self.assertEqual(ub._first_line("boom\nmore"), "boom")


class TestRunWithProgress(unittest.TestCase):
  SCRIPT = ("import sys\nsys.stderr.write('Receiving objects:  10% (1/10)\\rReceiving objects:  60% (6/10), 1.00 KiB | "
            + "1.00 KiB/s\\r')\nsys.stderr.flush()\nprint('From origin')\nsys.exit(int(sys.argv[1]))\n")

  def test_streams_progress_and_returns_the_rest(self):
    seen = []
    out = ub.run_with_progress([sys.executable, "-c", self.SCRIPT, "0"], None, seen.append)
    self.assertEqual(out, "From origin\n")
    self.assertEqual([entry[1] for line in seen if (entry := ub.parse_git_progress(line)) is not None], [10.0, 60.0])

  def test_failure_raises_as_stock_run_does(self):
    with self.assertRaises(subprocess.CalledProcessError) as e:
      ub.run_with_progress([sys.executable, "-c", self.SCRIPT, "3"], None, lambda line: None)
    self.assertEqual((e.exception.returncode, e.exception.output), (3, "From origin\n"))

  def test_a_raising_listener_doesn_t_stop_the_command(self):
    def boom(line):
      raise RuntimeError

    self.assertEqual(ub.run_with_progress([sys.executable, "-c", self.SCRIPT, "0"], None, boom), "From origin\n")

  def test_a_stalled_fetch_reports_a_failure(self):
    cmd = [sys.executable, "-c", 'import time; print("From origin", flush=True); time.sleep(30)']
    with self.assertRaises(subprocess.CalledProcessError) as e:
      ub.run_with_progress(cmd, None, lambda line: None, idle_timeout=1.0)
    self.assertIn("From origin", e.exception.output)
    self.assertEqual(ub.failure_reason(e.exception.output), "The download stalled for 1 s")


# what the device's updater got with no SSH key for a private origin (2026-12-05)
DENIED = ("command failed: ['git', 'ls-remote', '--heads']\ngit@github.com: Permission denied (publickey).\r\n"
          + "fatal: Could not read from remote repository.\n\nPlease make sure you have the correct access rights\n"
          + "and the repository exists.\n")


class TestNetwork(unittest.TestCase):
  def test_network_env_fills_only_what_is_missing(self):
    self.assertEqual(ub.network_env({}, False), {**ub.GIT_ENV, "GIT_SSH_COMMAND": ub.SSH_COMMAND})
    kept = ub.network_env({"GIT_SSH_COMMAND": "ssh -i k", "GIT_TERMINAL_PROMPT": "1"}, False)
    self.assertNotIn("GIT_SSH_COMMAND", kept)
    self.assertNotIn("GIT_TERMINAL_PROMPT", kept)
    self.assertNotIn("GIT_SSH_COMMAND", ub.network_env({"GIT_SSH": "/bin/myssh"}, False))
    self.assertNotIn("GIT_SSH_COMMAND", ub.network_env({}, True))  # core.sshCommand is set
    self.assertIn("BatchMode=yes", ub.SSH_COMMAND)  # never waits for a passphrase or host key answer

  def test_run_limited_passes_output_and_failures(self):
    self.assertEqual(ub.run_limited([sys.executable, "-c", "print('ok')"], None, 10), "ok\n")
    with self.assertRaises(subprocess.CalledProcessError) as e:
      ub.run_limited([sys.executable, "-c", "import sys; print('no'); sys.exit(2)"], None, 10)
    self.assertEqual((e.exception.returncode, e.exception.output), (2, "no\n"))

  def test_run_limited_gives_up_and_kills_what_git_started(self):
    with tempfile.TemporaryDirectory() as tmp:
      pid_file = os.path.join(tmp, "child")
      # a parent (git) that starts a child (ssh) and waits on it, as git ls-remote over ssh does
      script = ("import subprocess, sys; c = subprocess.Popen(['sleep', '30']); open(sys.argv[1], 'w').write(str(c.pid)); "
                + "print('asked', flush=True); c.wait()")
      with self.assertRaises(subprocess.CalledProcessError) as e:
        ub.run_limited([sys.executable, "-c", script, pid_file], None, 1)
      self.assertIn("asked", e.exception.output)
      self.assertIn(ub.TIMED_OUT, e.exception.output)
      child = int(Path(pid_file).read_text())
      deadline = time.monotonic() + 5
      while time.monotonic() < deadline:
        try:
          os.kill(child, 0)
        except ProcessLookupError:
          break
        time.sleep(0.05)
      else:
        self.fail("the process git started is still running")

  def test_failure_reasons(self):
    self.assertEqual(ub.failure_reason(DENIED), "Origin refused this device's SSH key")
    self.assertEqual(ub.failure_reason(f"command failed: x\n{ub.TIMED_OUT} 90 s\n"), "Origin didn't answer within 90 s")
    self.assertEqual(ub.failure_reason("fatal: unable to access 'https://x/': Could not resolve host: github.com"),
                     "Can't look up origin's address: is the device online?")
    self.assertEqual(ub.failure_reason("Host key verification failed.\nfatal: Could not read from remote repository."),
                     "Origin's SSH host key isn't trusted on this device")
    self.assertEqual(ub.failure_reason("fatal: could not read Username for 'https://github.com': terminal prompts disabled"),
                     "Origin is private and this device has no credentials for it")
    self.assertEqual(ub.failure_reason("fatal: couldn't find remote ref bp-x"), "The branch isn't on origin")
    # one it doesn't know: git's own line
    self.assertEqual(ub.failure_reason("command failed: x\nfatal: something new"), "fatal: something new")

  def test_offline_is_only_origin_out_of_reach(self):
    for text in ("fatal: unable to access 'https://x/': Could not resolve host: github.com",
                 "ssh: Could not resolve hostname github.com: Temporary failure in name resolution",
                 "ssh: connect to host github.com port 22: Network is unreachable",
                 "ssh: connect to host github.com port 22: No route to host",
                 "ssh: connect to host github.com port 22: Connection timed out",
                 "error: RPC failed; curl 28 Operation too slow. Less than 1000 bytes/sec",
                 f"command failed: x\n{ub.TIMED_OUT} 90 s\n", f"command failed: x\n{ub.FETCH_TIMED_OUT} 180 s\n"):
      self.assertTrue(ub.is_offline(text), text)
    for text in (DENIED, None, "", "fatal: couldn't find remote ref bp-x", "fatal: could not read Username for 'https://x'",
                 "Host key verification failed.", "fatal: something new", "No space left on device"):
      self.assertFalse(ub.is_offline(text), text)


class TestCompare(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.mkdtemp()
    self.addCleanup(shutil.rmtree, self.tmp, True)
    self.r = Repos(self.tmp)

  def compare(self):
    remote = git(self.r.origin, "rev-parse", self.r.branch)
    return ub.compare(self.r.head(), remote, self.r.branch, self.r.build)

  def test_up_to_date(self):
    self.assertEqual(self.compare(), (st.UP_TO_DATE, 0, 0))

  def test_a_deployed_build_ahead_of_origin_is_kept(self):
    commit(self.r.build, "local1")
    commit(self.r.build, "local2")
    self.assertEqual(self.compare(), (st.KEPT_LOCAL, 2, 0))

  def test_an_installed_build_behind_origin_updates(self):
    self.r.push("b")
    self.assertEqual(self.compare(), (st.AVAILABLE, None, None))  # origin's commit isn't here yet
    git(self.r.build, "fetch", "-q", "origin")
    self.assertEqual(self.compare(), (st.AVAILABLE, 0, 1))

  def test_a_rollback_on_origin_still_reaches_an_installed_build(self):
    """The build came from origin (it is in origin/<branch>): origin moving back to an older commit is an update."""
    self.r.push("bad")
    git(self.r.build, "pull", "-q", "origin", self.r.branch)
    git(self.r.work, "reset", "-q", "--hard", self.r.first)
    git(self.r.work, "push", "-q", "-f", "origin", self.r.branch)
    self.assertEqual(self.compare()[0], st.AVAILABLE)

  def test_local_commits_and_new_ones_on_origin_have_diverged(self):
    commit(self.r.build, "local")
    self.r.push("other")
    git(self.r.build, "fetch", "-q", "origin")
    git(self.r.build, "update-ref", f"refs/remotes/origin/{self.r.branch}", self.r.first)  # as before that fetch
    self.assertEqual(self.compare(), (st.DIVERGED, 1, 1))

  def test_no_commit_on_origin(self):
    self.assertEqual(ub.compare(self.r.head(), "", self.r.branch, self.r.build)[0], st.FAILED)


class TestLeftoverUpdater(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.mkdtemp()
    self.addCleanup(shutil.rmtree, self.tmp, True)
    self.lock = os.path.join(self.tmp, "overlay.lock")
    self.proc = os.path.join(self.tmp, "proc")
    self.held = open(self.lock, "w")
    self.addCleanup(self.held.close)
    fcntl.flock(self.held, fcntl.LOCK_EX | fcntl.LOCK_NB)
    ino = os.stat(self.lock).st_ino
    self.locks = os.path.join(self.tmp, "locks")
    Path(self.locks).write_text(f"1: POSIX  ADVISORY  WRITE 77 00:1f:{ino} 0 EOF\n" +
                                f"2: FLOCK  ADVISORY  WRITE 4242 fd:01:{ino} 0 EOF\n" +
                                f"2: -> FLOCK  ADVISORY  WRITE 999 fd:01:{ino} 0 EOF\n")
    self.killed: list[tuple[int, int]] = []

  def fake_proc(self, pid: int, cmdline: str, ppid: int):
    d = Path(self.proc, str(pid))
    d.mkdir(parents=True, exist_ok=True)
    (d / "cmdline").write_bytes(cmdline.replace(" ", "\0").encode())
    (d / "stat").write_text(f"{pid} (python3 (x)) S {ppid} 1 1 0")

  def kill(self, pid, sig):
    self.killed.append((pid, sig))
    shutil.rmtree(Path(self.proc, str(pid)), ignore_errors=True)

  def stop(self):
    return ub.stop_leftover_updater(self.lock, self.proc, self.locks, self.kill, wait_s=0.5)

  def test_holder_from_proc_locks(self):
    self.assertEqual(ub.lock_holder(self.lock, self.locks), 4242)
    self.fake_proc(4242, "openpilot.system.updated.updated", 1)
    self.assertEqual(ub.process_info(4242, self.proc), ("openpilot.system.updated.updated", 1))

  def test_an_orphaned_updater_is_stopped(self):
    self.fake_proc(4242, "openpilot.system.updated.updated", 1)
    self.assertEqual(self.stop(), 4242)
    self.assertEqual(self.killed, [(4242, signal.SIGTERM)])

  def test_one_that_won_t_stop_is_killed(self):
    self.fake_proc(4242, "openpilot.system.updated.updated", 1)
    self.kill = lambda pid, sig: self.killed.append((pid, sig))  # ignores TERM: still there after the wait
    self.assertEqual(self.stop(), 4242)
    self.assertEqual(self.killed, [(4242, signal.SIGTERM), (4242, signal.SIGKILL)])

  def test_this_manager_s_own_updater_and_other_programs_are_left(self):
    self.fake_proc(4242, "openpilot.system.updated.updated", os.getppid())
    self.assertIsNone(self.stop())
    self.fake_proc(4242, "/usr/bin/something-else", 1)
    self.assertIsNone(self.stop())
    self.assertEqual(self.killed, [])

  def test_a_free_lock_needs_nothing(self):
    self.held.close()
    self.assertIsNone(self.stop())


class TestOwnership(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.mkdtemp()
    self.addCleanup(shutil.rmtree, self.tmp, True)
    Path(self.tmp, "pkg", "__pycache__").mkdir(parents=True)
    Path(self.tmp, "pkg", "__pycache__", "m.pyc").write_bytes(b"")

  def test_a_tree_of_the_updater_s_own_files_needs_nothing(self):
    self.assertFalse(ub.foreign_owned(self.tmp, os.getuid()))

  def test_another_user_s_file_is_found(self):
    self.assertTrue(ub.foreign_owned(self.tmp, os.getuid() + 1))

  def test_repair_changes_only_other_users_paths_as_root(self):
    with mock.patch.object(ub.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, "a\nb\n")) as run:
      self.assertEqual(ub.repair_ownership("/data/openpilot", 1000, 1000), ["a", "b"])
    self.assertEqual(run.call_args.args[0], ["sudo", "-n", "find", "/data/openpilot", "-xdev", "!", "-uid", "1000", "-print",
                                             "-exec", "chown", "-h", "1000:1000", "{}", "+"])
    self.assertTrue(run.call_args.kwargs["check"])

  def test_repair_runs_for_real_on_a_tree(self):
    # without root only the updater's own ids can be given, so nothing is another user's and nothing changes
    self.assertEqual(ub.repair_ownership(self.tmp, os.getuid(), os.getgid(), sudo=()), [])

  def test_detail_names_the_count_and_the_first(self):
    self.assertEqual(ub.ownership_detail(["/r/a/__pycache__", "/r/a/__pycache__/m.pyc"], "/r"), "2 paths, first a/__pycache__")
    self.assertEqual(ub.ownership_detail(["/r/x"], "/r"), "1 path, first x")


class UpdaterTest(OpenpilotTestCase):
  """The stock updater's steps on temporary repositories, with BluePilot's hooks installed as main() would."""

  def setUp(self):
    self.tmp = tempfile.mkdtemp()
    self.addCleanup(shutil.rmtree, self.tmp, True)
    self.r = Repos(self.tmp)
    staging = os.path.join(self.tmp, "staging")
    os.makedirs(staging)
    self.merged = os.path.join(staging, "merged")
    git(self.tmp, "clone", "-q", "-b", self.r.branch, self.r.build, self.merged)  # the overlay: this build
    git(self.merged, "remote", "set-url", "origin", self.r.origin)
    git(self.merged, "fetch", "-q", "origin")
    for target, name, value in ((up, "OVERLAY_MERGED", self.merged), (up, "FINALIZED", os.path.join(staging, "finalized")),
                                (up, "STAGING_ROOT", staging), (up, "BASEDIR", self.r.build),
                                (ub, "BASEDIR", self.r.build), (up, "AGNOS", False)):
      p = mock.patch.object(target, name, value)
      p.start()
      self.addCleanup(p.stop)
    saved = {n: getattr(up, n) for n in ("run", "init_overlay", "finalize_update", "handle_agnos_update", "Updater",
                                         "WaitTimeHelper")}
    self.addCleanup(lambda: [setattr(up, n, v) for n, v in saved.items()])
    env = mock.patch.dict(os.environ)  # start() adds the git network settings to the environment
    env.start()
    self.addCleanup(env.stop)
    self.params = Params()
    self.params.put("UpdaterTargetBranch", self.r.branch)
    self.writer = ub.start(self.params)
    hooks = installed_hooks()
    stock_run = hooks.stock_run
    # upstream fetches the tinygrad_repo submodule by name; these repositories have none
    hooks.stock_run = lambda cmd, cwd=None: "" if cmd[-1] == "tinygrad_repo" else stock_run(cmd, cwd)
    self.phases: list[str] = []
    stock_update = self.writer.update

    def update(force=False, **fields):
      if "phase" in fields and fields["phase"] != self.writer.status.phase:
        self.phases.append(fields["phase"])
      stock_update(force=force, **fields)
    self.writer.update = update
    self.updater = up.Updater()

  def attempt(self):
    """One pass of the stock loop's try block."""
    try:
      self.updater.check_for_update()
      self.updater.fetch_update()
      self.updater.set_params(True, 0, None)
    except subprocess.CalledProcessError as e:
      self.updater.set_params(False, 1, f"command failed: {e.cmd}\n{e.output}")

  def history(self):
    return [(e.kind, e.title) for e in st.read_history(self.params)]


class TestUpdater(UpdaterTest):
  def repair(self, foreign: bool, repaired=None):
    """The ownership repair before an attempt, with the stock overlay steps recorded instead of run."""
    init = Path(self.tmp, ".overlay_init")
    init.touch()
    calls = []
    with (mock.patch.object(up, "OVERLAY_INIT", init),
          mock.patch.object(up, "dismount_overlay", lambda: calls.append("dismount")),
          mock.patch.object(ub, "foreign_owned", return_value=foreign),
          mock.patch.object(ub, "repair_ownership", side_effect=repaired or [[]]) as repair):
      installed_hooks().repair_ownership()
    return calls, init.exists(), repair

  def test_files_another_user_owns_are_repaired_and_the_overlay_made_again(self):
    paths = [os.path.join(self.r.build, "pkg", "__pycache__"), os.path.join(self.r.build, "pkg", "__pycache__", "m.pyc")]
    calls, init_kept, repair = self.repair(True, [paths])
    self.assertEqual(calls, ["dismount"])
    self.assertFalse(init_kept)  # the stock init_overlay makes the staging area again
    self.assertEqual(repair.call_args.args, (self.r.build, os.getuid(), os.getgid()))
    self.assertIn((st.REPAIRED, "File ownership repaired"), self.history())
    self.assertEqual(st.read_history(self.params)[-1].detail, "2 paths, first pkg/__pycache__")

  def test_a_checkout_of_the_updater_s_own_files_is_left(self):
    calls, init_kept, repair = self.repair(False)
    self.assertEqual(calls, [])
    self.assertTrue(init_kept)
    repair.assert_not_called()
    self.assertNotIn(st.REPAIRED, [k for k, _ in self.history()])

  def test_a_repair_that_fails_leaves_the_stock_path_to_run(self):
    calls, init_kept, _ = self.repair(True, subprocess.CalledProcessError(1, "sudo"))
    self.assertEqual(calls, ["dismount"])
    self.assertFalse(init_kept)
    self.assertNotIn(st.REPAIRED, [k for k, _ in self.history()])

  def test_init_overlay_repairs_before_the_stock_step(self):
    hooks = installed_hooks()
    order = []
    with (mock.patch.object(hooks, "repair_ownership", lambda: order.append("repair")),
          mock.patch.object(hooks, "stock_init_overlay", lambda: order.append("stock"))):
      up.init_overlay()
    self.assertEqual(order, ["repair", "stock"])

  def test_main_s_names_are_the_wrapper_s(self):
    self.assertIsInstance(self.updater, ub.UpdaterBP)
    self.assertIsInstance(getattr(up.run, "__self__", None), ub.Hooks)
    self.assertEqual(up.WaitTimeHelper.__name__, "WaitTimeHelperBP")

  def read_status(self) -> st.Status:
    status = st.read_status(self.params)
    assert status is not None
    return status

  def test_a_pin_from_another_remote_in_history_does_not_block_an_update(self):
    dependency = Repos(tempfile.mkdtemp(dir=self.tmp))
    foreign = Repos(tempfile.mkdtemp(dir=self.tmp))
    git(self.r.work, "-c", "protocol.file.allow=always", "submodule", "add", dependency.origin, "dep")
    git(self.r.work, "commit", "-qm", "add submodule")
    git(self.r.work, "push", "-q", "origin", self.r.branch)
    git(self.merged, "pull", "--ff-only")
    git(self.merged, "-c", "protocol.file.allow=always", "submodule", "update", "--init")

    git(self.r.work, "update-index", "--cacheinfo", f"160000,{foreign.push('foreign')},dep")
    git(self.r.work, "commit", "-qm", "submodule pin from the other remote")
    target_pin = dependency.push("target")
    git(self.r.work, "update-index", "--cacheinfo", f"160000,{target_pin},dep")
    git(self.r.work, "commit", "-qm", "submodule pin available on origin")
    git(self.r.work, "push", "-q", "origin", self.r.branch)

    with mock.patch.dict(os.environ, {"GIT_ALLOW_PROTOCOL": "file"}):
      self.attempt()

    self.assertEqual(self.history()[-1], (st.DOWNLOADED, "Ready to install"), self.read_status().error)
    self.assertTrue(self.params.get_bool("UpdateAvailable"))
    self.assertEqual(git(Path(up.FINALIZED, "dep"), "rev-parse", "HEAD"), target_pin)

  def test_an_update_goes_through_its_phases_and_is_ready(self):
    new = self.r.push("b")
    self.attempt()
    s = self.read_status()
    self.assertEqual((s.check["result"], s.check["remote"]), (st.AVAILABLE, new))
    self.assertEqual(self.phases[:2], [st.CHECKING, st.DOWNLOADING])
    self.assertIn(st.APPLYING, self.phases)
    self.assertEqual(self.phases[-1], st.FINALIZING)
    self.assertTrue(self.params.get_bool("UpdateAvailable"))
    self.assertTrue(os.path.isfile(os.path.join(up.FINALIZED, ".overlay_consistent")))
    self.assertEqual(self.history(), [(st.FOUND, "Update found"), (st.DOWNLOADED, "Ready to install")])

  def test_a_local_build_ahead_of_origin_is_not_replaced(self):
    local = commit(self.r.build, "deployed")
    git(self.merged, "pull", "-q", self.r.build, self.r.branch)  # the overlay sees the build as it is
    self.attempt()
    s = self.read_status()
    self.assertEqual((s.check["result"], s.check["ahead"], s.check["local"]), (st.KEPT_LOCAL, 1, local))
    self.assertNotIn(st.DOWNLOADING, self.phases)
    self.assertFalse(self.params.get_bool("UpdateAvailable"))
    self.assertFalse(self.params.get_bool("UpdaterFetchAvailable"))
    self.assertFalse(os.path.exists(os.path.join(up.FINALIZED, ".overlay_consistent")))
    self.assertEqual(self.history(), [(st.LOCAL, "Local build kept")])
    self.attempt()  # once per build in history
    self.assertEqual(self.history(), [(st.LOCAL, "Local build kept")])

  def test_a_branch_that_tracks_another_remote_is_checked_on_origin(self):
    """The device's case: the branch tracks a fork that has it, origin doesn't. The stock check found it on the fork
    (a bare ls-remote asks the upstream remote) and its fetch from origin failed, every attempt."""
    fork = os.path.join(self.tmp, "fork.git")
    git(self.tmp, "init", "-q", "--bare", "-b", "bp-fork", fork)
    git(self.r.work, "push", "-q", fork, f"{self.r.branch}:bp-fork")
    self.r.push("on the fork only")
    git(self.r.work, "push", "-q", fork, f"{self.r.branch}:bp-fork")
    git(self.r.origin, "update-ref", f"refs/heads/{self.r.branch}", self.r.first)  # origin keeps only the first commit
    git(self.merged, "remote", "add", "fork", fork)
    git(self.merged, "fetch", "-q", "fork")
    git(self.merged, "checkout", "-q", "-b", "bp-fork", "--track", "fork/bp-fork")
    self.params.put("UpdaterTargetBranch", "bp-fork")
    with mock.patch.object(up, "set_offroad_alert"):
      for _ in range(2):
        self.attempt()
    s = self.read_status()
    self.assertEqual((s.check["result"], s.check["remote"], s.failures, s.error), (st.NOT_ON_ORIGIN, "", 0, {}))
    self.assertNotIn(st.DOWNLOADING, self.phases)
    self.assertFalse(self.params.get_bool("UpdateAvailable"))
    self.assertFalse(self.params.get_bool("UpdaterFetchAvailable"))
    self.assertIsNone(self.params.get("LastUpdateException"))
    self.assertIsNotNone(self.params.get("LastUpdateTime"))  # a check that worked
    self.assertEqual(self.history(), [(st.LOCAL, "Not on origin")])  # once, not per attempt

  def test_a_target_branch_origin_lacks_is_not_a_failure(self):
    self.params.put("UpdaterTargetBranch", "bp-gone")
    self.attempt()
    s = self.read_status()
    self.assertEqual((s.check["result"], s.check["branch"], s.failures), (st.NOT_ON_ORIGIN, "bp-gone", 0))
    self.assertNotIn(st.DOWNLOADING, self.phases)
    self.assertFalse(self.params.get_bool("UpdateAvailable"))
    new = self.r.push("b")  # back on a branch origin has: updates as before
    self.params.put("UpdaterTargetBranch", self.r.branch)
    self.attempt()
    s = self.read_status()
    self.assertEqual((s.check["result"], s.check["remote"]), (st.AVAILABLE, new))
    self.assertTrue(self.params.get_bool("UpdateAvailable"))

  def test_a_failure_then_recovery(self):
    git(self.merged, "remote", "set-url", "origin", os.path.join(self.tmp, "gone.git"))
    self.attempt()
    self.attempt()
    s = self.read_status()
    self.assertEqual((s.failures, s.check["result"]), (2, st.FAILED))
    self.assertIn("gone.git", s.error["text"])
    self.assertIn("does not appear to be a git repository", s.error["reason"])
    self.assertEqual(self.history(), [(st.FAILURE, "Update failed")])  # once per streak
    self.assertEqual(st.read_history(self.params)[-1].detail, s.error["reason"])
    git(self.merged, "remote", "set-url", "origin", self.r.origin)
    self.attempt()
    s = self.read_status()
    self.assertEqual((s.failures, s.error), (0, {}))
    self.assertEqual(self.history()[-1], (st.RECOVERED, "Working again"))

  def test_no_internet_is_not_a_failure(self):
    new = self.r.push("b")
    self.attempt()  # online: the update is found
    offline = "command failed: ['git', 'ls-remote']\nssh: Could not resolve hostname x: Temporary failure in name resolution\n"
    with mock.patch.object(up, "set_offroad_alert") as alert:
      self.updater.set_params(False, 20, offline)
    s = self.read_status()
    self.assertEqual((s.failures, s.error, s.check["result"], s.check["online"]), (0, {}, st.OFFLINE, False))
    self.assertEqual(s.check["reason"], "Can't look up origin's address: is the device online?")
    self.assertEqual(s.check["remote"], new)  # the last check's commit is kept
    self.assertIsNone(self.params.get("LastUpdateException"))
    self.assertNotIn(mock.call("Offroad_UpdateFailed", True), alert.call_args_list)
    self.assertNotIn(st.FAILURE, [k for k, _ in self.history()])
    self.attempt()  # back online: nothing to recover from
    self.assertEqual(self.read_status().check["result"], st.AVAILABLE)
    self.assertNotIn(st.RECOVERED, [k for k, _ in self.history()])

  def test_offline_keeps_an_earlier_failure(self):
    self.updater.set_params(False, 1, DENIED)
    self.updater.set_params(False, 2, "fatal: unable to access 'https://x/': Could not resolve host: github.com")
    s = self.read_status()
    self.assertEqual((s.failures, s.error["reason"], s.check["result"]), (1, "Origin refused this device's SSH key", st.OFFLINE))
    self.assertEqual(self.history(), [(st.FAILURE, "Update failed")])

  def test_a_new_cause_in_a_streak_is_noted(self):
    git(self.merged, "remote", "set-url", "origin", os.path.join(self.tmp, "gone.git"))
    self.attempt()
    self.updater.set_params(False, 2, DENIED)
    s = self.read_status()
    self.assertEqual((s.failures, s.error["reason"]), (2, "Origin refused this device's SSH key"))
    self.assertEqual([e.detail for e in st.read_history(self.params)][-1], "Origin refused this device's SSH key")
    self.assertEqual(len(self.history()), 2)

  def test_an_origin_that_never_answers_is_given_up(self):
    # ssh that connects and then never answers, as the device's did to github.com:22
    hang = os.path.join(self.tmp, "hang.sh")
    Path(hang).write_text("#!/bin/sh\nexec sleep 60\n")
    os.chmod(hang, 0o755)
    os.environ["GIT_SSH_COMMAND"] = hang
    git(self.merged, "remote", "set-url", "origin", "ssh://git@example.invalid/x.git")
    with mock.patch.object(ub, "LS_REMOTE_TIMEOUT", 1.0):
      t = time.monotonic()
      self.attempt()
      self.assertLess(time.monotonic() - t, 15)
    s = self.read_status()
    self.assertIn(st.CHECKING, self.phases)
    # no answer is what a network with no way out looks like: offline, not a failure
    self.assertEqual((s.failures, s.check["result"], s.check["reason"]), (0, st.OFFLINE, "Origin didn't answer within 1 s"))

  def test_failures_and_the_last_check_carry_over_a_restart(self):
    git(self.merged, "remote", "set-url", "origin", os.path.join(self.tmp, "gone.git"))
    self.attempt()
    writer = ub.start(self.params)
    self.assertEqual((writer.status.failures, writer.status.check["result"]), (1, st.FAILED))
    self.assertEqual((writer.status.phase, writer.status.pid), (st.PREPARING, os.getpid()))

  def test_an_install_is_noted_once(self):
    os.makedirs(os.path.join(up.STAGING_ROOT, "old_openpilot"))
    ub._note_install(self.writer)
    ub._note_install(self.writer)
    self.assertEqual(self.history(), [(st.INSTALLED, "Installed")])

  def test_the_wait_says_when_the_next_check_is(self):
    helper = up.WaitTimeHelper()
    self.addCleanup(signal.signal, signal.SIGHUP, signal.SIG_DFL)
    self.addCleanup(signal.signal, signal.SIGUSR1, signal.SIG_DFL)
    helper.ready_event.set()  # returns at once
    before = st.wall_time()
    helper.sleep(90 * 60)
    s = self.read_status()
    self.assertEqual(s.phase, st.IDLE)
    self.assertAlmostEqual(s.next_check, before + 90 * 60, delta=5)

  def test_a_status_that_can_t_be_written_doesn_t_stop_an_update(self):
    self.r.push("b")
    with mock.patch.object(self.params, "put", side_effect=OSError("disk full")):
      self.writer._params = self.params
      self.attempt()
    self.assertTrue(self.params.get_bool("UpdateAvailable"))


if __name__ == "__main__":
  unittest.main()
