import hashlib
import json
import os
from contextlib import contextmanager
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from bluepilot.system import history_guard as hg
from bluepilot.system import software_history as sh

GIT_ENV = {"GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@example.com", "GIT_COMMITTER_NAME": "t",
           "GIT_COMMITTER_EMAIL": "t@example.com", "GIT_CONFIG_COUNT": "1",
           "GIT_CONFIG_KEY_0": "protocol.file.allow", "GIT_CONFIG_VALUE_0": "always"}
CONTINUE = "#!/usr/bin/env bash\n\ncd /data/openpilot\nexec ./launch_openpilot.sh\n"


def git(cwd, *args):
  return subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True, text=True).stdout.strip()


def commit(repo, message, files=None, when=None):
  for name, text in (files or {}).items():
    path = repo / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
  git(repo, "add", "-A")
  env = {**os.environ, **({"GIT_COMMITTER_DATE": when, "GIT_AUTHOR_DATE": when} if when else {})}
  subprocess.run(["git", "commit", "-qm", message, "--allow-empty"], cwd=repo, check=True, env=env)
  return git(repo, "rev-parse", "HEAD")


class FakeDevice(sh.Device):
  def __init__(self, root: Path, offroad=True, updates_disabled=False):
    self.home = root / "bp_history"
    self.continue_sh = root / "continue.sh"
    self.continue_sh.write_text(CONTINUE)
    self.continue_sh.chmod(0o755)
    self.calls: list[str] = []
    self._offroad, self._updates_disabled, self._boot = offroad, updates_disabled, "boot-1"

  def offroad(self):
    return self._offroad

  def reboot(self):
    self.calls.append("reboot")

  @contextmanager
  def updater_stopped(self):
    self.calls.append("updater stopped")
    yield
    self.calls.append("updater released")

  def clear_staging(self, base):
    self.calls.append("clear staging")

  def updates_disabled(self):
    return self._updates_disabled

  def set_updates_disabled(self, value):
    self.calls.append(f"updates disabled {value}")
    self._updates_disabled = value

  def python(self):
    return "python3"

  def boot_id(self):
    return self._boot


class HistoryCase(unittest.TestCase):
  def setUp(self):
    self.enterContext(patch.dict(os.environ, GIT_ENV))
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.panda_origin = self._repo("panda-origin")
    self.p1 = commit(self.panda_origin, "panda one", {"board/main.c": "one"})
    self.opendbc_origin = self._repo("opendbc-origin")
    self.o1 = commit(self.opendbc_origin, "opendbc one", {"opendbc/safety/ford.h": "a", "opendbc/dbc/ford.dbc": "1"})
    self.o2 = commit(self.opendbc_origin, "opendbc two, dbc only", {"opendbc/dbc/ford.dbc": "2"})
    self.o3 = commit(self.opendbc_origin, "opendbc three, safety", {"opendbc/safety/ford.h": "b"})

    self.origin = self._repo("origin")
    git(self.origin, "-c", "protocol.file.allow=always", "submodule", "add", "-q", str(self.panda_origin), "panda")
    git(self.origin, "-c", "protocol.file.allow=always", "submodule", "add", "-q", str(self.opendbc_origin), "opendbc_repo")
    self._pin("opendbc_repo", self.o1)
    self.c0 = commit(self.origin, "zero", {"launch_env.sh": 'export AGNOS_VERSION="12.3"\n', "a.txt": "0"},
                     when="2026-12-12T10:00:00")
    self.c1 = commit(self.origin, "one", {"launch_env.sh": 'export AGNOS_VERSION="12.4"\n', "a.txt": "1"},
                     when="2026-12-13T10:00:00")
    self._pin("opendbc_repo", self.o2)
    self.c2 = commit(self.origin, "two moves opendbc", {"a.txt": "2"}, when="2026-12-14T10:00:00")
    git(self.origin, "checkout", "-q", "-b", "side")
    commit(self.origin, "side work", {"b.txt": "side"}, when="2026-12-15T09:00:00")
    git(self.origin, "checkout", "-q", "main")
    self._pin("opendbc_repo", self.o3)
    commit(self.origin, "three moves opendbc's safety", {"a.txt": "3"}, when="2026-12-15T10:00:00")
    env = {**os.environ, "GIT_COMMITTER_DATE": "2026-12-16T10:00:00", "GIT_AUTHOR_DATE": "2026-12-16T10:00:00"}
    subprocess.run(["git", "merge", "-q", "--no-ff", "-m", "Merge side", "side"], cwd=self.origin, check=True, env=env)
    self.c4 = git(self.origin, "rev-parse", "HEAD")
    self.c3 = git(self.origin, "rev-parse", "HEAD^1")
    git(self.origin, "checkout", "-q", "-b", "stray", self.c2)
    self.stray = commit(self.origin, "never merged", {"c.txt": "stray"})
    git(self.origin, "checkout", "-q", "main")

    self.base = self.root / "checkout"
    git(self.root, "-c", "protocol.file.allow=always", "clone", "-q", "--recurse-submodules", str(self.origin), str(self.base))
    self.device = FakeDevice(self.root)
    self.params = self.root / "params"
    self.params.mkdir()

  def _repo(self, name):
    repo = self.root / name
    repo.mkdir()
    git(repo, "init", "-q", "-b", "main")
    return repo

  def _pin(self, path, sha):
    sub = self.origin / path
    git(sub, "fetch", "-q", "origin")
    git(sub, "checkout", "-q", sha)
    git(self.origin, "add", path)

  def snapshot(self, **kw):
    return sh.snapshot(self.base, self.device, **kw)

  def job(self, action, arg=""):
    return sh.Job(action, self.base, self.device).run(arg)

  def sub_head(self, path):
    return git(self.base / path, "rev-parse", "HEAD")

  def head(self):
    return git(self.base, "rev-parse", "HEAD")

  def branch(self):
    return subprocess.run(["git", "symbolic-ref", "--quiet", "--short", "HEAD"], cwd=self.base, capture_output=True,
                          text=True).stdout.strip()

  def guard(self):
    return hg.run(self.device.home, self.base, self.device.continue_sh, self.params)

  def param(self, key, value):
    (self.params / key).write_text(value)


class TestListing(HistoryCase):
  def test_lists_the_branchs_own_commits_newest_first(self):
    snap = self.snapshot()
    self.assertEqual(snap["branch"], "main")
    self.assertEqual(snap["running"], {"commit": self.c4, "detached": False})
    self.assertEqual(snap["tip"], self.c4)
    self.assertEqual(snap["total"], 5)
    commits = snap["commits"]
    self.assertEqual([c["commit"] for c in commits[:5]], [self.c4, self.c3, self.c2, self.c1, self.c0])
    self.assertTrue(commits[0]["merge"] and commits[0]["running"])
    self.assertEqual(commits[0]["submodules"], [])  # the merge moves nothing against its first parent
    self.assertEqual(commits[1]["submodules"], ["opendbc_repo"])
    self.assertEqual(commits[1]["subject"], "three moves opendbc's safety")
    self.assertEqual(commits[4]["submodules"], ["panda", "opendbc_repo"])  # added with the first commit, .gitmodules order
    self.assertIsNone(snap["rollback"])
    self.assertEqual(snap["actions"], {"refresh": None, "checkout": None, "return": "The comma runs the branch already."})

  def test_pages(self):
    snap = self.snapshot(offset=2, limit=2)
    self.assertEqual([c["commit"] for c in snap["commits"]], [self.c2, self.c1])
    self.assertEqual((snap["offset"], snap["limit"], snap["total"]), (2, 2, 5))

  def test_actions_wait_for_park(self):
    self.device._offroad = False
    self.assertEqual(set(self.snapshot()["actions"].values()), {sh.PARK_FIRST})

  def test_no_continue_script_no_checkout(self):
    self.device.continue_sh.write_text("#!/bin/sh\n./launch.sh\n")
    self.assertIn("boot guard", self.snapshot()["actions"]["checkout"])


class TestPlan(HistoryCase):
  def test_older_commit_reflashes_the_panda_when_safety_differs(self):
    p = sh.plan(self.c1, self.base, self.device)
    self.assertEqual(p["direction"], "older")
    self.assertEqual(p["commits"], 3)
    self.assertEqual(p["submodules"], [{"path": "opendbc_repo", "from": self.o3, "to": self.o1}])
    self.assertEqual((p["panda"], p["pandaReason"]), ("reflash", "opendbc's safety code changes"))
    self.assertFalse(p["fetch"])
    self.assertEqual(p["to"]["subject"], "one")
    self.assertEqual(p["from"]["commit"], self.c4)

  def test_opendbc_without_safety_leaves_the_panda(self):
    before, after = {"panda": self.p1, "opendbc_repo": self.o1}, {"panda": self.p1, "opendbc_repo": self.o2}
    self.assertEqual(sh._panda(self.base, before, after)[0], "unchanged")
    self.assertEqual(sh._panda(self.base, after, {**after, "panda": "f" * 40})[0], "reflash")
    self.assertEqual(sh._panda(self.base, before, {**before, "opendbc_repo": "e" * 40})[0], "unknown")

  def test_refusals(self):
    with self.assertRaisesRegex(sh.HistoryError, "AGNOS 12.3; this comma runs 12.4"):
      sh.plan(self.c0, self.base, self.device)
    with self.assertRaisesRegex(sh.HistoryError, "runs that commit already"):
      sh.plan(self.c4, self.base, self.device)
    with self.assertRaisesRegex(sh.HistoryError, "isn't on main"):
      sh.plan(self.stray, self.base, self.device)
    (self.base / "a.txt").write_text("changed")
    with self.assertRaisesRegex(sh.HistoryError, "has changes: a.txt"):
      sh.plan(self.c1, self.base, self.device)
    git(self.base, "checkout", "-q", "a.txt")
    (self.base / "opendbc_repo" / "opendbc" / "dbc" / "ford.dbc").write_text("mine")
    with self.assertRaisesRegex(sh.HistoryError, "opendbc_repo has changes"):
      sh.plan(self.c1, self.base, self.device)


class TestCheckout(HistoryCase):
  def test_checkout_records_guards_and_restarts(self):
    self.assertEqual(self.job(sh.CHECKOUT, self.c1), 0)
    self.assertEqual(self.head(), self.c1)
    self.assertEqual(self.branch(), "")
    self.assertEqual(self.sub_head("opendbc_repo"), self.o1)
    record = hg.read_record(self.device.home)
    self.assertEqual({k: record[k] for k in ("branch", "previous", "target", "updatesWereOff", "boots", "confirmed")},
                     {"branch": "main", "previous": self.c4, "target": self.c1, "updatesWereOff": False, "boots": 0,
                      "confirmed": False})
    self.assertTrue((self.device.home / hg.GUARD).is_file())
    script = self.device.continue_sh.read_text().splitlines()
    self.assertIn(hg.MARK, script[3])
    self.assertTrue(script[4].startswith("exec "))
    self.assertEqual(self.device.calls, ["updates disabled True", "updater stopped", "clear staging", "updater released", "reboot"])
    job = hg.read_job(self.device.home)
    self.assertEqual((job["state"], job["phase"], job["target"]), (sh.RUNNING, sh.REBOOTING, self.c1))
    snap = self.snapshot()
    self.assertEqual(snap["job"]["phase"], sh.REBOOTING)  # same boot: not done yet
    self.assertEqual(snap["rollback"]["target"], self.c1)
    marks = {c["commit"]: (c["running"], c["previous"]) for c in snap["commits"]}
    self.assertEqual(marks[self.c1], (True, False))
    self.assertEqual(marks[self.c4], (False, True))
    self.device._boot = "boot-2"
    self.assertEqual(self.snapshot()["job"]["state"], sh.DONE)

  def test_a_pin_that_cant_be_fetched_changes_nothing(self):
    git(self.opendbc_origin, "update-ref", "-d", "refs/heads/main")  # o1 is nowhere to fetch from now
    with patch.object(sh, "_have", side_effect=lambda repo, c: c != self.o1 and sh._ok(repo, "cat-file", "-e", f"{c}^{{commit}}")):
      self.assertEqual(self.job(sh.CHECKOUT, self.c1), 1)
    job = hg.read_job(self.device.home)
    self.assertEqual(job["state"], sh.FAILED)
    self.assertIn("Couldn't fetch opendbc_repo", job["error"])
    self.assertEqual((self.head(), self.branch()), (self.c4, "main"))
    self.assertIsNone(hg.read_record(self.device.home))
    self.assertNotIn(hg.MARK, self.device.continue_sh.read_text())
    self.assertEqual(self.device.calls, [])

  def test_a_failed_switch_goes_back(self):
    with patch.object(sh.Job, "_lfs", side_effect=sh.HistoryError("large files broke")):
      self.assertEqual(self.job(sh.CHECKOUT, self.c1), 1)
    self.assertEqual((self.head(), self.branch()), (self.c4, "main"))
    self.assertEqual(self.sub_head("opendbc_repo"), self.o3)
    self.assertIsNone(hg.read_record(self.device.home))
    self.assertNotIn(hg.MARK, self.device.continue_sh.read_text())
    self.assertFalse(self.device._updates_disabled)
    self.assertNotIn("reboot", self.device.calls)
    self.assertIn("large files broke. The comma stays on", hg.read_job(self.device.home)["error"])

  def test_refused_while_driving(self):
    self.device._offroad = False
    self.assertEqual(self.job(sh.CHECKOUT, self.c1), 1)
    self.assertEqual(self.head(), self.c4)

  def test_checking_out_the_commit_before_history_returns_onto_the_branch(self):
    self.job(sh.CHECKOUT, self.c1)
    self.device.calls.clear()
    self.assertEqual(self.job(sh.CHECKOUT, self.c4), 0)
    self.assertEqual((self.head(), self.branch()), (self.c4, "main"))
    self.assertEqual(self.sub_head("opendbc_repo"), self.o3)
    self.assertIsNone(hg.read_record(self.device.home))
    self.assertNotIn(hg.MARK, self.device.continue_sh.read_text())
    self.assertFalse(self.device._updates_disabled)
    self.assertEqual(hg.read_job(self.device.home)["action"], sh.RETURN)


class TestReturn(HistoryCase):
  def test_returns_to_origins_newest_commit(self):
    self.job(sh.CHECKOUT, self.c1)
    p2 = commit(self.panda_origin, "panda two", {"board/main.c": "two"})
    self._pin("panda", p2)
    c5 = commit(self.origin, "five moves panda", {"a.txt": "5"})
    plan = sh.return_plan(self.base, self.device)
    self.assertEqual(plan["to"]["commit"], self.c4)  # as last fetched: the job fetches again
    self.device.calls.clear()
    self.assertEqual(self.job(sh.RETURN), 0)
    self.assertEqual((self.head(), self.branch()), (c5, "main"))
    self.assertEqual(git(self.base, "rev-parse", "--abbrev-ref", "main@{upstream}"), "origin/main")
    self.assertEqual((self.sub_head("panda"), self.sub_head("opendbc_repo")), (p2, self.o3))
    self.assertIsNone(hg.read_record(self.device.home))
    self.assertNotIn(hg.MARK, self.device.continue_sh.read_text())
    self.assertFalse(self.device._updates_disabled)
    self.assertEqual(self.device.calls[-1], "reboot")
    self.device._boot = "boot-2"
    self.assertEqual(self.snapshot()["job"]["state"], sh.DONE)

  def test_without_origin_goes_back_to_the_commit_before_history(self):
    self.job(sh.CHECKOUT, self.c1)
    git(self.base, "remote", "set-url", "origin", str(self.root / "gone"))
    self.assertEqual(self.job(sh.RETURN), 0)
    self.assertEqual((self.head(), self.branch()), (self.c4, "main"))
    self.assertIn("Origin couldn't be reached", hg.read_job(self.device.home)["note"])

  def test_updates_go_back_as_they_were(self):
    self.device._updates_disabled = True
    self.job(sh.CHECKOUT, self.c1)
    self.assertTrue(hg.read_record(self.device.home)["updatesWereOff"])
    self.job(sh.RETURN)
    self.assertTrue(self.device._updates_disabled)


class TestGuard(HistoryCase):
  def setUp(self):
    super().setUp()
    self.assertEqual(self.job(sh.CHECKOUT, self.c1), 0)
    self.param("DisableUpdates", "1")
    self.param("GitCommit", self.c4)  # the manager last started on the commit before

  def test_counts_starts_then_turns_back(self):
    self.assertEqual(self.guard(), "building")
    self.assertEqual(hg.read_job(self.device.home)["phase"], sh.BUILDING)
    self.assertEqual(self.guard(), "building")
    self.assertEqual(hg.read_record(self.device.home)["boots"], 2)
    self.assertEqual(self.guard(), "turned back")
    self.assertEqual((self.head(), self.branch()), (self.c4, "main"))
    self.assertEqual(self.sub_head("opendbc_repo"), self.o3)
    self.assertIsNone(hg.read_record(self.device.home))
    self.assertNotIn(hg.MARK, self.device.continue_sh.read_text())
    self.assertEqual((self.params / "DisableUpdates").read_text(), "0")
    job = hg.read_job(self.device.home)
    self.assertEqual((job["state"], job["phase"]), (sh.FAILED, sh.FAILED))
    self.assertIn("didn't start after 2 tries", job["error"])

  def test_a_started_target_stays(self):
    self.guard()
    self.param("GitCommit", self.c1)
    self.assertEqual(self.guard(), "started")
    self.assertTrue(hg.read_record(self.device.home)["confirmed"])
    self.assertEqual(hg.read_job(self.device.home)["state"], sh.DONE)
    self.param("GitCommit", self.c4)  # whatever later starts write, a started target isn't counted again
    for _ in range(4):
      self.assertEqual(self.guard(), "started")
    self.assertEqual(self.head(), self.c1)

  def test_updates_turned_back_on_return(self):
    self.param("DisableUpdates", "0")
    self.assertEqual(self.guard(), "returned")
    self.assertEqual((self.head(), self.branch()), (self.c4, "main"))
    self.assertEqual((self.params / "DisableUpdates").read_text(), "0")
    self.assertIsNone(hg.read_record(self.device.home))
    self.assertNotIn(hg.MARK, self.device.continue_sh.read_text())
    job = hg.read_job(self.device.home)
    self.assertEqual((job["action"], job["state"], job["target"]), (sh.RETURN, sh.DONE, self.c4))

  def test_return_flag(self):
    (self.device.home / hg.RETURN_FLAG).touch()
    self.assertEqual(self.guard(), "returned")
    self.assertEqual(self.branch(), "main")
    self.assertEqual((self.params / "DisableUpdates").read_text(), "0")  # back as it was before History

  def test_a_checkout_changed_another_way_ends_the_rollback(self):
    git(self.base, "checkout", "-q", "main")
    self.assertEqual(self.guard(), "over")
    self.assertIsNone(hg.read_record(self.device.home))
    self.assertNotIn(hg.MARK, self.device.continue_sh.read_text())

  def test_no_record_removes_its_line(self):
    hg.clear_record(self.device.home)
    self.assertEqual(self.guard(), "no record")
    self.assertNotIn(hg.MARK, self.device.continue_sh.read_text())

  def test_a_failed_return_keeps_the_record_for_the_next_start(self):
    self.param("DisableUpdates", "0")
    with patch.object(hg, "attach", side_effect=hg.GuardError("disk full")):
      self.assertEqual(self.guard(), "return failed")
    self.assertIsNotNone(hg.read_record(self.device.home))
    self.assertIn(hg.MARK, self.device.continue_sh.read_text())

  def test_the_guard_runs_as_a_script(self):
    line = self.device.continue_sh.read_text().splitlines()[3]
    self.assertIn(str(self.device.home / hg.GUARD), line)
    result = subprocess.run([sys.executable, str(self.device.home / hg.GUARD)], capture_output=True, text=True, timeout=60,
                            env={**os.environ, "PYTHONPATH": ""})
    self.assertEqual(result.returncode, 0)  # /data doesn't exist here: it finds no record, says so, and the start goes on


POINTER = "version https://git-lfs.github.com/spec/v1\noid sha256:%s\nsize %d\n"
# An LFS clean filter: a file becomes its pointer, and a pointer stays as it is
CLEAN_TO_POINTER = f"""import hashlib, sys
data = sys.stdin.buffer.read()
if data.startswith(b"version https://git-lfs"):
  sys.stdout.buffer.write(data)
else:
  sys.stdout.write({POINTER!r} % (hashlib.sha256(data).hexdigest(), len(data)))
"""


class TestLfsStatus(unittest.TestCase):
  """The comma's LFS filter (openpilot's lfs.py) turns a file marked LFS into a pointer, so a file marked LFS but
  committed as a plain blob looks changed whenever git hashes it again. A filter that can't run fails the status."""
  BIG = b"large file bytes\n" * 64

  def setUp(self):
    # no global or system git-lfs filter: like the comma, only the repository's own config names one
    self.enterContext(patch.dict(os.environ, {**GIT_ENV, "GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1"}))
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))

  def _lfs_repo(self, name):
    repo = self.root / name
    repo.mkdir()
    git(repo, "init", "-q", "-b", "main")
    (repo / "fixtures").mkdir()
    (repo / "fixtures" / "raw.npz").write_bytes(b"\x93NUMPY raw blob, not a pointer\x00\xff")
    pointer = POINTER % (hashlib.sha256(self.BIG).hexdigest(), len(self.BIG))
    commit(repo, "lfs", {".gitattributes": "*.npz filter=lfs diff=lfs merge=lfs -text\n", "model.npz": pointer})
    return repo

  def _break_filter(self, repo, how="pointer"):
    if how == "pointer":
      script = self.root / "lfs_clean.py"
      script.write_text(CLEAN_TO_POINTER)
      git(repo, "config", "filter.lfs.clean", f"{sys.executable} {script}")
    else:
      git(repo, "config", "filter.lfs.clean", "git-lfs-not-installed clean -- %f")
    git(repo, "config", "filter.lfs.required", "true")

  def _rehash(self, repo, *paths):
    """A stat that no longer matches the index, as when the file is rewritten in the second the index is written."""
    for path in paths:
      os.utime(repo / path, (1, 1))

  def test_plain_blob_marked_lfs_is_no_change(self):
    for how in ("pointer", "missing"):
      with self.subTest(filter=how):
        repo = self._lfs_repo(f"checkout-{how}")
        self._break_filter(repo, how)
        self._rehash(repo, "fixtures/raw.npz", "model.npz")
        self.assertEqual(sh.local_changes(repo), [])

  def test_written_large_file_is_no_change_and_an_edited_one_is(self):
    repo = self._lfs_repo("checkout")
    self._break_filter(repo)
    (repo / "model.npz").write_bytes(self.BIG)
    self._rehash(repo, "model.npz")
    self.assertEqual(sh.local_changes(repo), [])
    (repo / "model.npz").write_bytes(self.BIG[:-1] + b"!")
    self.assertEqual(sh.local_changes(repo), ["model.npz"])
    (repo / "fixtures" / "raw.npz").write_bytes(b"edited")
    self.assertEqual(sh.local_changes(repo), ["fixtures/raw.npz", "model.npz"])

  def test_submodule_with_plain_blob_marked_lfs(self):
    sub_origin = self._lfs_repo("sub-origin")
    base = self.root / "base"
    base.mkdir()
    git(base, "init", "-q", "-b", "main")
    git(base, "-c", "protocol.file.allow=always", "submodule", "add", "-q", str(sub_origin), "opendbc_repo")
    commit(base, "pin")
    sub = base / "opendbc_repo"
    self._break_filter(sub)
    self._rehash(sub, "fixtures/raw.npz")
    self.assertEqual(sh.submodule_problems(base), [])
    (sub / "fixtures" / "raw.npz").write_bytes(b"edited")
    self.assertEqual(sh.submodule_problems(base), ["opendbc_repo has changes"])


class TestHook(unittest.TestCase):
  def setUp(self):
    self.dir = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.script = self.dir / "continue.sh"
    self.script.write_text(CONTINUE)
    self.script.chmod(0o755)

  def test_install_is_idempotent_and_removable(self):
    line = hg.hook_line(self.dir, "python3")
    self.assertTrue(hg.install_hook(line, self.script))
    self.assertFalse(hg.install_hook(line, self.script))
    self.assertEqual(self.script.read_text().count(hg.MARK), 1)
    self.assertEqual(self.script.stat().st_mode & 0o777, 0o755)
    subprocess.run(["bash", "-n", str(self.script)], check=True)
    self.assertTrue(hg.remove_hook(self.script))
    self.assertEqual(self.script.read_text(), CONTINUE)

  def test_needs_an_exec_line(self):
    self.script.write_text("#!/bin/sh\n./launch.sh\n")
    with self.assertRaisesRegex(hg.GuardError, "no exec line"):
      hg.install_hook(hg.hook_line(self.dir), self.script)

  def test_the_line_runs_in_a_set_e_script(self):
    guard = self.dir / hg.GUARD
    guard.write_text("import sys\nprint('guarded')\nsys.exit(3)\n")
    self.script.write_text("#!/usr/bin/env bash\nset -e\nexec echo started\n")
    hg.install_hook(hg.hook_line(self.dir, sys.executable), self.script)
    out = subprocess.run(["bash", str(self.script)], capture_output=True, text=True, timeout=30)
    self.assertEqual(out.stdout.strip(), "started")
    self.assertIn("guarded", (self.dir / hg.LOG).read_text())

  def test_record_round_trip_rejects_junk(self):
    self.assertIsNone(hg.read_record(self.dir))
    (self.dir / hg.RECORD).write_text(json.dumps({"version": 1, "branch": "b", "previous": "x", "target": "y"}))
    self.assertIsNone(hg.read_record(self.dir))


if __name__ == "__main__":
  unittest.main()
