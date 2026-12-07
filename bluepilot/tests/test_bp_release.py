"""The BluePilot release job's rules (.github/bp_release.py, #227)."""
import contextlib
import importlib.util
import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import yaml

from openpilot.common.basedir import BASEDIR

GITHUB_DIR = Path(BASEDIR) / ".github"
GIT_ENV = {"GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@t", "GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@t"}


def load_script():
  sys.path.insert(0, str(GITHUB_DIR))  # the script imports bpx_sync from its own folder
  spec = importlib.util.spec_from_file_location("bp_release", GITHUB_DIR / "bp_release.py")
  assert spec and spec.loader
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


rel = load_script()


class TestParseTag(unittest.TestCase):
  def test_a_release_tag(self):
    self.assertEqual(rel.parse_tag("v7.1.0", "v"), (7, 1, 0))
    self.assertEqual(rel.parse_tag("v10.12.3", "v"), (10, 12, 3))

  def test_anything_else_is_refused(self):
    for tag in ("v7.1", "7.1.0", "v7.1.0-rc1", "v7.01.0", "v7.1.0\n", "v7.1.0;rm -rf /", "bpx-test/v7.1.0", ""):
      with self.subTest(tag=tag), self.assertRaisesRegex(rel.Refused, "isn't a release tag: use vMAJOR.MINOR.PATCH"):
        rel.parse_tag(tag, "v")

  def test_another_prefix(self):
    self.assertEqual(rel.parse_tag("bpx-test/v7.1.0", "bpx-test/v"), (7, 1, 0))
    with self.assertRaises(rel.Refused):
      rel.parse_tag("v7.1.0", "bpx-test/v")


A, B, OLD = "a" * 40, "b" * 40, "c" * 40
CFG = rel.Config()


def facts(**kw):
  """A green bp-dev commit A with BPVERSION 7.1.0 and no branches or other tags yet (a bp-current given is on 7.0.0)."""
  return rel.Facts(**{"commit": A, "bpversion": "7.1.0", "on_source": True, "version_branch": None, "current": None,
                      "tags": ["v7.1.0"], "not_green": [], "current_bpversion": "7.0.0", **kw})


class TestNewVersion(unittest.TestCase):
  def test_creates_the_version_branch_and_bp_current(self):
    self.assertEqual(rel.plan((7, 1, 0), facts(), CFG), [rel.Update("bp-7.1", A, None), rel.Update("bp-current", A, None)])

  def test_moves_bp_current_from_the_last_release(self):
    self.assertEqual(rel.plan((7, 2, 0), facts(bpversion="7.2.0", current=OLD, tags=["v7.1.0", "v7.1.1", "v7.2.0"]), CFG),
                     [rel.Update("bp-7.2", A, None), rel.Update("bp-current", A, OLD)])

  def test_the_commit_must_be_on_bp_dev(self):
    with self.assertRaisesRegex(rel.Refused, "v7.1.0 is a new version, but aaaaaaaa isn't on bp-dev: tag a bp-dev commit"):
      rel.plan((7, 1, 0), facts(on_source=False), CFG)

  def test_a_version_is_released_once(self):
    with self.assertRaisesRegex(rel.Refused, "bp-7.1 already exists at bbbbbbbb: .*release a fix as a patch tag on bp-7.1"):
      rel.plan((7, 1, 0), facts(version_branch=B), CFG)

  def test_a_repeated_run_writes_nothing(self):
    self.assertEqual(rel.plan((7, 1, 0), facts(version_branch=A, current=A), CFG), [])

  def test_nothing_to_write_still_needs_green_checks(self):
    # a patch on an older version writes no branch: the checks are the only gate before its release is published
    with self.assertRaisesRegex(rel.Refused, "push checks aren't all green"):
      rel.plan((7, 1, 0), facts(version_branch=A, current=A, not_green=["tests / unit tests"]), CFG)

  def test_an_older_new_version_leaves_bp_current(self):
    # 7.1.0 released after 7.2.0: its branch is created, bp-current stays on 7.2
    self.assertEqual(rel.plan((7, 1, 0), facts(current=OLD, tags=["v7.1.0", "v7.2.0"]), CFG), [rel.Update("bp-7.1", A, None)])


class TestHighestRelease(unittest.TestCase):
  def test_versions_compare_as_numbers(self):
    self.assertEqual(rel.plan((7, 9, 0), facts(bpversion="7.9.0", current=OLD, tags=["v7.9.0", "v7.10.0"]), CFG), [rel.Update("bp-7.9", A, None)])
    self.assertEqual(rel.plan((7, 10, 0), facts(bpversion="7.10.0", current=OLD, tags=["v7.9.0", "v7.10.0"]), CFG),
                     [rel.Update("bp-7.10", A, None), rel.Update("bp-current", A, OLD)])

  def test_names_the_release_that_keeps_bp_current(self):
    self.assertEqual(rel.higher_release((7, 9, 0), ["v7.9.0", "v7.10.0", "v7.10.1", "v7.8.3"], "v"), "v7.10.1")
    self.assertIsNone(rel.higher_release((7, 10, 1), ["v7.9.0", "v7.10.0", "v7.10.1", "bpx-test/v9.0.0"], "v"))


class TestCurrentNeverMovesBack(unittest.TestCase):
  def test_a_higher_version_on_bp_current_keeps_it(self):
    # bp-7.2 deleted: no tag says 7.2 was released, bp-current's own BPVERSION still does
    f = facts(bpversion="7.1.1", on_source=False, version_branch=A, current=OLD, current_bpversion="7.2.0", tags=["v7.1.1"])
    self.assertEqual(rel.plan((7, 1, 1), f, CFG), [])
    self.assertEqual(rel.current_stays((7, 1, 1), f, CFG), "bp-current doesn't move: it is at 7.2.0, a higher version.")

  def test_a_missing_bp_current_isnt_created_below_a_higher_release(self):
    f = facts(bpversion="7.1.1", on_source=False, version_branch=A, current=None, tags=["v7.1.1", "v7.2.0"])
    self.assertEqual(rel.plan((7, 1, 1), f, CFG), [])

  def test_an_unreadable_bpversion_on_bp_current_refuses(self):
    for bad in (None, "7.2", "v7.2.0", "7.2.0\nx"):
      with self.subTest(bpversion=bad), self.assertRaisesRegex(
          rel.Refused, "^BPVERSION on bp-current .cccccccc. is missing or isn't MAJOR.MINOR.PATCH: put bp-current right by hand"):
        rel.plan((7, 1, 0), facts(current=OLD, current_bpversion=bad), CFG)

  def test_a_release_is_never_re_pointed(self):
    with self.assertRaisesRegex(rel.Refused, "^bp-current already has 7.1.0 at another commit .cccccccc.: a release is never re-pointed"):
      rel.plan((7, 1, 0), facts(current=OLD, current_bpversion="7.1.0"), CFG)


class TestPatch(unittest.TestCase):
  def patch(self, **kw):
    return facts(**{"bpversion": "7.1.1", "on_source": False, "version_branch": A, "current": OLD, "tags": ["v7.1.0", "v7.1.1"], **kw})

  def test_the_latest_version_moves_bp_current_only(self):
    self.assertEqual(rel.plan((7, 1, 1), self.patch(), CFG), [rel.Update("bp-current", A, OLD)])

  def test_an_older_version_leaves_bp_current(self):
    self.assertEqual(rel.plan((7, 1, 1), self.patch(tags=["v7.1.0", "v7.1.1", "v7.2.0"]), CFG), [])

  def test_the_commit_must_be_the_version_branch_tip(self):
    with self.assertRaisesRegex(rel.Refused, "v7.1.1 is a patch, but aaaaaaaa isn't the tip of bp-7.1 .bbbbbbbb.: tag the tip of bp-7.1"):
      rel.plan((7, 1, 1), self.patch(version_branch=B), CFG)

  def test_the_version_branch_must_exist(self):
    with self.assertRaisesRegex(rel.Refused, "v7.1.1 is a patch, but there is no branch bp-7.1: release v7.1.0 first"):
      rel.plan((7, 1, 1), self.patch(version_branch=None), CFG)


class TestEveryRelease(unittest.TestCase):
  def test_the_tag_must_match_bpversion(self):
    with self.assertRaisesRegex(rel.Refused, "v7.1.0 doesn't match BPVERSION in aaaaaaaa .7.0.0.: set BPVERSION to 7.1.0 in a PR"):
      rel.plan((7, 1, 0), facts(bpversion="7.0.0"), CFG)

  def test_bpversion_must_be_a_version(self):
    # the file's content is never shown unless it is one
    for bad in (None, "", "7.1", "v7.1.0", "07.1.0", "7.1.0\n::error::x", "7.1.0 "):
      with self.subTest(bpversion=bad), self.assertRaisesRegex(
          rel.Refused, "^BPVERSION in aaaaaaaa is missing or isn't MAJOR.MINOR.PATCH: fix it in a PR, or tag a commit that has a good one.$"):
        rel.plan((7, 1, 0), facts(bpversion=bad), CFG)

  def test_the_checks_must_be_green(self):
    msg = "aaaaaaaa's push checks aren't all green .tests / unit tests, install smoke.: wait for them and run the job again, or fix them"
    with self.assertRaisesRegex(rel.Refused, msg):
      rel.plan((7, 1, 0), facts(not_green=["tests / unit tests", "install smoke"]), CFG)


class TestHighlights(unittest.TestCase):
  """The top of the published notes: the version's BP_CHANGES.json entry, as the device's Changes dialog shows it."""
  def test_an_entry(self):
    changes = {"versions": {"7.2.0": {"agnos_version": "20.6", "changes": ["Faster boot", "New look|C4"], "fixes": [],
                                      "removals": ["Old toggle|C3X|C4"], "known_issues": ["Slow first boot"]},
                            "7.1.0": {"changes": ["Not this one"]}}}
    self.assertEqual(rel.highlights(changes, "7.2.0"), "\n".join([
      "## Highlights",
      "",
      "AGNOS 20.6",
      "",
      "### New and changed",
      "- Faster boot",
      "- New look (comma four)",
      "",
      "### Removed",
      "- Old toggle (comma 3X, comma four)",
      "",
      "### Known issues",
      "- Slow first boot",
      "",
    ]))

  def test_the_sections_are_the_dialogs(self):
    from openpilot.selfdrive.ui.bp.lib.update_notes import BP_CATEGORIES
    self.assertEqual(rel.SECTIONS, tuple((key, title) for key, title, _ in BP_CATEGORIES))

  def test_wrong_shapes_are_skipped_as_the_dialog_skips_them(self):
    entry = {"agnos_version": "20.6", "changes": "not a list", "fixes": [1, None, "", "  ", ["x"], "A fix"], "removals": [3]}
    self.assertEqual(rel.highlights({"versions": {"7.2.0": entry}}, "7.2.0"), "## Highlights\n\nAGNOS 20.6\n\n### Fixes\n- A fix\n")
    for changes in ([], {"versions": []}, {"versions": {"7.2.0": ["x"]}}, {"versions": {"7.2.0": "x"}}):
      with self.subTest(changes=changes):
        self.assertEqual(rel.highlights(changes, "7.2.0"), "")

  def test_no_entry_gives_no_text(self):
    self.assertEqual(rel.highlights({"versions": {"7.1.0": {"changes": ["x"]}}}, "7.2.0"), "")
    self.assertEqual(rel.highlights({}, "7.2.0"), "")


PUSH, PR = 1, 2  # check suite IDs: one push run, one PR run


def run(name, conclusion="success", suite=PUSH, status="completed"):
  return {"name": name, "status": status, "conclusion": conclusion if status == "completed" else None, "suite": suite}


GREEN = [run(n) for n in ("tests / build release", "tests / static analysis", "tests / unit tests", "install smoke")]


class TestNotGreen(unittest.TestCase):
  def test_all_four_passed_on_push(self):
    self.assertEqual(rel.not_green(GREEN + [run("tests / build macOS", "failure"), run("bluepilot-hooks", "failure", PR)], {PUSH}), [])

  def test_process_replay_is_not_a_push_gate(self):
    # the PR check is: a bp-dev push run publishes references instead of comparing
    self.assertEqual(rel.not_green(GREEN + [run("tests / process replay", "failure")], {PUSH}), [])

  def test_a_pr_run_does_not_count(self):
    runs = [r for r in GREEN if r["name"] != "install smoke"] + [run("install smoke", suite=PR)]
    self.assertEqual(rel.not_green(runs, {PUSH}), ["install smoke"])

  def test_missing_running_failed_and_skipped_are_not_green(self):
    runs = [run("tests / static analysis", status="in_progress"), run("tests / unit tests", "failure"), run("install smoke", "skipped")]
    self.assertEqual(rel.not_green(runs, {PUSH}), ["tests / build release", "tests / static analysis", "tests / unit tests", "install smoke"])

  def test_a_second_copy_still_running_doesnt_hold_back_a_check_that_passed(self):
    # the release job creates the version branch, which starts a second push run on the tagged commit
    again = [run(r["name"], suite=3, status="in_progress") for r in GREEN]
    self.assertEqual(rel.not_green(GREEN + again, {PUSH, 3}), [])
    self.assertEqual(rel.not_green(again, {3}), [r["name"] for r in GREEN])  # running only: not green

  def test_every_push_copy_must_pass(self):
    # the same commit pushed to two branches runs twice
    self.assertEqual(rel.not_green(GREEN + [run("install smoke", "failure", 3)], {PUSH, 3}), ["install smoke"])


TEST_ENV = {"SOURCE_BRANCH": "bpx-test/dev", "CURRENT_BRANCH": "bpx-test/current", "BRANCH_PREFIX": "bpx-test/bp-", "TAG_PREFIX": "bpx-test/v"}


class TestConfig(unittest.TestCase):
  def test_defaults(self):
    self.assertEqual(rel.config({"SOURCE_BRANCH": "", "TAG": "v7.1.0"}), rel.Config("bp-dev", "bp-current", "bp-", "v"))

  def test_throwaway_names(self):
    self.assertEqual(rel.config(TEST_ENV), rel.Config("bpx-test/dev", "bpx-test/current", "bpx-test/bp-", "bpx-test/v"))
    # reading a real branch is fine: only the names written must be throwaway ones
    self.assertEqual(rel.config({**TEST_ENV, "SOURCE_BRANCH": "bp-7.1-dev"}).source, "bp-7.1-dev")

  def test_an_override_never_writes_a_real_branch(self):
    for env in ({"CURRENT_BRANCH": "bp-dev"}, {"TAG_PREFIX": "x"}, {**TEST_ENV, "BRANCH_PREFIX": "bp-"},
                {**TEST_ENV, "CURRENT_BRANCH": "bp-current"}, {"SOURCE_BRANCH": "bp-7.1-dev"}):
      with self.subTest(env=env), self.assertRaisesRegex(rel.Refused, "Other names are for tests only: .* with bpx-test/"):
        rel.config(env)

  def test_names_are_plain(self):
    for bad in ("bpx-test/a:refs/heads/bp-dev", "bpx-test/a b", "bpx-test/$(x)", "bpx-test/a..b"):
      with self.subTest(bad=bad), self.assertRaisesRegex(rel.Refused, "isn't a plain branch or tag name"):
        rel.config({**TEST_ENV, "CURRENT_BRANCH": bad})


class Origin:
  """A bare repo standing in for GitHub, a work clone to build history in, and a fresh clone the job runs in."""
  def __init__(self, test):
    tmp = tempfile.TemporaryDirectory()
    test.addCleanup(tmp.cleanup)
    root = Path(tmp.name)
    self.bare, self.work, self.job = root / "origin.git", root / "work", root / "job"
    self.git("init", "-q", "--bare", "-b", "bp-dev", str(self.bare), cwd=root)
    self.git("clone", "-q", str(self.bare), str(self.work), cwd=root)
    self.git("symbolic-ref", "HEAD", "refs/heads/bp-dev")

  def git(self, *args, cwd=None):
    return subprocess.run(["git", "-c", "commit.gpgsign=false", "-c", "tag.gpgsign=false", *args], cwd=cwd or self.work, check=True,
                          capture_output=True, text=True, env={**os.environ, **GIT_ENV}).stdout.strip()

  def commit(self, bpversion, branch="bp-dev", changes=None):
    """A commit on the branch's own tip; a new branch starts where the work clone is. changes: its BP_CHANGES.json (a
    str is written as it is)."""
    if self.git("symbolic-ref", "--short", "HEAD") != branch:
      exists = subprocess.run(["git", "rev-parse", "-q", "--verify", f"refs/heads/{branch}"], cwd=self.work, capture_output=True).returncode == 0
      unborn = subprocess.run(["git", "rev-parse", "-q", "--verify", "HEAD"], cwd=self.work, capture_output=True).returncode != 0
      self.git("checkout", "-q", *([] if exists else ["--orphan"] if unborn else ["-b"]), branch)
    (self.work / "BPVERSION").write_text(bpversion + "\n")
    self.git("add", "BPVERSION")
    if changes is not None:
      (self.work / "BP_CHANGES.json").write_text(changes if isinstance(changes, str) else json.dumps(changes))
      self.git("add", "BP_CHANGES.json")
    self.git("commit", "-q", "--allow-empty", "-m", bpversion)
    self.git("push", "-q", "origin", branch)
    return self.git("rev-parse", "HEAD")

  def tag(self, name, sha):
    self.git("tag", "-a", "-m", name, name, sha)  # annotated, as a release with notes is
    self.git("push", "-q", "origin", name)

  def heads(self):
    out = self.git("ls-remote", "--heads", str(self.bare))
    return {ref.removeprefix("refs/heads/"): sha for sha, ref in (line.split("\t") for line in out.splitlines())}

  def clone_job(self):
    self.git("clone", "-q", str(self.bare), str(self.job), cwd=self.work.parent)
    return rel.Git(self.job)


class FakeGh:
  """The two API reads: the commit's push runs and its check runs, after gh's jq filter. Green unless told otherwise."""
  def __init__(self, failing=()):
    self.failing = failing

  def __call__(self, token, *args, check=True):
    url = next(a for a in args if a.startswith("repos/"))
    if "/actions/runs" in url:
      return "1"
    assert "/check-runs" in url, url
    return "\n".join(json.dumps({"name": n, "status": "completed", "conclusion": "failure" if n in self.failing else "success", "suite": 1})
                     for n in rel.REQUIRED)


class TestRelease(unittest.TestCase):
  def setUp(self):
    self.o = Origin(self)
    patches = [mock.patch.object(rel, "gh", FakeGh()), mock.patch.object(rel, "push_url", lambda token, repo: str(self.o.bare))]
    for p in patches:
      p.start()
      self.addCleanup(p.stop)

  def release(self, tag, **env):
    return rel.release({"TAG": tag, "GH_TOKEN": "read", "BP_TOKEN": "write", **env}, self.o.clone_job())

  def test_a_new_version_then_a_repeated_run(self):
    a = self.o.commit("7.1.0")
    self.o.tag("v7.1.0", a)
    self.release("v7.1.0")
    self.assertEqual(self.o.heads(), {"bp-dev": a, "bp-7.1": a, "bp-current": a})
    self.o.job = self.o.job.with_name("job2")
    self.release("v7.1.0")
    self.assertEqual(self.o.heads(), {"bp-dev": a, "bp-7.1": a, "bp-current": a})

  def test_the_next_version_after_a_patch_moves_bp_current_back_onto_bp_dev(self):
    a = self.o.commit("7.1.0")
    self.o.tag("v7.1.0", a)
    self.release("v7.1.0")
    fix = self.o.commit("7.1.1", branch="bp-7.1")
    self.o.tag("v7.1.1", fix)
    self.o.job = self.o.job.with_name("job2")
    self.release("v7.1.1")
    self.assertEqual(self.o.heads()["bp-current"], fix)
    b = self.o.commit("7.2.0")  # on bp-dev: not a descendant of the patch, so bp-current's move is forced
    self.assertFalse(rel.Git(self.o.work).is_ancestor(fix, b))
    self.o.tag("v7.2.0", b)
    self.o.job = self.o.job.with_name("job3")
    self.release("v7.2.0")
    self.assertEqual(self.o.heads(), {"bp-dev": b, "bp-7.1": fix, "bp-7.2": b, "bp-current": b})

  def test_a_dry_run_writes_nothing(self):
    a = self.o.commit("7.1.0")
    self.o.tag("v7.1.0", a)
    self.release("v7.1.0", DRY_RUN="true")
    self.assertEqual(self.o.heads(), {"bp-dev": a})

  def test_a_refused_release_writes_nothing(self):
    a = self.o.commit("7.1.0")
    self.o.tag("v7.1.0", a)
    with mock.patch.object(rel, "gh", FakeGh(failing=["install smoke"])), self.assertRaisesRegex(rel.Refused, "install smoke"):
      self.release("v7.1.0")
    self.assertEqual(self.o.heads(), {"bp-dev": a})

  def test_a_branch_that_moved_since_the_job_looked_stops_the_whole_push(self):
    a = self.o.commit("7.1.0")
    self.o.tag("v7.1.0", a)
    self.release("v7.1.0")
    between = self.o.commit("7.1.0")
    b = self.o.commit("7.2.0")
    self.o.tag("v7.2.0", b)
    gather = rel.gather
    def gather_then_someone_moves_bp_current(*args, **kw):
      facts = gather(*args, **kw)
      # still an ancestor of b: without the lease the push would fast-forward over it
      self.o.git("push", "-q", "origin", f"{between}:refs/heads/bp-current")
      return facts
    self.o.job = self.o.job.with_name("job2")
    with mock.patch.object(rel, "gather", gather_then_someone_moves_bp_current), self.assertRaises(subprocess.CalledProcessError):
      self.release("v7.2.0")
    self.assertEqual(self.o.heads(), {"bp-dev": b, "bp-7.1": a, "bp-current": between})  # no bp-7.2 either

  def test_the_tag_must_exist(self):
    self.o.commit("7.1.0")
    with self.assertRaisesRegex(rel.Refused, "There is no tag v7.1.0: push the tag first"):
      self.release("v7.1.0")

  def test_only_tags_on_their_version_branch_count_as_released(self):
    a = self.o.commit("7.1.0")
    self.o.tag("v99.0.0", a)  # stray: no bp-99.0
    self.o.tag("v7.1.0", a)
    self.release("v7.1.0")
    b = self.o.commit("7.2.0")
    self.o.tag("v7.5.0", b)  # refused: bp-7.5 exists, but it doesn't hold the tag's commit
    self.o.git("push", "-q", "origin", f"{a}:refs/heads/bp-7.5")
    self.o.tag("v7.2.0", b)
    self.o.job = self.o.job.with_name("job2")
    self.release("v7.2.0")
    self.assertEqual(self.o.heads()["bp-current"], b)

  def test_a_patch_on_an_older_version_says_what_keeps_bp_current(self):
    a = self.o.commit("7.1.0")
    self.o.tag("v7.1.0", a)
    self.release("v7.1.0")
    b = self.o.commit("7.2.0")
    self.o.tag("v7.2.0", b)
    self.o.job = self.o.job.with_name("job2")
    self.release("v7.2.0")
    fix = self.o.commit("7.1.1", branch="bp-7.1")
    self.o.tag("v7.1.1", fix)
    self.o.job = self.o.job.with_name("job3")
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      self.release("v7.1.1")
    self.assertEqual(self.o.heads(), {"bp-dev": b, "bp-7.1": fix, "bp-7.2": b, "bp-current": b})
    self.assertTrue("bp-current doesn't move: v7.2.0 is a higher release." in out.getvalue(), out.getvalue())

  def test_an_older_patch_after_its_newer_version_branch_was_deleted(self):
    a = self.o.commit("7.1.0")
    self.o.tag("v7.1.0", a)
    self.release("v7.1.0")
    b = self.o.commit("7.2.0")
    self.o.tag("v7.2.0", b)
    self.o.job = self.o.job.with_name("job2")
    self.release("v7.2.0")
    self.o.git("push", "-q", "origin", ":refs/heads/bp-7.2")
    fix = self.o.commit("7.1.1", branch="bp-7.1")
    self.o.tag("v7.1.1", fix)
    self.o.job = self.o.job.with_name("job3")
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      self.release("v7.1.1")
    self.assertEqual(self.o.heads(), {"bp-dev": b, "bp-7.1": fix, "bp-current": b})
    self.assertTrue("bp-current doesn't move: it is at 7.2.0, a higher version." in out.getvalue(), out.getvalue())

  def published(self, tag, **env):
    """What the publish step gets from the run: the notes file's text and the step outputs."""
    with tempfile.TemporaryDirectory() as tmp:
      notes, out = Path(tmp) / "notes.md", Path(tmp) / "out"
      out.write_text("")
      self.release(tag, NOTES_FILE=str(notes), GITHUB_OUTPUT=str(out), **env)
      return notes.read_text(), out.read_text().splitlines()

  def test_a_new_version_is_published_as_latest_with_its_highlights(self):
    a = self.o.commit("7.1.0", changes={"versions": {"7.1.0": {"changes": ["New thing"]}}})
    self.o.tag("v7.1.0", a)
    self.assertEqual(self.published("v7.1.0"), ("## Highlights\n\n### New and changed\n- New thing\n", ["latest=true", "draft=false"]))

  def test_a_patch_on_an_older_version_is_not_latest_and_reads_the_tagged_commits_notes(self):
    a = self.o.commit("7.1.0")
    self.o.tag("v7.1.0", a)
    self.release("v7.1.0")
    b = self.o.commit("7.2.0", changes={"versions": {}})  # bp-dev, the checkout's branch, has no 7.1.1 entry
    self.o.tag("v7.2.0", b)
    self.o.job = self.o.job.with_name("job2")
    self.release("v7.2.0")
    fix = self.o.commit("7.1.1", branch="bp-7.1", changes={"versions": {"7.1.1": {"fixes": ["A fix"]}}})
    self.o.tag("v7.1.1", fix)
    self.o.job = self.o.job.with_name("job3")
    self.assertEqual(self.published("v7.1.1"), ("## Highlights\n\n### Fixes\n- A fix\n", ["latest=false", "draft=false"]))

  def test_no_bp_changes_json_publishes_the_generated_list_only(self):
    a = self.o.commit("7.1.0")
    self.o.tag("v7.1.0", a)
    self.assertEqual(self.published("v7.1.0"), ("", ["latest=true", "draft=false"]))

  def test_a_repeated_run_gives_the_same_answer(self):
    a = self.o.commit("7.1.0")
    self.o.tag("v7.1.0", a)
    self.release("v7.1.0")
    self.o.job = self.o.job.with_name("job2")
    self.assertEqual(self.published("v7.1.0"), ("", ["latest=true", "draft=false"]))

  def test_test_names_always_leave_a_draft(self):
    # the draft comes from the names, not the tag's shape: test branch names with the real tag prefix still draft
    a = self.o.commit("7.1.0")
    self.o.tag("v7.1.0", a)
    test_branches = {"CURRENT_BRANCH": "bpx-test/current", "BRANCH_PREFIX": "bpx-test/bp-"}
    self.assertEqual(self.published("v7.1.0", **test_branches)[1], ["latest=true", "draft=true"])
    b = self.o.commit("7.2.0", branch="bpx-test/dev")
    self.o.tag("bpx-test/v7.2.0", b)
    self.o.job = self.o.job.with_name("job2")
    self.assertEqual(self.published("bpx-test/v7.2.0", **TEST_ENV)[1], ["latest=true", "draft=true"])

  def test_an_unreadable_bp_changes_json_still_releases_with_the_generated_list_only(self):
    a = self.o.commit("7.1.0", changes='{"versions": {"7.1.0": ')
    self.o.tag("v7.1.0", a)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      self.assertEqual(self.published("v7.1.0"), ("", ["latest=true", "draft=false"]))
    self.assertEqual(self.o.heads(), {"bp-dev": a, "bp-7.1": a, "bp-current": a})
    self.assertTrue(f"BP_CHANGES.json in {a[:8]} isn't valid JSON: the notes are the generated list only." in out.getvalue(),
                    out.getvalue())

  def test_throwaway_names_with_no_current_branch_yet(self):
    a = self.o.commit("7.1.0", branch="bpx-test/dev")
    self.o.tag("bpx-test/v7.1.0", a)
    self.release("bpx-test/v7.1.0", **TEST_ENV)
    self.assertEqual(self.o.heads(), {"bpx-test/dev": a, "bpx-test/bp-7.1": a, "bpx-test/current": a})


class TestWorkflow(unittest.TestCase):
  """The App key never reaches a run started by a tag push: that run uses the tagged commit's workflow file."""
  def setUp(self):
    self.jobs = yaml.safe_load((GITHUB_DIR / "workflows" / "bp-release.yml").read_text())["jobs"]

  def test_a_tag_push_only_starts_a_run_on_the_default_branch(self):
    job = self.jobs["dispatch"]
    self.assertTrue("github.event_name == 'push'" in job["if"])
    self.assertNotIn("environment", job)
    self.assertEqual(job["permissions"], {"actions": "write"})
    self.assertEqual([list(step) for step in job["steps"]], [["env", "run"]])  # no checkout, no action
    self.assertNotIn("${{", job["steps"][0]["run"])

  def test_the_release_runs_only_when_dispatched(self):
    job = self.jobs["release"]
    self.assertTrue("github.event_name == 'workflow_dispatch'" in job["if"])
    self.assertEqual(job["environment"], "bpx-sync")

  def dispatch(self, tag):
    """Run the dispatch step's script with a fake gh; the gh arguments, or None when it refused."""
    with tempfile.TemporaryDirectory() as tmp:
      log = Path(tmp) / "gh.log"
      (Path(tmp) / "gh").write_text(f'#!/bin/sh\nprintf "%s\\n" "$@" > {log}\n')
      (Path(tmp) / "gh").chmod(0o755)
      step = self.jobs["dispatch"]["steps"][0]
      env = {**os.environ, **{k: str(v) for k, v in step["env"].items()}, "TAG": tag, "REPO": "o/r", "DEFAULT_BRANCH": "bp-dev",
             "PATH": f"{tmp}:{os.environ['PATH']}"}
      ok = subprocess.run(["bash", "-e", "-c", step["run"]], env=env, capture_output=True).returncode == 0
      return log.read_text().splitlines() if ok else None

  def step(self, name):
    return next(s for s in self.jobs["release"]["steps"] if s.get("name") == name)

  def test_the_publish_step_reads_the_release_steps_outputs(self):
    release, publish = self.step("Release"), self.step("Publish the GitHub release")
    self.assertEqual(release["id"], "release")
    self.assertEqual(publish["env"]["LATEST"], "${{ steps.release.outputs.latest }}")
    self.assertEqual(publish["env"]["DRAFT"], "${{ steps.release.outputs.draft }}")
    self.assertEqual(release["env"]["NOTES_FILE"], publish["env"]["NOTES_FILE"])

  def publish(self, tag, latest="true", draft="false", existing=""):
    """Run the publish step's script with a fake gh (existing: its release list) and git (the earlier tag is v7.0.0); the
    `gh release create` arguments, or None when it created nothing."""
    step = self.step("Publish the GitHub release")
    with tempfile.TemporaryDirectory() as tmp:
      log = Path(tmp) / "gh.log"
      (Path(tmp) / "releases").write_text(existing)
      (Path(tmp) / "gh").write_text(f'#!/bin/sh\nif [ "$2" = list ]; then cat {tmp}/releases; else printf "%s\\n" "$@" > {log}; fi\n')
      (Path(tmp) / "git").write_text('#!/bin/sh\necho v7.0.0\n')
      for f in ("gh", "git"):
        (Path(tmp) / f).chmod(0o755)
      env = {**os.environ, "TAG": tag, "TAG_PREFIX": "bpx-test/v" if tag.startswith("bpx-test/") else "v", "LATEST": latest,
             "DRAFT": draft, "NOTES_FILE": "/notes.md", "GITHUB_REPOSITORY": "o/r", "PATH": f"{tmp}:{os.environ['PATH']}"}
      subprocess.run(["bash", "-e", "-c", step["run"]], env=env, check=True, capture_output=True)
      return log.read_text().splitlines() if log.exists() else None

  def test_a_release_is_published_with_the_highlights_and_the_generated_list(self):
    common = ["release", "create", "v7.1.0", "-R", "o/r", "--verify-tag", "--title", "BluePilot 7.1.0", "--notes-file", "/notes.md",
              "--generate-notes", "--notes-start-tag", "v7.0.0"]
    self.assertEqual(self.publish("v7.1.0"), [*common, "--latest"])
    self.assertEqual(self.publish("v7.1.0", latest="false"), [*common, "--latest=false"])

  def test_a_test_run_leaves_a_draft_titled_test(self):
    # anything but an explicit false is a draft: a missing output must never publish
    for tag in ("bpx-test/v7.1.0", "v7.1.0"):
      for draft in ("true", "", "False"):
        with self.subTest(tag=tag, draft=draft):
          self.assertEqual(self.publish(tag, draft=draft),
                           ["release", "create", tag, "-R", "o/r", "--verify-tag", "--title",
                            f"TEST {tag}: not a release, delete this draft", "--notes-file", "/notes.md", "--generate-notes",
                            "--notes-start-tag", "v7.0.0", "--draft"])

  def test_an_existing_release_is_left_alone(self):
    self.assertIsNone(self.publish("v7.1.0", existing="v7.0.0\nv7.1.0\n"))
    self.assertIsNotNone(self.publish("v7.1.0", existing="v7.1.00\nv7.0.0\n"))

  def test_the_tag_check_agrees_with_the_script(self):
    self.assertEqual(self.dispatch("v7.10.0"),
                     ["workflow", "run", "bp-release.yml", "-R", "o/r", "--ref", "bp-dev", "-f", "tag=v7.10.0", "-f", "dry_run=false"])
    for tag in ("v7.1", "v7.01.0", "v7.1.0-rc1", "v7.1.0;id", "v7.1.0 x", "bpx-test/v7.1.0"):
      with self.subTest(tag=tag):
        self.assertIsNone(self.dispatch(tag))


if __name__ == "__main__":
  unittest.main()
