"""The release preflight's rules (.github/bp_release_preflight.py, #334). Pure rules over gathered facts: no network."""
import importlib.util
import sys
import unittest
from pathlib import Path

from openpilot.common.basedir import BASEDIR

GITHUB_DIR = Path(BASEDIR) / ".github"


def load_script():
  sys.path.insert(0, str(GITHUB_DIR))  # the script imports bp_release and bpx_sync from its own folder
  spec = importlib.util.spec_from_file_location("bp_release_preflight", GITHUB_DIR / "bp_release_preflight.py")
  assert spec and spec.loader
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


pre = load_script()
A = "a" * 40


class TestNewVersion(unittest.TestCase):
  def test_higher_than_bp_current(self):
    self.assertEqual(pre.check_newer((8, 0, 0), "7.1.1")[0], "ok")

  def test_not_higher_fails(self):
    for current in ("8.0.0", "8.1.0", "9.0.0"):
      with self.subTest(current=current):
        status, name, reason = pre.check_newer((8, 0, 0), current)
        self.assertEqual(status, "FAIL")
        self.assertIn(current, reason)

  def test_unreadable_bp_current_fails(self):
    for current in (None, "", "eight"):
      with self.subTest(current=current):
        self.assertEqual(pre.check_newer((8, 0, 0), current)[0], "FAIL")

  def test_version_branch_must_not_exist(self):
    self.assertEqual(pre.check_no_branch((8, 0, 0), None), ("ok", "version branch", "bp-8.0 doesn't exist yet"))
    status, _, reason = pre.check_no_branch((8, 0, 0), A)
    self.assertEqual(status, "FAIL")
    self.assertIn("bp-8.0 already exists", reason)


class TestPushChecks(unittest.TestCase):
  def test_all_green(self):
    self.assertEqual(pre.check_green("bp-dev", A, []), ("ok", "push checks", "bp-dev tip aaaaaaaa: all green"))

  def test_a_red_check_fails(self):
    status, name, reason = pre.check_green("bp-dev", A, ["install smoke"])
    self.assertEqual((status, name), ("FAIL", "push checks"))
    self.assertIn("install smoke", reason)

  def test_no_branch_fails(self):
    self.assertEqual(pre.check_green("bp-8.0", None, [])[0], "FAIL")


class TestSyncPullRequests(unittest.TestCase):
  def test_none_open(self):
    self.assertEqual(pre.check_sync([], [])[0], ("ok", "sync PRs", "none open against bp-dev"))
    self.assertEqual(pre.check_sync([], [])[1][0], "ok")

  def test_an_open_sync_pr_fails(self):
    lines = pre.check_sync([{"number": 401, "held": False}], [])
    self.assertEqual(lines[0][0], "FAIL")
    self.assertIn("#401", lines[0][2])
    self.assertEqual(lines[1][0], "ok")

  def test_a_held_sync_pr_fails_and_says_held(self):
    status, _, reason = pre.check_sync([{"number": 402, "held": True}], [])[0]
    self.assertEqual(status, "FAIL")
    self.assertIn("#402 (held: sync-hold)", reason)

  def test_an_open_upstream_sync_pr_fails(self):
    lines = pre.check_sync([], [77])
    self.assertEqual(lines[0][0], "ok")
    self.assertEqual(lines[1][0], "FAIL")
    self.assertIn("ford-op/bp-sunnypilot #77", lines[1][2])

  def test_which_prs_count(self):
    prs = [{"number": 1, "headRefName": "bpx-sync/bp-dev", "labels": [], "isCrossRepository": False},
           {"number": 2, "headRefName": "feat/x", "labels": [{"name": "sync-hold"}], "isCrossRepository": False},
           {"number": 3, "headRefName": "bpx-sync/bp-dev", "labels": [], "isCrossRepository": True},  # a fork's branch
           {"number": 4, "headRefName": "feat/y", "labels": [], "isCrossRepository": False}]
    self.assertEqual(pre.sync_prs(prs), [{"number": 1, "held": False}, {"number": 2, "held": True}])
    upstream = [{"number": 5, "headRefName": "sunnypilot-clean"}, {"number": 6, "headRefName": "sync/resolve-sunnypilot-clean-1d8788e9"},
                {"number": 7, "headRefName": "feat/z"}]
    self.assertEqual(pre.upstream_sync_prs(upstream), [5, 6])


README = """
| What you want | Branch | Short link | Installer URL |
|---|---|---|---|
| The latest release, kept current by the built-in updater | `bp-current` | `bit.ly/bp-current` | `installer.comma.ai/BluePilotDev/bp-current` |
| One specific version, which stays put until I choose to move | `bp-X.Y` (today: `bp-7.1`) | `bit.ly/bp-71` | `installer.comma.ai/BluePilotDev/bp-7.1` |
| sunnypilot with BluePilot's Ford lateral control only | `bp-sunnypilot` | `bit.ly/bp-sp` | `installer.comma.ai/BluePilotDev/bp-sunnypilot` |
| The development branch, for contributors (not recommended for driving) | `bp-dev` | `bit.ly/bp-dev` | `installer.comma.ai/BluePilotDev/bp-dev` |
"""
GOOD = {"bp-80": "https://installer.comma.ai/BluePilotDev/bp-8.0", "bp-current": "https://installer.comma.ai/BluePilotDev/bp-current",
        "bp-sp": "http://installer.comma.ai/BluePilotDev/bp-sunnypilot", "bp-dev": "https://installer.comma.ai/BluePilotDev/bp-dev/"}


class TestShortLinks(unittest.TestCase):
  def test_what_each_link_must_point_at(self):
    self.assertEqual(pre.expected_links((8, 0, 0), README), {
      "bp-80": "installer.comma.ai/BluePilotDev/bp-8.0", "bp-current": "installer.comma.ai/BluePilotDev/bp-current",
      "bp-sp": "installer.comma.ai/BluePilotDev/bp-sunnypilot", "bp-dev": "installer.comma.ai/BluePilotDev/bp-dev"})

  def test_two_digit_minor(self):
    self.assertEqual(pre.expected_links((8, 10, 0), README)["bp-810"], "installer.comma.ai/BluePilotDev/bp-8.10")

  def test_all_redirect_right_ignoring_scheme_and_trailing_slash(self):
    lines = pre.check_links(pre.expected_links((8, 0, 0), README), GOOD)
    self.assertEqual([line[0] for line in lines], ["ok"] * 4)
    self.assertEqual(lines[0], ("ok", "short link", "bit.ly/bp-80 -> installer.comma.ai/BluePilotDev/bp-8.0"))

  def test_a_missing_link_fails(self):
    lines = pre.check_links(pre.expected_links((8, 0, 0), README), {**GOOD, "bp-80": None})
    self.assertEqual(lines[0][0], "FAIL")
    self.assertIn("bit.ly/bp-80 doesn't redirect", lines[0][2])

  def test_a_link_to_somewhere_else_fails(self):
    lines = pre.check_links(pre.expected_links((8, 0, 0), README), {**GOOD, "bp-80": "https://example.com/blog/"})
    self.assertEqual(lines[0][0], "FAIL")
    self.assertIn("example.com/blog", lines[0][2])

  def test_a_link_the_readme_doesnt_name_fails(self):
    readme = README.replace("bit.ly/bp-sp", "bit.ly/bp-sunny")
    lines = pre.check_links(pre.expected_links((8, 0, 0), readme), GOOD)
    self.assertIn(("FAIL", "short link", "bit.ly/bp-sp: README.md on bp-dev doesn't name its target"), lines)


class TestMilestone(unittest.TestCase):
  def test_open_items_are_listed_and_never_fail(self):
    lines = pre.milestone_lines((8, 0, 0), [(385, "Prepare BluePilot 8.0.0"), (412, "Some bug")])
    self.assertEqual(lines, [("info", "milestone", "BluePilot 8.0.0: 2 open items (they stay where they are)"),
                             ("info", "milestone", "#385 Prepare BluePilot 8.0.0"), ("info", "milestone", "#412 Some bug")])

  def test_empty_milestone(self):
    self.assertEqual(pre.milestone_lines((8, 0, 0), []), [("info", "milestone", "BluePilot 8.0.0: 0 open items")])

  def test_no_milestone(self):
    self.assertEqual(pre.milestone_lines((8, 0, 0), None), [("info", "milestone", "there is no milestone BluePilot 8.0.0")])


class TestPatch(unittest.TestCase):
  def test_version_branch_must_exist(self):
    self.assertEqual(pre.check_branch_exists((8, 0, 1), A), ("ok", "version branch", "bp-8.0 is at aaaaaaaa"))
    status, _, reason = pre.check_branch_exists((8, 0, 1), None)
    self.assertEqual(status, "FAIL")
    self.assertIn("there is no branch bp-8.0", reason)

  def test_bpversion_on_the_tip(self):
    self.assertEqual(pre.check_bpversion((8, 0, 1), "8.0.1")[0], "ok")
    for bpversion in ("8.0.0", None, "8.0.1-rc"):
      with self.subTest(bpversion=bpversion):
        status, _, reason = pre.check_bpversion((8, 0, 1), bpversion)
        self.assertEqual(status, "FAIL")
        self.assertIn("bp-8.0", reason)

  def test_notes_entry(self):
    good = '{"versions": {"8.0.1": {"agnos_version": "20.6", "fixes": ["A fix"]}}}'
    self.assertEqual(pre.check_notes((8, 0, 1), good)[0], "ok")
    for text in (None, "not json", '{"versions": {}}', '{"versions": {"8.0.1": {}}}',
                 '{"versions": {"8.0.1": {"agnos_version": "20.6", "fixes": [" "]}}}',  # only AGNOS or blank items: nothing for owners
                 '{"versions": {"8.0.0": {"fixes": ["A fix"]}}}'):
      with self.subTest(text=text):
        self.assertEqual(pre.check_notes((8, 0, 1), text)[0], "FAIL")

  def test_tag_must_not_exist_yet(self):
    self.assertEqual(pre.check_tag_free((8, 0, 1), None), ("ok", "tag", "v8.0.1 doesn't exist yet"))
    status, _, reason = pre.check_tag_free((8, 0, 1), A)
    self.assertEqual(status, "FAIL")
    self.assertIn("v8.0.1 already exists", reason)


class TestPreflight(unittest.TestCase):
  """Which checks run for which kind of release, and the exit status."""
  NEW = {"current_bpversion": "7.1.1", "branch_tip": None, "tip": A, "red": [], "ours": [], "upstream": [],
         "expected": pre.expected_links((8, 0, 0), README), "links": GOOD, "milestone": [(1, "Open thing")]}
  PATCH = {"branch_tip": A, "bpversion": "8.0.1", "changes": '{"versions": {"8.0.1": {"fixes": ["A fix"]}}}', "red": [], "tag": None}

  def test_a_clean_new_version_passes_with_open_milestone_items(self):
    lines = pre.new_version_lines((8, 0, 0), **self.NEW)
    self.assertFalse(pre.failed(lines))
    self.assertEqual({name for _, name, _ in lines},
                     {"version", "version branch", "push checks", "sync PRs", "upstream sync PRs", "short link", "milestone"})

  def test_any_failure_fails_the_new_version(self):
    for change in ({"red": ["unit tests"]}, {"ours": [{"number": 9, "held": True}]}, {"links": {**GOOD, "bp-80": None}},
                   {"current_bpversion": "8.0.0"}, {"branch_tip": A}):
      with self.subTest(change=change):
        self.assertTrue(pre.failed(pre.new_version_lines((8, 0, 0), **{**self.NEW, **change})))

  def test_a_clean_patch_passes_and_skips_links_sync_and_milestone(self):
    lines = pre.patch_lines((8, 0, 1), **self.PATCH)
    self.assertFalse(pre.failed(lines))
    self.assertEqual([name for _, name, _ in lines], ["version branch", "BPVERSION", "BP_CHANGES.json", "push checks", "tag"])

  def test_any_failure_fails_the_patch(self):
    for change in ({"branch_tip": None}, {"bpversion": "8.0.0"}, {"changes": None}, {"red": ["install smoke"]}, {"tag": A}):
      with self.subTest(change=change):
        self.assertTrue(pre.failed(pre.patch_lines((8, 0, 1), **{**self.PATCH, **change})))

  def test_output_is_one_line_per_check(self):
    self.assertEqual(pre.render([("ok", "tag", "v8.0.1 doesn't exist yet"), ("FAIL", "push checks", "x")]),
                     "ok    tag: v8.0.1 doesn't exist yet\nFAIL  push checks: x")


if __name__ == "__main__":
  unittest.main()
