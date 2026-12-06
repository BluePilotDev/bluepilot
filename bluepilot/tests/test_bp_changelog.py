import importlib
import json
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import mock

with mock.patch.object(sys, "path", [str(Path(__file__).resolve().parents[2] / ".github"), *sys.path]):
  changelog = importlib.import_module("bp_changelog")

MILESTONE = changelog.Milestone(3, "BluePilot 8.0.0", "8.0.0")
NOTE = "Restore onroad fade controls|C4"


class TestChangelogInputs(unittest.TestCase):
  def test_selects_exact_upcoming_milestone_and_tracking_issue(self):
    entries = [{"number": number, "title": title, "state": state} for number, title, state in (
      (1, "BluePilot 7.1.0", "open"),
      (2, "BluePilot 8", "open"),
      (3, "BluePilot 8.0.0", "open"),
      (4, "BluePilot 8.0.1", "open"),
      (5, "BluePilot 9.0.0", "closed"),
    )]
    self.assertEqual(changelog.milestones(entries, (7, 1, 0)), [MILESTONE])
    issue = {"number": 385, "state": "open", "title": "[BP 8.0] [Release] Prepare BluePilot 8.0.0 version and release notes"}
    self.assertEqual(changelog.tracking_issue([issue, {**issue, "number": 386, "pull_request": {}}], MILESTONE), 385)
    with self.assertRaises(changelog.Refused):
      changelog.tracking_issue([issue, {**issue, "number": 386}], MILESTONE)

  def test_parses_owner_note_or_internal_change(self):
    self.assertEqual(changelog.release_notes(f"## Release note\n\n- fixes: {NOTE}\n\n## Validation\n- [ ] unit tests"),
                     [("fixes", NOTE)])
    self.assertEqual(changelog.release_notes("## Release note\n\n<!-- Instructions -->\nnone\n"), [])
    self.assertIsNone(changelog.release_notes("## Release note\n\n- fixes: Broken|UnknownDevice"))
    self.assertIsNone(changelog.release_notes("## What and why\n\n- fixes: Missing heading"))

  def test_collects_only_merged_milestone_prs_in_the_release_history(self):
    entries = [{"number": number, "state": "open" if number == 1 else "closed", "pull_request": {}}
               for number in range(1, 8)]
    git = mock.Mock()
    git.ok.return_value = True
    git.is_ancestor.side_effect = lambda sha, ref: (sha != "e" * 40) if ref == "base" else sha == "f" * 40

    def view(_token, _pr, _view, number, *_args):
      return json.dumps({
        "mergedAt": None if number == "2" else "2026-12-05T00:00:00Z",
        "baseRefName": "bp-7.1" if number == "3" else "bp-dev",
        "mergeCommit": {"oid": "abcdefa"[int(number) - 1] * 40},
        "body": f"Refs #385\n\n## Release note\n- fixes: {NOTE}" if number == "4" else "",
        "closingIssuesReferences": [],
      })

    with mock.patch.object(changelog, "gh", side_effect=view) as gh:
      notes = changelog.collect("token", git, entries, "base", "previous")
    self.assertEqual(gh.call_count, 6)
    self.assertEqual(notes.items, {"fixes": [NOTE]})
    self.assertEqual(notes.missing, [7])
    self.assertEqual(notes.unlinked, [7])


class TestChangelogDraft(unittest.TestCase):
  def test_create_draft_and_update_existing_draft_body(self):
    calls = []

    def gh(_token, *args):
      calls.append((args, Path(args[args.index("--body-file") + 1]).read_text() if "--body-file" in args else ""))

    files = {"BPVERSION": "8.0.0\n", "BP_CHANGES.json": "{}\n"}
    with mock.patch.object(changelog, "gh", side_effect=gh), mock.patch.object(changelog, "refresh_branch") as refresh, \
         mock.patch.object(changelog, "pull_request", return_value=None) as lookup:
      changelog.publish("token", mock.Mock(), "base", MILESTONE, 385, files, "First update")
      args, body = calls[0]
      self.assertEqual(args[:3], ("pr", "create", "--draft"))
      self.assertEqual(args[args.index("--milestone") + 1], MILESTONE.title)
      self.assertRegex(body, r"(?m)^Closes #385$")

      existing = {"state": "OPEN", "isDraft": True, "number": 400, "body": body + "\nMaintainer note\n",
                  "milestone": {"number": 3}}
      lookup.return_value = existing
      changelog.publish("token", mock.Mock(), "next", MILESTONE, 385, files, "Second update")
      args, body = calls[1]
      self.assertEqual(args[:3], ("pr", "edit", "400"))
      self.assertRegex(body, r"(?m)^Second update$")
      self.assertTrue(body.endswith("Maintainer note\n"))
      self.assertEqual(refresh.call_count, 2)

      existing["isDraft"] = False
      changelog.publish("token", mock.Mock(), "next", MILESTONE, 385, files, "Third update")
      self.assertEqual(len(calls), 2)
      self.assertEqual(refresh.call_count, 2)

  def test_reuses_only_the_same_repository_bot_pr(self):
    pr = {"number": 400, "isCrossRepository": False, "author": {"login": "app/bluepilot-sync", "is_bot": True},
          "body": changelog.draft_body(385, "Status")}
    fork_pr = {**pr, "number": 401, "isCrossRepository": True}
    with mock.patch.object(changelog, "gh", return_value=json.dumps([fork_pr, pr])):
      self.assertEqual(changelog.pull_request("token", MILESTONE), pr)
    with mock.patch.object(changelog, "gh", return_value=json.dumps([{**pr, "author": {"login": "contributor"}}])):
      with self.assertRaises(changelog.Refused):
        changelog.pull_request("token", MILESTONE)

  def test_version_and_changelog_refresh_preserve_history_and_touch_only_generated_files(self):
    with TemporaryDirectory() as folder:
      work = Path(folder) / "work"
      work.mkdir()
      remote = Path(folder) / "remote.git"
      git = changelog.Git(work)
      git("init", "--bare", str(remote))
      git("init", "-b", "bp-dev")
      git("remote", "add", "origin", str(remote))
      git("config", "user.name", "Test contributor")
      git("config", "user.email", "test@example.com")
      (work / "BPVERSION").write_text("7.1.0\n")
      prior = {"agnos_version": "19.9", "changes": ["Previous release notes"]}
      (work / "BP_CHANGES.json").write_text(json.dumps({"versions": {"7.1.0": prior}}))
      (work / "launch_env.sh").write_text('export AGNOS_VERSION="20.6"\n')
      git("add", ".")
      git("commit", "-m", "Current release")
      git("push", "origin", "bp-dev")
      base = git("rev-parse", "bp-dev")
      self.assertEqual(changelog.render(git, base, MILESTONE, changelog.Notes()), {})
      notes = changelog.Notes(items={"fixes": [NOTE, NOTE]})
      files = changelog.render(git, base, MILESTONE, notes)
      self.assertEqual(files["BPVERSION"], "8.0.0\n")
      versions = json.loads(files["BP_CHANGES.json"])["versions"]
      self.assertEqual(versions, {"7.1.0": prior, "8.0.0": {"agnos_version": "20.6", "fixes": [NOTE]}})

      changelog.refresh_branch("fake", git, MILESTONE, base, files)
      first = git("rev-parse", "HEAD")
      changelog.refresh_branch("fake", git, MILESTONE, base, files)
      self.assertEqual(git("rev-parse", "HEAD"), first)

      git("switch", "bp-dev")
      (work / "README").write_text("Latest contribution\n")
      git("add", "README")
      git("commit", "-m", "Another contribution")
      git("push", "origin", "bp-dev")
      latest = git("rev-parse", "HEAD")
      changelog.refresh_branch("fake", git, MILESTONE, latest, files)
      self.assertTrue(git.is_ancestor(first, "HEAD"))
      self.assertTrue(git.is_ancestor(latest, "HEAD"))
      self.assertEqual(git("rev-parse", "bp-dev"), latest)
      self.assertEqual(set(git("diff", "--name-only", "bp-dev", "HEAD").splitlines()), set(changelog.FILES))
