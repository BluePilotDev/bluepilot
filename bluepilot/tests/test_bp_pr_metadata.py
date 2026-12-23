import importlib
import json
import os
import sys
import unittest
from pathlib import Path
from unittest import mock

with mock.patch.object(sys, "path", [str(Path(__file__).resolve().parents[2] / ".github"), *sys.path]):
  metadata = importlib.import_module("bp_pr_metadata")

RELEASE = {"number": 3, "title": "BluePilot 8.0.0"}
PATCH = {"number": 4, "title": "BluePilot 8.0.1"}
LEGACY = {"number": 1, "title": "BluePilot 7.1"}


def issue(number=385, *, title="[BP 8.0] [Release] Prepare notes", milestone=RELEASE, repo=None):
  return {"number": number, "title": title, "milestone": milestone, "repository": {"nameWithOwner": repo or metadata.REPO}}


def pull(number=424, *, title="[BP 8.0] [Release] Prepare notes", milestone=RELEASE,
         body="Refs #385\nDevice impact: None", links=(), is_draft=False):
  return {"number": number, "title": title, "milestone": milestone, "body": body, "headRefOid": "a" * 40,
          "closingIssuesReferences": {"nodes": links}, "isDraft": is_draft}


class TestIssueAndMilestone(unittest.TestCase):
  def test_reads_explicit_references_without_counting_examples(self):
    body = "\n".join(("Refs #385", "> Refs #12", "    Refs #14", "<!-- Refs #15 -->",
                      "````text", "```", "Refs #16", "````", "Refs #387.", "Refs #12/pr"))
    self.assertEqual(metadata.explicit_refs(body), {385, 387})

  def test_resolves_only_existing_issues_in_the_repository(self):
    response = {"data": {"repository": {"issue385": issue(), "issue424": None}},
                "errors": [{"type": "NOT_FOUND", "path": ["repository", "issue424"]}]}
    with mock.patch.object(metadata, "gh", return_value=json.dumps(response)):
      self.assertEqual(metadata.resolve_refs("token", {385, 424}), {385: issue()})
      external = issue(12, repo="BluePilotDev/bluepilot-lateral")
      self.assertEqual(metadata.linked_issues(pull(links=[external]), {385}, {385: issue()}), [issue()])
    response["errors"][0]["type"] = "FORBIDDEN"
    with mock.patch.object(metadata, "gh", return_value=json.dumps(response)), self.assertRaises(ValueError):
      metadata.resolve_refs("token", {385, 424})

  def test_every_pr_needs_a_linked_issue(self):
    plain = pull(title="Routine upstream sync", milestone=None)
    self.assertRegex(metadata.validate(plain, []), "Link a BluePilot issue")
    self.assertIsNone(metadata.validate(plain, [issue(225, title="BluePilot 7.1: sync job from bp-sunnypilot", milestone=LEGACY)]))

  def test_release_title_and_linked_issue_infer_release_scope(self):
    self.assertRegex(metadata.validate(pull(milestone=None), [issue(milestone=None)]), "Assign the PR")
    self.assertRegex(metadata.validate(pull(title="Prepare notes", milestone=None), [issue()]), "Assign the PR")
    self.assertRegex(metadata.validate(pull(milestone=LEGACY), [issue()]), "Assign the PR")
    self.assertRegex(metadata.validate(pull(title="[BP 7.1] [Release] Prepare notes"), [issue()]), "PR's release title tag")

  def test_release_pr_and_issue_require_the_same_exact_milestone(self):
    self.assertIsNone(metadata.validate(pull(), [issue()]))
    self.assertRegex(metadata.validate(pull(), [issue(milestone=PATCH)]), "same release milestone")
    self.assertRegex(metadata.validate(pull(), [issue(milestone=None)]), "same release milestone")
    self.assertRegex(metadata.validate(pull(), [issue(title="[BP 7.1] Prepare notes")]), "same release milestone")
    self.assertIsNone(metadata.validate(pull(), [issue(378, milestone=PATCH), issue()]))

  def test_shared_commit_cannot_inherit_a_pass_from_a_compliant_pr(self):
    with mock.patch.object(metadata, "resolve_refs", return_value={385: issue()}):
      statuses, _ = metadata.evaluate("token", [pull(), pull(425, body="")])
    self.assertEqual(len(statuses), 1)
    self.assertEqual(statuses["a" * 40][0][0], 425)

  def test_status_is_idempotent_and_a_failure_replaces_success(self):
    status = {"context": metadata.PR_METADATA_CHECK, "state": "success", "creator": {"login": "github-actions[bot]"},
              "description": metadata.PASSED}
    with mock.patch.dict(os.environ, {"GITHUB_RUN_ID": "12345"}), mock.patch.object(metadata, "gh") as gh:
      gh.return_value = json.dumps([status])
      metadata.publish("token", "a" * 40, [])
      self.assertEqual(gh.call_count, 1)
      metadata.publish("token", "a" * 40, [(424, "Assign the PR to a release milestone.")])
      self.assertEqual(gh.call_count, 3)
      self.assertTrue("state=failure" in gh.call_args.args)
      gh.return_value = json.dumps([{**status, "state": "failure"}, status])
      metadata.publish("token", "a" * 40, [])
      self.assertEqual(gh.call_count, 5)
      self.assertTrue("state=success" in gh.call_args.args)


class TestDeviceImpact(unittest.TestCase):
  def test_ready_pr_accepts_each_scope(self):
    for value in ("C3X", "C4", "Both", "None"):
      with self.subTest(value=value):
        self.assertIsNone(metadata.validate(pull(body=f"Refs #385\nDevice impact: {value}"), [issue()]))

  def test_ready_pr_requires_one_plain_valid_declaration(self):
    for text in ("", "Device impact:", "Device impact: C3X, C4", "Device impact: Other",
                 "Device impact: C4\nDevice impact: C4", "<!-- Device impact: C3X -->",
                 "> Device impact: C4", "    Device impact: None", "```text\nDevice impact: Both\n```",
                 "~~~text\nDevice impact: Both\n~~~"):
      with self.subTest(text=text):
        self.assertRegex(metadata.validate(pull(body=f"Refs #385\n{text}"), [issue()]), "Use one Device impact line")

  def test_draft_can_leave_device_impact_blank(self):
    for body in (None, "Refs #385", "Refs #385\nDevice impact:"):
      with self.subTest(body=body):
        self.assertIsNone(metadata.validate(pull(body=body, is_draft=True), [issue()]))
    self.assertRegex(metadata.validate(pull(body="Refs #385\nDevice impact: Other", is_draft=True), [issue()]), "Device impact")

  def test_ready_pr_with_same_head_cannot_borrow_draft_status(self):
    draft = pull(body="Refs #385", is_draft=True)
    ready = pull(425, body="Refs #385")
    with mock.patch.object(metadata, "resolve_refs", return_value={385: issue()}):
      statuses, _ = metadata.evaluate("token", [draft, ready])
    self.assertEqual(len(statuses), 1)
    [(number, detail)] = statuses["a" * 40]
    self.assertEqual(number, 425)
    self.assertRegex(detail, "Device impact")
