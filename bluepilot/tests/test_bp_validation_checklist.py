import importlib
import json
import sys
import unittest
from pathlib import Path
from unittest import mock

with mock.patch.object(sys, "path", [str(Path(__file__).resolve().parents[2] / ".github"), *sys.path]):
  checklist = importlib.import_module("bp_validation_checklist")

HEAD = "a" * 40


def check_run(name, status="COMPLETED", conclusion="SUCCESS", app=15368, event="pull_request"):
  return {"__typename": "CheckRun", "name": name, "status": status, "conclusion": conclusion,
          "checkSuite": {"app": {"databaseId": app}, "workflowRun": {"event": event}}}


def status_context(name, state="SUCCESS", login="github-actions"):
  return {"__typename": "StatusContext", "context": name, "state": state, "creator": {"login": login}}


def pull(checks, *, truncated=False, checked_head=HEAD):
  return {"number": 364, "headRefOid": HEAD, "commits": {"nodes": [{"commit": {
    "oid": checked_head, "statusCheckRollup": {"contexts": {"pageInfo": {"hasNextPage": truncated}, "nodes": checks}},
  }}]}}


class TestValidationChecklist(unittest.TestCase):
  def test_updates_only_standard_rows_in_the_validation_section(self):
    body = "\r\n".join((
      "## What and why", "- [ ] build release", "## Validation", "- [ ] build release", "- [X] unit tests",
      "- [x] process replay", "- [ ] comma four device check", "- [x] Ford road test", "## Other", "- [ ] PR metadata",
    ))
    expected = body.replace("## Validation\r\n- [ ] build release", "## Validation\r\n- [x] build release")
    expected = expected.replace("- [x] process replay", "- [ ] process replay")
    self.assertEqual(checklist.update_checklist(body, {"build release", "unit tests", "PR metadata"}), expected)
    self.assertEqual(checklist.update_checklist(expected, {"build release", "unit tests", "PR metadata"}), expected)

  def test_leaves_markdown_examples_and_comments_intact(self):
    body = "\n".join((
      "````markdown", "## Validation", "- [ ] unit tests", "```", "````", "## Validation",
      "<!--", "- [ ] static analysis", "-->", "    - [ ] unit tests", "~~~", "- [ ] unit tests", "~~~", "- [ ] unit tests",
    ))
    expected = body.removesuffix("- [ ] unit tests") + "- [x] unit tests"
    self.assertEqual(checklist.update_checklist(body, {"unit tests", "static analysis"}), expected)

  def test_uses_current_required_successes_from_github_actions(self):
    checks = [
      check_run("unit tests"),
      check_run("static analysis", app=1),
      check_run("build release", event="push"),
      check_run("process replay"),
      check_run("process replay", status="IN_PROGRESS", conclusion=None),
      check_run("bluepilot-hooks", conclusion="SKIPPED"),
      check_run("install smoke", conclusion="FAILURE"),
      check_run("build macOS"),
      status_context("PR metadata"),
      status_context("required outside this repo"),
    ]
    self.assertEqual(checklist.passed_checks(pull(checks)), {"unit tests", "PR metadata"})
    self.assertEqual(checklist.passed_checks(pull([status_context("PR metadata", login="contributor")])), set())
    self.assertEqual(checklist.passed_checks(pull([])), set())
    self.assertIsNone(checklist.passed_checks(pull(checks, truncated=True)))
    self.assertIsNone(checklist.passed_checks(pull(checks, checked_head="b" * 40)))

  def test_uses_the_latest_description_and_changes_only_its_body(self):
    latest = {"state": "open", "base": {"ref": "bp-dev"}, "head": {"sha": HEAD},
              "body": "## Validation\n- [ ] unit tests\n- [x] New manual device check\n"}
    with mock.patch.object(checklist, "gh", return_value=json.dumps(latest)), mock.patch.object(checklist.subprocess, "run") as run:
      checklist.refresh("test-token", pull([]), {"unit tests"})
      self.assertEqual(run.call_args.args[0],
                       ["gh", "api", "--method", "PATCH", "repos/BluePilotDev/bluepilot/pulls/364", "--input", "-", "--silent"])
      body = json.loads(run.call_args.kwargs["input"])
      self.assertEqual(body, {"body": "## Validation\n- [x] unit tests\n- [x] New manual device check\n"})
      for stale in ({**latest, "head": {"sha": "b" * 40}}, {**latest, "base": {"ref": "bp-7.1"}}, {**latest, "state": "closed"}):
        with mock.patch.object(checklist, "gh", return_value=json.dumps(stale)):
          run.reset_mock()
          checklist.refresh("test-token", pull([]), {"unit tests"})
          run.assert_not_called()
