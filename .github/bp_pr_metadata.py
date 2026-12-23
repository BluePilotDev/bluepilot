#!/usr/bin/env python3
"""Check live GitHub issue, milestone, and device metadata for pull requests into bp-dev."""
import argparse
import json
import os
import re
from collections import defaultdict
from collections.abc import Iterator
from pathlib import Path

from bp_release import VERSION
from bpx_sync import PR_METADATA_CHECK, SHA, gh

REPO = "BluePilotDev/bluepilot"
BASE = "bp-dev"
RELEASE = re.compile(f"BluePilot {VERSION}$")
TITLE = re.compile(r"^\[BP ([0-9]+\.[0-9]+)\]", re.I)
REFS = re.compile(r"^Refs[ \t]+#([1-9][0-9]{0,8})(?![\w/#-])", re.I | re.M)
DEVICE_IMPACT = re.compile(r"^ {0,3}Device impact:[ \t]*(.*)$")
DEVICE_VALUES = frozenset(("C3X", "C4", "Both", "None"))
PASSED = "Issue, milestone, and device impact requirements passed."
ISSUE_FIELDS = "number title milestone { number title } repository { nameWithOwner }"
PULLS_QUERY = """
query($endCursor: String) {
  repository(owner: "BluePilotDev", name: "bluepilot") {
    pulls: pullRequests(states: OPEN, baseRefName: "bp-dev", first: 25, after: $endCursor) {
      pageInfo { hasNextPage endCursor }
      nodes {
        number title body isDraft headRefOid milestone { number title }
        closingIssuesReferences(first: 100) { nodes { ISSUE_FIELDS } }
      }
    }
  }
}
""".replace("ISSUE_FIELDS", ISSUE_FIELDS)


def metadata_lines(body: str) -> Iterator[str]:
  """Yield lines outside HTML comments and fenced code blocks."""
  body = re.sub(r"<!--.*?-->", "", body, flags=re.S)
  fence = ""
  for line in body.splitlines():
    marker = re.match(r"^[ ]{0,3}(`{3,}|~{3,})(.*)$", line)
    if marker and not fence:
      fence = marker[1]
    elif marker and marker[1].startswith(fence) and not marker[2].strip():
      fence = ""
    elif not fence:
      yield line


def explicit_refs(body: str) -> set[int]:
  """Read Refs lines outside HTML comments, code blocks and quoted examples."""
  return {int(reference[1]) for line in metadata_lines(body) if (reference := REFS.match(line))}


def open_pulls(token: str) -> list[dict]:
  pages = json.loads(gh(token, "api", "graphql", "--paginate", "--slurp", "-f", f"query={PULLS_QUERY}"))
  return [pr for page in pages for pr in page["data"]["repository"]["pulls"]["nodes"]]


def resolve_refs(token: str, numbers: set[int]) -> dict[int, dict]:
  """Ask for actual issues. A PR number or a nonexistent issue does not count."""
  issues = {}
  numbers_sorted = sorted(numbers)
  for start in range(0, len(numbers_sorted), 50):
    batch = numbers_sorted[start:start + 50]
    fields = " ".join(f"issue{number}: issue(number: {number}) {{ {ISSUE_FIELDS} }}" for number in batch)
    query = f'{{ repository(owner: "BluePilotDev", name: "bluepilot") {{ {fields} }} }}'
    response = json.loads(gh(token, "api", "graphql", "-f", f"query={query}", check=False))
    aliases = {f"issue{number}" for number in batch}
    for error in response.get("errors", []):
      path = error.get("path", [])
      if error.get("type") != "NOT_FOUND" or len(path) != 2 or path[0] != "repository" or path[1] not in aliases:
        raise ValueError("GitHub could not verify the referenced issues.")
    results = response["data"]["repository"]
    issues.update({number: results[f"issue{number}"] for number in batch if results[f"issue{number}"] is not None})
  return issues


def linked_issues(pr: dict, refs: set[int], issues: dict[int, dict]) -> list[dict]:
  linked = {issue["number"]: issue for issue in pr["closingIssuesReferences"]["nodes"]
            if issue["repository"]["nameWithOwner"].casefold() == REPO.casefold()}
  linked.update({number: issues[number] for number in refs if number in issues})
  return list(linked.values())


def release_version(milestone: dict | None) -> str | None:
  match = RELEASE.fullmatch(milestone["title"]) if milestone else None
  return f"{match[1]}.{match[2]}" if match else None


def validate(pr: dict, issues: list[dict]) -> str | None:
  """Return a maintainer-facing failure reason. A matching issue may track several PRs."""
  if not issues:
    return "Link a BluePilot issue using GitHub's Development link, Closes #123, or Refs #123."
  values = [match[1].strip() for line in metadata_lines(pr["body"] or "") if (match := DEVICE_IMPACT.match(line))]
  empty_draft = pr["isDraft"] and values in ([], [""])
  if not empty_draft and (len(values) != 1 or values[0] not in DEVICE_VALUES):
    return "Use one Device impact line with C3X, C4, Both, or None."
  pr_tag = TITLE.match(pr["title"])
  milestone = pr["milestone"]
  if not (pr_tag or milestone or any(TITLE.match(issue["title"]) or release_version(issue["milestone"]) for issue in issues)):
    return None
  version = release_version(milestone)
  if not version:
    return "Assign the PR to a versioned release milestone named BluePilot MAJOR.MINOR.PATCH."
  if pr_tag and pr_tag[1] != version:
    return "The PR's release title tag must match the major and minor version of its milestone."
  for issue in issues:
    issue_milestone = issue["milestone"]
    issue_tag = TITLE.match(issue["title"])
    if issue_milestone and issue_milestone["number"] == milestone["number"] and (not issue_tag or issue_tag[1] == version):
      return None
  return "Assign a linked issue to the same release milestone as the PR and check its release title tag."


def publish(token: str, sha: str, failures: list[tuple[int, str]]) -> None:
  if not SHA.fullmatch(sha):
    raise ValueError("GitHub returned an invalid PR head for the metadata check.")
  state = "failure" if failures else "success"
  detail = f"PR #{failures[0][0]}: {failures[0][1]}" if failures else PASSED
  # The combined status omits the creator. The individual statuses include it and are newest first.
  statuses = json.loads(gh(token, "api", f"repos/{REPO}/commits/{sha}/statuses?per_page=100"))
  latest = next((status for status in statuses if status["context"] == PR_METADATA_CHECK), None)
  if (latest and latest["state"] == state and latest["description"] == detail
      and (latest.get("creator") or {}).get("login") == "github-actions[bot]"):
    return
  run = f"https://github.com/{REPO}/actions/runs/{os.environ['GITHUB_RUN_ID']}"
  gh(token, "api", "--method", "POST", f"repos/{REPO}/statuses/{sha}", "--silent",
     "-f", f"state={state}", "-f", f"context={PR_METADATA_CHECK}", "-f", f"description={detail}", "-f", f"target_url={run}")


def evaluate(token: str, pulls: list[dict]) -> tuple[dict[str, list[tuple[int, str]]], list[str]]:
  refs = {pr["number"]: explicit_refs(pr["body"] or "") for pr in pulls}
  issues = resolve_refs(token, set().union(*refs.values()))
  by_head: dict[str, list[tuple[int, str]]] = defaultdict(list)
  summary = []
  for pr in pulls:
    number = pr["number"]
    detail = validate(pr, linked_issues(pr, refs[number], issues))
    failures = by_head[pr["headRefOid"]]
    if detail:
      failures.append((number, detail))
    summary.append(f"- #{number} {detail or PASSED}")
  return by_head, summary


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--publish", action="store_true", help="Publish the commit status from the protected workflow")
  args = parser.parse_args()
  if args.publish and (os.environ.get("GITHUB_REPOSITORY") != REPO or os.environ.get("GITHUB_REF") != f"refs/heads/{BASE}"):
    parser.error("Publication is restricted to the BluePilot bp-dev workflow.")
  pr_number = os.environ.get("PR_NUMBER", "")
  if pr_number and not re.fullmatch(r"[1-9][0-9]*", pr_number):
    parser.error("PR_NUMBER must be a positive pull request number.")
  token = os.environ["GH_TOKEN"]
  pulls = open_pulls(token)
  if pr_number:
    requested = next((pr for pr in pulls if pr["number"] == int(pr_number)), None)
    if requested is None:
      print(f"PR #{pr_number} is outside the set of open bp-dev PRs.")
      return 0
    # GitHub stores statuses on commits. A second PR using the same head cannot borrow a passing result.
    pulls = [pr for pr in pulls if pr["headRefOid"] == requested["headRefOid"]]
  by_head, summary = evaluate(token, pulls)

  text = "\n".join(summary) or "No open PRs to check."
  print(text)
  if path := os.environ.get("GITHUB_STEP_SUMMARY"):
    with Path(path).open("a", encoding="utf-8") as file:
      file.write(f"{text}\n")
  if args.publish:
    for sha, failures in by_head.items():
      publish(token, sha, failures)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
