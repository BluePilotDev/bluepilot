#!/usr/bin/env python3
"""Reflect GitHub Actions results in the CI rows of open bp-dev PRs."""
import argparse
import json
import os
import re
import subprocess

from bpx_sync import PR_METADATA_CHECK, gh, required_checks

REPO = "BluePilotDev/bluepilot"
BASE = "bp-dev"
CI_CHECKS = frozenset(required_checks(BASE))
ACTIONS_APP_ID = 15368
HEADING = re.compile(r"^ {0,3}#{1,2}[ \t]+(.+)$")
FENCE = re.compile(r"^ {0,3}(`{3,}|~{3,})(.*)$")
TASK = re.compile(r"^( {0,3}[-*+] \[)([ xX])(\][ \t]+)(.*?)[ \t]*$")
PULLS_QUERY = """
query($endCursor: String) {
  repository(owner: "BluePilotDev", name: "bluepilot") {
    pulls: pullRequests(states: OPEN, baseRefName: "bp-dev", first: 25, after: $endCursor) {
      pageInfo { hasNextPage endCursor }
      nodes {
        number body headRefOid
        commits(last: 1) {
          nodes {
            commit {
              oid
              statusCheckRollup {
                contexts(first: 100) {
                  pageInfo { hasNextPage }
                  nodes {
                    __typename
                    ... on CheckRun {
                      name status conclusion
                      checkSuite { app { databaseId } workflowRun { event } }
                    }
                    ... on StatusContext { context state creator { login } }
                  }
                }
              }
            }
          }
        }
      }
    }
  }
}
"""


def update_checklist(body: str, passed: set[str]) -> str:
  """Change checkbox marks in the Validation section and preserve the rest of the body."""
  lines = body.splitlines(keepends=True)
  validation = False
  fence = ""
  comment = False
  for index, line in enumerate(lines):
    content = line.rstrip("\r\n")
    if not fence and (comment or "<!--" in content):
      comment = content.rfind("<!--") > content.rfind("-->") or (comment and "-->" not in content)
      continue
    if marker := FENCE.match(content):
      if not fence:
        fence = marker[1]
      elif marker[1].startswith(fence) and not marker[2].strip():
        fence = ""
      continue
    if fence:
      continue
    if heading := HEADING.match(content):
      validation = content.lstrip().startswith("##") and heading[1].strip().casefold() == "validation"
    match = TASK.fullmatch(content) if validation else None
    if match and match[4] in CI_CHECKS:
      should_check = match[4] in passed
      if should_check != (match[2].lower() == "x"):
        mark = "x" if should_check else " "
        lines[index] = line[:match.start(2)] + mark + line[match.end(2):]
  return "".join(lines)


def passed_checks(pr: dict) -> set[str] | None:
  commits = pr["commits"]["nodes"]
  if not commits or commits[0]["commit"]["oid"] != pr["headRefOid"]:
    return None
  rollup = commits[0]["commit"]["statusCheckRollup"]
  if rollup is None:
    return set()
  contexts = rollup["contexts"]
  if contexts["pageInfo"]["hasNextPage"]:
    return None
  results: dict[str, list[bool]] = {}
  for check in contexts["nodes"]:
    if check["__typename"] == "StatusContext":
      actor = (check["creator"] or {}).get("login")
      if check["context"] == PR_METADATA_CHECK and actor in ("github-actions", "github-actions[bot]"):
        results.setdefault(PR_METADATA_CHECK, []).append(check["state"] == "SUCCESS")
      continue
    if check["__typename"] == "CheckRun" and check["name"] in CI_CHECKS - {PR_METADATA_CHECK}:
      suite = check["checkSuite"] or {}
      if (suite.get("app") or {}).get("databaseId") == ACTIONS_APP_ID and (suite.get("workflowRun") or {}).get("event") == "pull_request":
        results.setdefault(check["name"], []).append(check["status"] == "COMPLETED" and check["conclusion"] == "SUCCESS")
  return {name for name, outcomes in results.items() if all(outcomes)}


def refresh(token: str, pr: dict, passed: set[str]) -> None:
  endpoint = f"repos/{REPO}/pulls/{pr['number']}"
  # Edit the latest description so contributor changes made while checks were being read are included.
  latest = json.loads(gh(token, "api", endpoint))
  if latest["state"] != "open" or latest["base"]["ref"] != BASE or latest["head"]["sha"] != pr["headRefOid"]:
    return
  body = latest["body"] or ""
  updated = update_checklist(body, passed)
  if updated != body:
    subprocess.run(["gh", "api", "--method", "PATCH", endpoint, "--input", "-", "--silent"],
                   input=json.dumps({"body": updated}), text=True, check=True, env={**os.environ, "GH_TOKEN": token})
    print(f"Updated CI validation on #{pr['number']}.")


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--apply", action="store_true", help="Write checkboxes from the trusted GitHub workflow")
  apply = parser.parse_args().apply
  if apply and (os.environ.get("GITHUB_REPOSITORY"), os.environ.get("GITHUB_REF"), os.environ.get("GITHUB_EVENT_NAME")) != (
    REPO, f"refs/heads/{BASE}", "workflow_run",
  ):
    parser.error("PR updates are restricted to the bp-dev workflow.")
  token = os.environ["GH_TOKEN"]
  pages = json.loads(gh(token, "api", "graphql", "--paginate", "--slurp", "-f", f"query={PULLS_QUERY}"))
  for page in pages:
    for pr in page["data"]["repository"]["pulls"]["nodes"]:
      passed = passed_checks(pr)
      if passed is None:
        continue
      body = pr["body"] or ""
      if update_checklist(body, passed) == body:
        continue
      if apply:
        refresh(token, pr, passed)
      else:
        print(f"#{pr['number']} would reflect these passing checks: {', '.join(sorted(passed)) or 'none'}.")


if __name__ == "__main__":
  main()
