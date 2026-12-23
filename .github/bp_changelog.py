#!/usr/bin/env python3
"""Maintain a draft changelog PR for each upcoming minor or major release."""
import base64
import json
import os
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from tempfile import TemporaryDirectory

from bp_release import VERSION, Refused, parse_tag
from bpx_sync import BOT, SHA, Git, gh, remote_branch

REPO = "BluePilotDev/bluepilot"
BASE = "bp-dev"
BOT_LOGIN = "bluepilot-sync[bot]"
BOT_ACTOR = "app/bluepilot-sync"
CATEGORIES = ("changes", "fixes", "removals", "known_issues")
FILES = ("BPVERSION", "BP_CHANGES.json")
START = "<!-- bluepilot-changelog:start -->"
END = "<!-- bluepilot-changelog:end -->"


@dataclass(frozen=True)
class Milestone:
  number: int
  title: str
  version: str

  @property
  def branch(self) -> str:
    return f"chore/changelog-{self.version}"

  @property
  def title_tag(self) -> str:
    major, minor, _ = self.version.split(".")
    return f"[BP {major}.{minor}] [Release]"

  @property
  def marker(self) -> str:
    return f"BluePilot-Changelog: {self.number}"


@dataclass
class Notes:
  items: dict[str, list[str]] = field(default_factory=dict)
  missing: list[int] = field(default_factory=list)
  unlinked: list[int] = field(default_factory=list)


def milestones(items: list[dict], current: tuple[int, int, int]) -> list[Milestone]:
  result = []
  for item in items:
    title = item["title"]
    if item["state"] == "open" and re.fullmatch(f"BluePilot {VERSION}", title):
      version = title.removeprefix("BluePilot ")
      parts = parse_tag(version, "")
      if parts[2] == 0 and parts > current:
        result.append(Milestone(item["number"], title, version))
  return result


def release_notes(body: str) -> list[tuple[str, str]] | None:
  """An empty list is an explicit internal-only change. Missing or malformed notes return None."""
  body = re.sub(r"(?ms)^\s*<!--.*?-->", "", body.replace("\r\n", "\n"))
  heading = re.search(r"^## Release notes?[ \t]*$", body, flags=re.I | re.M)
  if not heading:
    return None
  section = re.split(r"^#{1,2} ", body[heading.end():], maxsplit=1, flags=re.M)[0]
  notes = [line.strip() for line in section.splitlines() if line.strip()]
  if [line.casefold() for line in notes] == ["none"]:
    return []
  result = []
  for line in notes:
    match = re.fullmatch(r"- (changes|fixes|removals|known_issues):\s*(\S.*)", line)
    if not match:
      return None
    category, text = match.groups()
    message, *tags = text.split("|")
    if not message.strip() or any(tag not in ("C3X", "C4") for tag in tags):
      return None
    result.append((category, text))
  return result or None


def pages(token: str, path: str) -> list[dict]:
  data = gh(token, "api", "--paginate", "--slurp", f"repos/{REPO}/{path}")
  return [item for page in json.loads(data) for item in page]


def tracking_issue(issues: list[dict], milestone: Milestone) -> int | None:
  title = f"{milestone.title_tag} Prepare {milestone.title} version and release notes"
  matching = [item["number"] for item in issues
              if "pull_request" not in item and item["state"] == "open" and item["title"] == title]
  if len(matching) > 1:
    raise Refused(f"Multiple release tracking issues match {milestone.title}.")
  return matching[0] if matching else None


def collect(token: str, git: Git, issues: list[dict], base: str, previous: str) -> Notes:
  result = Notes()
  # Each candidate must be a merged PR into bp-dev, in the selected history range.
  for issue in sorted(issues, key=lambda item: item["number"]):
    if "pull_request" not in issue or issue["state"] != "closed":
      continue
    number = issue["number"]
    pr = json.loads(gh(token, "pr", "view", str(number), "-R", REPO,
                       "--json", "mergedAt,baseRefName,mergeCommit,body,closingIssuesReferences"))
    if not pr["mergedAt"] or pr["baseRefName"] != BASE:
      continue
    sha = (pr["mergeCommit"] or {}).get("oid", "")
    if not sha or not SHA.fullmatch(sha) or not git.ok("cat-file", "-e", f"{sha}^{{commit}}"):
      raise Refused(f"Could not verify the merge commit of PR #{number}.")
    if not git.is_ancestor(sha, base) or git.is_ancestor(sha, previous):
      continue
    body = pr["body"] or ""
    if not pr["closingIssuesReferences"] and not re.search(r"^Refs #[1-9][0-9]*\b", body, re.I | re.M):
      result.unlinked.append(number)
    notes = release_notes(body)
    if notes is None:
      result.missing.append(number)
    for category, note in notes or []:
      result.items.setdefault(category, []).append(note)
  return result


def render(git: Git, base: str, milestone: Milestone, notes: Notes) -> dict[str, str]:
  existing = json.loads(git("show", f"{base}:BP_CHANGES.json"))
  versions = existing["versions"]
  entry = versions.get(milestone.version, {}).copy()
  agnos = re.findall(r'^\s*export AGNOS_VERSION="([0-9.]+)"$', git("show", f"{base}:launch_env.sh"), re.M)
  if len(agnos) != 1:
    raise Refused("Could not determine AGNOS_VERSION from launch_env.sh.")
  entry["agnos_version"] = agnos[0]
  for category in CATEGORIES:
    if items := [*entry.get(category, []), *notes.items.get(category, [])]:
      entry[category] = list(dict.fromkeys(items))
  if not any(entry.get(category) for category in CATEGORIES):
    return {}
  existing["versions"] = {milestone.version: entry, **{k: v for k, v in versions.items() if k != milestone.version}}
  return {"BPVERSION": f"{milestone.version}\n", "BP_CHANGES.json": json.dumps(existing, ensure_ascii=False, indent=2) + "\n"}


def report(milestone: Milestone, notes: Notes) -> str:
  count = sum(map(len, notes.items.values()))
  lines = [f"{milestone.title}: {count} release notes."]
  for label, numbers in (("Missing or invalid release notes", notes.missing), ("PRs to check for a linked issue", notes.unlinked)):
    if numbers:
      lines.append(f"{label}: " + ", ".join(f"#{number}" for number in numbers))
  return "\n".join(lines)


def draft_body(issue: int, report_line: str) -> str:
  return f"""## What and why

Closes #{issue}

Prepare the next BluePilot release from its milestone. `BPVERSION` matches the release version, and
`BP_CHANGES.json` contains contributor-written notes in the on-device format. The bot updates this PR
while it is a draft. Mark it ready when a maintainer takes over release preparation.

{START}
{report_line}
{END}

## With the feature off

Release metadata and owner-facing notes only.

## How it was tested

The workflow assembled the notes from merged PRs in the current bp-dev history. Check the linked
release issue and the draft in the BluePilot Development project. Review milestone scope,
dependencies, and the [release preparations](https://github.com/BluePilotDev/bluepilot/blob/bp-dev/docs/RELEASING.md)
before taking over the draft.

## Validation

- [ ] build release
- [ ] static analysis
- [ ] unit tests
- [ ] process replay
- [ ] install smoke
- [ ] bluepilot-hooks
"""


def pull_request(token: str, milestone: Milestone) -> dict | None:
  matches = json.loads(gh(token, "pr", "list", "-R", REPO, "--head", milestone.branch, "--base", BASE,
                          "--state", "all", "--json", "number,state,author,isDraft,isCrossRepository,body,milestone"))
  prs = [pr for pr in matches if not pr["isCrossRepository"]]
  if len(prs) > 1:
    raise Refused(f"Multiple PRs use {milestone.branch}.")
  if not prs:
    return None
  pr = prs[0]
  author = pr["author"] or {}
  if author.get("login") != BOT_ACTOR or not author.get("is_bot") or pr["body"].count(START) != 1 or pr["body"].count(END) != 1:
    raise Refused(f"PR #{pr['number']} is outside changelog bot ownership.")
  return pr


def refresh_branch(token: str, git: Git, milestone: Milestone, base: str, files: dict[str, str]) -> None:
  old = remote_branch(git, milestone.branch)
  if old:
    author = git("show", "-s", "--format=%an", old)
    if author != BOT_LOGIN or milestone.marker not in git("show", "-s", "--format=%B", old).splitlines():
      raise Refused(f"{milestone.branch} is outside changelog bot ownership.")
    if git.is_ancestor(base, old) and all(git("show", f"{old}:{name}") == value.strip() for name, value in files.items()):
      return
  git("switch", "--detach", base)
  if old and not git.is_ancestor(old, base):
    # Keep the previous bot commit in history. Rebuild its generated files from the latest bp-dev.
    git("merge", "--no-ff", "--no-commit", "-s", "ours", old)
  for name, value in files.items():
    (git.cwd / name).write_text(value, encoding="utf-8")
  git("add", "--", *FILES)
  if not set(git("diff", "--cached", "--name-only", base).splitlines()) <= set(FILES):
    raise Refused("The changelog commit includes unexpected files.")
  git(*BOT, "commit", "-m", f"Prepare {milestone.title} changelog", "-m", milestone.marker)
  if remote_branch(git, BASE) != base or remote_branch(git, milestone.branch) != old:
    raise Refused("A branch moved while generating the changelog. Rerun from the latest bp-dev.")
  # Pass the installation credential via the environment so it stays out of the remote URL and logs.
  auth = base64.b64encode(f"x-access-token:{token}".encode()).decode()
  git("--config-env=http.https://github.com/.extraheader=BP_GIT_AUTH", "push", "-q", "origin",
      f"HEAD:refs/heads/{milestone.branch}", env={**os.environ, "BP_GIT_AUTH": f"Authorization: Basic {auth}", "GIT_TERMINAL_PROMPT": "0"})


def publish(token: str, git: Git, base: str, milestone: Milestone, issue: int, files: dict[str, str], report_line: str) -> None:
  pr = pull_request(token, milestone)
  if pr and (pr["state"] != "OPEN" or not pr["isDraft"]):
    print(f"PR #{pr['number']} is with maintainers.")
    return
  if not files and not pr:
    return
  with TemporaryDirectory() as folder:
    body = Path(folder) / "body.md"
    if pr:
      prefix, remainder = pr["body"].split(START, 1)
      _, suffix = remainder.split(END, 1)
      body.write_text(f"{prefix}{START}\n{report_line}\n{END}{suffix}", encoding="utf-8")
    else:
      body.write_text(draft_body(issue, report_line), encoding="utf-8")
    if files:
      refresh_branch(token, git, milestone, base, files)
    if pr:
      if body.read_text(encoding="utf-8") != pr["body"]:
        gh(token, "pr", "edit", str(pr["number"]), "-R", REPO, "--body-file", str(body))
      if (pr["milestone"] or {}).get("number") != milestone.number:
        gh(token, "api", "--method", "PATCH", f"repos/{REPO}/issues/{pr['number']}", "-F", f"milestone={milestone.number}", "--silent")
    else:
      title = f"{milestone.title_tag} Prepare {milestone.title}"
      gh(token, "pr", "create", "--draft", "-R", REPO, "--head", milestone.branch, "--base", BASE,
         "--title", title, "--body-file", str(body), "--milestone", milestone.title)


def main() -> int:
  git = Git(".")
  reader = os.environ["GH_TOKEN"]
  writer = os.environ.get("BP_TOKEN")
  base = git("rev-parse", "HEAD")
  current = git("show", f"{base}:BPVERSION")
  for milestone in milestones(pages(reader, "milestones?state=open&per_page=100"), parse_tag(current, "")):
    tag = f"refs/tags/v{current}"
    if not git.ok("merge-base", "--is-ancestor", tag, base):
      print(f"Waiting for v{current} on bp-dev before preparing {milestone.title}.")
      continue
    issues = pages(reader, f"issues?milestone={milestone.number}&state=all&per_page=100")
    issue = tracking_issue(issues, milestone)
    if issue is None:
      print(f"Waiting for the release tracking issue for {milestone.title}.")
      continue
    notes = collect(reader, git, issues, base, tag)
    files = render(git, base, milestone, notes)
    line = report(milestone, notes)
    if not files:
      line += "\nWaiting for a usable release note. Any earlier draft still contains its previous preview."
    print(line)
    if summary := os.environ.get("GITHUB_STEP_SUMMARY"):
      with open(summary, "a", encoding="utf-8") as file:
        file.write(f"{line}\n\n")
    if writer and os.environ.get("GITHUB_REPOSITORY") == REPO and os.environ.get("GITHUB_REF") == f"refs/heads/{BASE}":
      publish(writer, git, base, milestone, issue, files, line)
    elif files:
      print(f"Would update {milestone.branch} with BPVERSION {milestone.version} and its changelog, linked to issue #{issue}.")
  return 0


if __name__ == "__main__":
  try:
    sys.exit(main())
  except Refused as error:
    sys.exit(f"::error::{error}")
