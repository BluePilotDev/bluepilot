#!/usr/bin/env python3
"""BluePilot: the release preflight (#334). Read-only checks before a release is cut: one line per check, exit 1 if any fails.
Nothing is written anywhere (git ls-remote, gh api GETs, and HEAD requests to the short links).
usage: bp_release_preflight.py X.Y.Z   (X.Y.0 = a new version, X.Y.Z with Z > 0 = a patch; see docs/RELEASE_RUNBOOK.md)"""
import http.client
import json
import os
import re
import subprocess
import sys

from bp_release import SECTIONS, VERSION, Config, Refused, parse_tag, push_not_green, version_branch
from bpx_sync import HOLD_LABEL, REPO, Git, gh, job_branch

CFG = Config()
UPSTREAM = "ford-op/bp-sunnypilot"
Line = tuple[str, str, str]  # (ok | FAIL | info, the check's name, a short plain reason)


def fmt(version: tuple[int, int, int]) -> str:
  return ".".join(map(str, version))


def check_newer(version: tuple[int, int, int], current_bpversion: str | None) -> Line:
  """A new version is higher than the one on bp-current: the release job never moves bp-current back."""
  if not current_bpversion or not re.fullmatch(VERSION, current_bpversion):
    return "FAIL", "version", f"can't read BPVERSION on {CFG.current}: put it right before releasing"
  current = tuple(map(int, current_bpversion.split(".")))
  if version <= current:
    return "FAIL", "version", f"{fmt(version)} isn't higher than {current_bpversion} on {CFG.current}"
  return "ok", "version", f"{fmt(version)} is higher than {current_bpversion} on {CFG.current}"


def check_no_branch(version: tuple[int, int, int], tip: str | None) -> Line:
  branch = version_branch(CFG, version)
  if tip:
    return "FAIL", "version branch", f"{branch} already exists at {tip[:8]}: a version is released once, release a patch"
  return "ok", "version branch", f"{branch} doesn't exist yet"


def check_green(branch: str, tip: str | None, red: list[str]) -> Line:
  """red: bp_release.not_green() for the tip, the same rule the release job applies to the tagged commit."""
  if not tip:
    return "FAIL", "push checks", f"there is no branch {branch}"
  if red:
    return "FAIL", "push checks", f"{branch} tip {tip[:8]}: not green: {', '.join(red)} (wait for them, or fix them first)"
  return "ok", "push checks", f"{branch} tip {tip[:8]}: all green"


def sync_prs(prs: list[dict]) -> list[dict]:
  """Open PRs into bp-dev that block a release: the sync job's own PR, and any PR it held."""
  return [{"number": p["number"], "held": HOLD_LABEL in [label["name"] for label in p["labels"]]} for p in prs
          if (p["headRefName"] == job_branch(CFG.source) and not p["isCrossRepository"])
          or HOLD_LABEL in [label["name"] for label in p["labels"]]]


def upstream_sync_prs(prs: list[dict]) -> list[int]:
  """ford-op/bp-sunnypilot's open sync PR (from sunnypilot-clean) and resolve PRs (sync/resolve-*)."""
  return [p["number"] for p in prs if p["headRefName"] == "sunnypilot-clean" or p["headRefName"].startswith("sync/resolve-")]


def check_sync(ours: list[dict], upstream: list[int]) -> list[Line]:
  """A sync landing mid-release would put untested upstream code under the tag."""
  lines = []
  if ours:
    names = ", ".join(f"#{p['number']}" + (f" (held: {HOLD_LABEL})" if p["held"] else "") for p in ours)
    lines.append(("FAIL", "sync PRs", f"open against {CFG.source}: {names}: let it merge or close it first"))
  else:
    lines.append(("ok", "sync PRs", f"none open against {CFG.source}"))
  if upstream:
    names = ", ".join(f"{UPSTREAM} #{n}" for n in upstream)
    lines.append(("FAIL", "upstream sync PRs", f"open: {names}: wait for it, or disable upstream sync there (docs/RELEASING.md)"))
  else:
    lines.append(("ok", "upstream sync PRs", f"none open in {UPSTREAM}"))
  return lines


FIXED_LINKS = ("bp-current", "bp-sp", "bp-dev")  # never change; their targets come from the README's install table


def expected_links(version: tuple[int, int, int], readme: str) -> dict[str, str | None]:
  """Short link -> the installer URL it must redirect to (no scheme). None: the README doesn't name the link."""
  named = dict(re.findall(r"`bit\.ly/(bp-[\w.-]+)` \| `(installer\.comma\.ai/[^`]+)`", readme))
  branch = version_branch(CFG, version)
  return {f"bp-{version[0]}{version[1]}": f"installer.comma.ai/BluePilotDev/{branch}", **{k: named.get(k) for k in FIXED_LINKS}}


def _bare(url: str) -> str:
  return re.sub(r"^https?://", "", url).rstrip("/")


def check_links(expected: dict[str, str | None], actual: dict[str, str | None]) -> list[Line]:
  """actual: where each bit.ly link redirects (None: no redirect). Scheme and a trailing slash don't matter."""
  lines = []
  for short, want in expected.items():
    got = actual.get(short)
    if want is None:
      lines.append(("FAIL", "short link", f"bit.ly/{short}: README.md on {CFG.source} doesn't name its target"))
    elif got is None:
      lines.append(("FAIL", "short link", f"bit.ly/{short} doesn't redirect: create it, to {want}"))
    elif _bare(got) != want:
      lines.append(("FAIL", "short link", f"bit.ly/{short} -> {_bare(got)}, not {want}: point it there"))
    else:
      lines.append(("ok", "short link", f"bit.ly/{short} -> {want}"))
  return lines


def milestone_lines(version: tuple[int, int, int], items: list[tuple[int, str]] | None) -> list[Line]:
  """Never a failure: shows what the release leaves behind. items: the milestone's open issues and PRs, None: no milestone."""
  title = f"BluePilot {fmt(version)}"
  if items is None:
    return [("info", "milestone", f"there is no milestone {title}")]
  if not items:
    return [("info", "milestone", f"{title}: 0 open items")]
  return [("info", "milestone", f"{title}: {len(items)} open items (they stay where they are)"),
          *[("info", "milestone", f"#{n} {t}") for n, t in items]]


def check_branch_exists(version: tuple[int, int, int], tip: str | None) -> Line:
  branch = version_branch(CFG, version)
  if not tip:
    return "FAIL", "version branch", f"there is no branch {branch}: release {version[0]}.{version[1]}.0 first"
  return "ok", "version branch", f"{branch} is at {tip[:8]}"


def check_bpversion(version: tuple[int, int, int], bpversion: str | None) -> Line:
  branch = version_branch(CFG, version)
  if bpversion != fmt(version):
    return "FAIL", "BPVERSION", f"{branch} tip has {bpversion!r}, not {fmt(version)}: merge the patch PR that sets it"
  return "ok", "BPVERSION", f"{branch} tip has {fmt(version)}"


def check_notes(version: tuple[int, int, int], changes: str | None) -> Line:
  """BP_CHANGES.json at the tip has an entry for the version with at least one note for owners (AGNOS alone isn't one)."""
  branch = version_branch(CFG, version)
  try:
    entry = json.loads(changes or "")["versions"][fmt(version)]
    has_note = any(isinstance(i, str) and i.strip() for key, _ in SECTIONS for i in entry.get(key) or [])
  except (ValueError, KeyError, TypeError, AttributeError):
    has_note = False
  if not has_note:
    return "FAIL", "BP_CHANGES.json", f"{branch} tip has no {fmt(version)} entry with a note: the patch PR adds it"
  return "ok", "BP_CHANGES.json", f"{branch} tip has a {fmt(version)} entry"


def check_tag_free(version: tuple[int, int, int], sha: str | None) -> Line:
  tag = f"{CFG.tag_prefix}{fmt(version)}"
  if sha:
    return "FAIL", "tag", f"{tag} already exists at {sha[:8]}: never delete or move it, ask the maintainer"
  return "ok", "tag", f"{tag} doesn't exist yet"


def new_version_lines(version, *, current_bpversion, branch_tip, tip, red, ours, upstream, expected, links, milestone) -> list[Line]:
  return [check_newer(version, current_bpversion), check_no_branch(version, branch_tip), check_green(CFG.source, tip, red),
          *check_sync(ours, upstream), *check_links(expected, links), *milestone_lines(version, milestone)]


def patch_lines(version, *, branch_tip, bpversion, changes, red, tag) -> list[Line]:
  return [check_branch_exists(version, branch_tip), check_bpversion(version, bpversion), check_notes(version, changes),
          check_green(version_branch(CFG, version), branch_tip, red), check_tag_free(version, tag)]


def failed(lines: list[Line]) -> bool:
  return any(status == "FAIL" for status, _, _ in lines)


def render(lines: list[Line]) -> str:
  return "\n".join(f"{status:<5} {name}: {reason}" for status, name, reason in lines)


# --- gathering: everything below reads from GitHub and bit.ly, and writes nothing ---

def ls_remote(ref: str) -> str | None:
  """The commit a branch or tag points at in BluePilot's repo (an annotated tag's ^{} line wins), None when it doesn't exist."""
  out = Git(".")("ls-remote", f"https://github.com/{REPO}.git", ref, f"{ref}^{{}}")
  shas = dict(reversed(line.split("\t")) for line in out.splitlines())  # exact names only: ls-remote matches name ends too
  return shas.get(f"{ref}^{{}}") or shas.get(ref)


def content(token: str, sha: str, path: str) -> str | None:
  r = subprocess.run(["gh", "api", "-H", "Accept: application/vnd.github.raw+json", f"repos/{REPO}/contents/{path}?ref={sha}"],
                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, env={**os.environ, "GH_TOKEN": token})
  return r.stdout if r.returncode == 0 else None


def redirect(short: str) -> str | None:
  """Where bit.ly/<short> redirects, without following it. None: no redirect (bit.ly answers 404 for a missing link)."""
  conn = http.client.HTTPSConnection("bit.ly", timeout=15)
  try:
    conn.request("HEAD", f"/{short}")
    response = conn.getresponse()
    return response.getheader("Location") if response.status in (301, 302, 307, 308) else None
  except OSError:
    return None
  finally:
    conn.close()


def milestone_items(token: str, version: tuple[int, int, int]) -> list[tuple[int, str]] | None:
  title = f"BluePilot {fmt(version)}"
  numbers = gh(token, "api", "--paginate", f"repos/{REPO}/milestones?state=all&per_page=100",
               "-q", f'.[] | select(.title == "{title}") | .number').split()
  if not numbers:
    return None
  out = gh(token, "api", "--paginate", f"repos/{REPO}/issues?milestone={numbers[0]}&state=open&per_page=100", "-q", ".[] | [.number, .title]")
  return [tuple(json.loads(line)) for line in out.splitlines()]


def preflight(version: tuple[int, int, int], token: str) -> list[Line]:
  if version[2]:
    branch_tip = ls_remote(f"refs/heads/{version_branch(CFG, version)}")
    return patch_lines(version, branch_tip=branch_tip, bpversion=branch_tip and (content(token, branch_tip, "BPVERSION") or "").strip(),
                       changes=branch_tip and content(token, branch_tip, "BP_CHANGES.json"),
                       red=push_not_green(token, branch_tip) if branch_tip else [],
                       tag=ls_remote(f"refs/tags/{CFG.tag_prefix}{fmt(version)}"))
  current, tip = ls_remote(f"refs/heads/{CFG.current}"), ls_remote(f"refs/heads/{CFG.source}")
  if not tip:
    raise Refused(f"there is no branch {CFG.source}")
  fields = "number,headRefName,labels,isCrossRepository"
  expected = expected_links(version, content(token, tip, "README.md") or "")
  return new_version_lines(
    version, current_bpversion=current and (content(token, current, "BPVERSION") or "").strip(),
    branch_tip=ls_remote(f"refs/heads/{version_branch(CFG, version)}"), tip=tip, red=push_not_green(token, tip),
    ours=sync_prs(json.loads(gh(token, "pr", "list", "-R", REPO, "--base", CFG.source, "--state", "open", "--json", fields))),
    upstream=upstream_sync_prs(json.loads(gh(token, "pr", "list", "-R", UPSTREAM, "--state", "open", "--json", "number,headRefName"))),
    expected=expected, links={short: redirect(short) for short in expected}, milestone=milestone_items(token, version))


def main(argv: list[str]) -> int:
  try:
    if len(argv) != 2:
      raise Refused("usage: bp_release_preflight.py X.Y.Z")
    version = parse_tag(argv[1], "")
    token = os.environ.get("GH_TOKEN") or subprocess.run(["gh", "auth", "token"], check=True, stdout=subprocess.PIPE, text=True).stdout.strip()
    lines = preflight(version, token)
  except Refused as e:
    lines = [("FAIL", "preflight", str(e))]
  print(render(lines))
  return 1 if failed(lines) else 0


if __name__ == "__main__":
  sys.exit(main(sys.argv))
