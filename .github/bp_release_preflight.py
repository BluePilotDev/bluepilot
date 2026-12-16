#!/usr/bin/env python3
"""BluePilot: the release preflight (#334). Read-only checks before a release is cut: one line per check, exit 1 if any fails.
Nothing is written anywhere (git ls-remote, gh api GETs, and HEAD requests to the short links).
usage: bp_release_preflight.py X.Y.Z [--short-link NAME]
  X.Y.0 = a new version, X.Y.Z with Z > 0 = a patch (docs/RELEASE_RUNBOOK.md). NAME: the version's bit.ly link, if not bp-XY.
A fact that can't be read is a FAIL line naming it, and the checks that need it are left out."""
import http.client
import json
import os
import re
import subprocess
import sys
from dataclasses import dataclass

from bp_release import SECTIONS, VERSION, Config, Refused, parse_tag, push_not_green, version_branch
from bpx_sync import HOLD_LABEL, MIRROR, REPO, Git

CFG = Config()
UPSTREAM = "ford-op/bp-sunnypilot"
Line = tuple[str, str, str]  # (ok | FAIL | info, the check's name, a short plain reason)
RESOLVE_PREFIX = "sync/resolve-"  # the resolve branches of a sync: the job's, or a maintainer's


@dataclass(frozen=True)
class Unread:
  """A fact that couldn't be read: the checks that need it are left out (the read's own FAIL line says what happened)."""
  what: str


def _run(rule, *facts) -> list[Line]:
  """A rule's lines, or none when one of its facts couldn't be read."""
  if any(isinstance(f, Unread) for f in facts):
    return []
  lines = rule(*facts)
  return lines if isinstance(lines, list) else [lines]


def fmt(version: tuple[int, int, int]) -> str:
  return ".".join(map(str, version))


def check_newer(version: tuple[int, int, int], current_bpversion: str | None) -> Line:
  """A new version is higher than the one on bp-current: the release job never moves bp-current back."""
  if not current_bpversion or not re.fullmatch(VERSION, current_bpversion):
    return "FAIL", "version", f"{CFG.current} has no BPVERSION of the form X.Y.Z: put it right before releasing"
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
  """Open PRs into bp-dev that block a release: the sync PR (from the bp-sunnypilot mirror) and any resolve PR, from this
  repo's own branches (never a fork's), and any PR the job held."""
  return [{"number": p["number"], "held": HOLD_LABEL in [label["name"] for label in p["labels"]]} for p in prs
          if ((p["headRefName"] == MIRROR or p["headRefName"].startswith(RESOLVE_PREFIX)) and not p["isCrossRepository"])
          or HOLD_LABEL in [label["name"] for label in p["labels"]]]


def upstream_sync_prs(prs: list[dict]) -> list[int]:
  """ford-op/bp-sunnypilot's open sync PR (from sunnypilot-clean) and resolve PRs (sync/resolve-*)."""
  return [p["number"] for p in prs if p["headRefName"] == "sunnypilot-clean" or p["headRefName"].startswith("sync/resolve-")]


def check_ours(ours: list[dict]) -> Line:
  """A sync landing mid-release would put untested upstream code under the tag."""
  if ours:
    names = ", ".join(f"#{p['number']}" + (f" (held: {HOLD_LABEL})" if p["held"] else "") for p in ours)
    return "FAIL", "sync PRs", f"open against {CFG.source}: {names}: let it merge or close it first"
  return "ok", "sync PRs", f"none open against {CFG.source}"


def check_upstream(upstream: list[int]) -> Line:
  if upstream:
    names = ", ".join(f"{UPSTREAM} #{n}" for n in upstream)
    return "FAIL", "upstream sync PRs", f"open: {names}: wait for it, or disable upstream sync there (docs/RELEASING.md)"
  return "ok", "upstream sync PRs", f"none open in {UPSTREAM}"


def check_sync(ours: list[dict] | Unread, upstream: list[int] | Unread) -> list[Line]:
  return [*_run(check_ours, ours), *_run(check_upstream, upstream)]


FIXED_LINKS = ("bp-current", "bp-sp", "bp-dev")  # never change; their targets come from the README's install table


def default_short(version: tuple[int, int, int]) -> str:
  return f"bp-{version[0]}{version[1]}"


def expected_links(version: tuple[int, int, int], readme: str | None | Unread, short: str | None = None) -> dict:
  """Short link -> the installer URL it must redirect to (no scheme). None: the README doesn't name the link; Unread: the
  README couldn't be read. short: the version's link when the maintainer named another one (bp-80 is taken, say)."""
  named = dict(re.findall(r"`bit\.ly/(bp-[\w.-]+)` \| `(installer\.comma\.ai/[^`]+)`", readme)) if isinstance(readme, str) else {}
  fixed = {k: readme if isinstance(readme, Unread) else named.get(k) for k in FIXED_LINKS}
  return {short or default_short(version): f"installer.comma.ai/BluePilotDev/{version_branch(CFG, version)}", **fixed}


def _bare(url: str) -> str:
  return re.sub(r"^https?://", "", url).rstrip("/")


def check_links(expected: dict[str, str | None], actual: dict[str, str | None]) -> list[Line]:
  """actual: where each bit.ly link redirects (None: no redirect). Scheme and a trailing slash don't matter. A link or
  README that couldn't be read gets no line here: its read's FAIL line stands for it."""
  lines = []
  for short, want in expected.items():
    got = actual.get(short)
    if isinstance(want, Unread) or isinstance(got, Unread):
      continue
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


def new_version_lines(version, *, current_bpversion, branch_tip, tag, tip, red, ours, upstream, expected, links, milestone) -> list[Line]:
  """Any fact may be an Unread: the checks that need it are left out."""
  return [*_run(check_newer, version, current_bpversion), *_run(check_no_branch, version, branch_tip),
          *_run(check_tag_free, version, tag), *_run(check_green, CFG.source, tip, red), *check_sync(ours, upstream),
          *check_links(expected, links), *_run(milestone_lines, version, milestone)]


def patch_lines(version, *, branch_tip, bpversion, changes, red, tag) -> list[Line]:
  return [*_run(check_branch_exists, version, branch_tip), *_run(check_bpversion, version, bpversion),
          *_run(check_notes, version, changes), *_run(check_green, version_branch(CFG, version), branch_tip, red),
          *_run(check_tag_free, version, tag)]


def failed(lines: list[Line]) -> bool:
  return any(status == "FAIL" for status, _, _ in lines)


def render(lines: list[Line]) -> str:
  return "\n".join(f"{status:<5} {name}: {reason}" for status, name, reason in lines)


# --- gathering: everything below reads from GitHub and bit.ly, and writes nothing ---

class ReadError(Exception):
  """A read that failed (not a 404): its message says what was answered."""


def _gh(token: str, *args: str) -> str:
  r = subprocess.run(["gh", *args], capture_output=True, text=True, env={**os.environ, "GH_TOKEN": token})
  if r.returncode:
    raise ReadError(" ".join(r.stderr.split())[:200] or f"gh exited {r.returncode}")
  return r.stdout


def ls_remote(ref: str) -> str | None:
  """The commit a branch or tag points at in BluePilot's repo (an annotated tag's ^{} line wins), None when it doesn't exist."""
  try:
    out = Git(".")("ls-remote", f"https://github.com/{REPO}.git", ref, f"{ref}^{{}}")
  except subprocess.CalledProcessError as e:
    raise ReadError(f"git ls-remote exited {e.returncode}") from e
  shas = dict(reversed(line.split("\t")) for line in out.splitlines())  # exact names only: ls-remote matches name ends too
  return shas.get(f"{ref}^{{}}") or shas.get(ref)


def content(token: str, sha: str, path: str) -> str | None:
  """A file at a commit; None when the commit has no such file."""
  try:
    return _gh(token, "api", "-H", "Accept: application/vnd.github.raw+json", f"repos/{REPO}/contents/{path}?ref={sha}")
  except ReadError as e:
    if "HTTP 404" in str(e):
      return None
    raise


def bpversion(token: str, sha: str) -> str | None:
  text = content(token, sha, "BPVERSION")
  return None if text is None else text.strip()


def pr_list(token: str, repo: str, *args: str) -> list[dict]:
  return json.loads(_gh(token, "pr", "list", "-R", repo, "--state", "open", "--limit", "1000", *args))


def redirect(short: str) -> str | None:
  """Where bit.ly/<short> redirects, without following it. None: bit.ly has no such link (404). Anything else, a 200 page
  included, is a ReadError: only a redirect counts."""
  conn = http.client.HTTPSConnection("bit.ly", timeout=15)
  try:
    conn.request("HEAD", f"/{short}")
    response = conn.getresponse()
    if response.status == 404:
      return None
    location = response.getheader("Location")
    if response.status not in (301, 302, 307, 308) or not location:
      raise ReadError(f"bit.ly answered HTTP {response.status}, not a redirect")
    return location
  except OSError as e:
    raise ReadError(f"bit.ly didn't answer: {e}") from e
  finally:
    conn.close()


def milestone_items(token: str, version: tuple[int, int, int]) -> list[tuple[int, str]] | None:
  title = f"BluePilot {fmt(version)}"
  numbers = _gh(token, "api", "--paginate", f"repos/{REPO}/milestones?state=all&per_page=100",
                "-q", f'.[] | select(.title == "{title}") | .number').split()
  if not numbers:
    return None
  out = _gh(token, "api", "--paginate", f"repos/{REPO}/issues?milestone={numbers[0]}&state=open&per_page=100", "-q", ".[] | [.number, .title]")
  return [tuple(json.loads(line)) for line in out.splitlines()]


def preflight(version: tuple[int, int, int], token: str, short: str | None = None) -> list[Line]:
  errors: list[Line] = []

  def read(what: str, fn, *args, status: str = "FAIL"):
    """fn(*args), or an Unread and a line saying what couldn't be read."""
    if any(isinstance(a, Unread) for a in args):
      return args[[isinstance(a, Unread) for a in args].index(True)]
    try:
      return fn(*args)
    except (ReadError, subprocess.CalledProcessError, OSError, ValueError) as e:
      reason = f"{e.cmd[0]} exited {e.returncode}" if isinstance(e, subprocess.CalledProcessError) else str(e)
      errors.append((status, "read", f"could not read {what}: {reason}"))
      return Unread(what)

  def at(tip, what: str, fn, *args):
    """A read at a branch tip: None when there is no branch."""
    return None if tip is None else read(what, fn, token, tip, *args)

  tag = read(f"tag v{fmt(version)}", ls_remote, f"refs/tags/{CFG.tag_prefix}{fmt(version)}")
  branch = version_branch(CFG, version)
  branch_tip = read(f"branch {branch}", ls_remote, f"refs/heads/{branch}")
  if version[2]:
    lines = patch_lines(version, branch_tip=branch_tip, tag=tag, bpversion=at(branch_tip, f"BPVERSION on {branch}", bpversion),
                        changes=at(branch_tip, f"BP_CHANGES.json on {branch}", content, "BP_CHANGES.json"),
                        red=at(branch_tip, f"push checks on {branch}", push_not_green) or [])
    return errors + lines
  current = read(f"branch {CFG.current}", ls_remote, f"refs/heads/{CFG.current}")
  tip = read(f"branch {CFG.source}", ls_remote, f"refs/heads/{CFG.source}")
  if tip is None:
    raise Refused(f"there is no branch {CFG.source}")
  expected = expected_links(version, read(f"README.md on {CFG.source}", content, token, tip, "README.md"), short)
  fields = "number,headRefName,labels,isCrossRepository"
  lines = new_version_lines(
    version, current_bpversion=at(current, f"BPVERSION on {CFG.current}", bpversion), branch_tip=branch_tip, tag=tag, tip=tip,
    red=read(f"push checks on {CFG.source}", push_not_green, token, tip),
    ours=read(f"open PRs into {CFG.source}", lambda: sync_prs(pr_list(token, REPO, "--base", CFG.source, "--json", fields))),
    upstream=read(f"open PRs in {UPSTREAM}", lambda: upstream_sync_prs(pr_list(token, UPSTREAM, "--json", "number,headRefName"))),
    expected=expected, links={s: read(f"bit.ly/{s}", redirect, s) for s in expected},
    milestone=read(f"milestone BluePilot {fmt(version)}", milestone_items, token, version, status="info"))
  return errors + lines


def main(argv: list[str]) -> int:
  try:
    args = argv[1:]
    short = None
    if len(args) == 3 and args[1] == "--short-link":
      short = args.pop(2)
      args.pop(1)
      if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", short):
        raise Refused(f"{short!r} isn't a bit.ly link name: use letters, digits, - and _")
    if len(args) != 1:
      raise Refused("usage: bp_release_preflight.py X.Y.Z [--short-link NAME]")
    version = parse_tag(args[0], "")
    token = os.environ.get("GH_TOKEN") or subprocess.run(["gh", "auth", "token"], check=True, stdout=subprocess.PIPE, text=True).stdout.strip()
    lines = preflight(version, token, short)
  except Refused as e:
    lines = [("FAIL", "preflight", str(e))]
  print(render(lines))
  return 1 if failed(lines) else 0


if __name__ == "__main__":
  sys.exit(main(sys.argv))
