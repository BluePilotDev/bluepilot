"""
What a downloaded update brings, for the comma 3X's update view (openpilot/selfdrive/ui/bp/widgets/update_alert_bp.py):
read from the ready build itself (updated's finalized copy) against the installed one.

- BluePilot: the new build's BP_CHANGES.json entries newer than the installed BPVERSION, up to the new BPVERSION, and
  the commits between the installed commit and the new one (a dev branch keeps its BPVERSION, so its commits are all
  that tells what changed).
- SP: the sunnypilot releases in the new build's CHANGELOG.md above the installed one's newest; with none newer, its
  newest, which is what upstream's update view and Software panel show (updated's UpdaterNewReleaseNotes is that
  release). When the build can't be read, that param itself.
- OP: the openpilot releases in the new build's RELEASES.md the same way (its newest when none is newer).
- AGNOS: the new build's launch_env.sh version, when it is not the one running.

load() reads files and runs git: call it off the UI thread (UpdateAlertBP does, once per update).
"""
import html
import json
import os
import re
import subprocess
from dataclasses import dataclass, field

STAGING_ROOT = os.getenv("UPDATER_STAGING_ROOT", "/data/safe_staging")
FINALIZED = os.path.join(STAGING_ROOT, "finalized")  # as openpilot/system/updated/updated.py

MAX_RELEASES = 3     # releases shown per source: a device that skipped many sees the newest few
MAX_COMMITS = 40
GIT_TIMEOUT = 5.0

# section tones, for the view's colors
NEW, FIX, REMOVED, ISSUE, INFO = "new", "fix", "removed", "issue", "info"

BP_CATEGORIES = (
  ("changes", "New and changed", NEW),
  ("fixes", "Fixes", FIX),
  ("removals", "Removed", REMOVED),
  ("known_issues", "Known issues", ISSUE),
)

_VERSION_HEADER = re.compile(r"^(?:(sunnypilot)\s+)?Version\s+(\S+)(?:\s+\(([^)]*)\))?\s*$")
_RULE = re.compile(r"^[=*\-]{4,}\s*$")
_BULLET = re.compile(r"^(\s*)[*\-]\s+(.*)$")
_BY = re.compile(r"\s+by\s+(@[\w\-]+)(?:\s+in\s+\S+)?\s*$")
_PR = re.compile(r"/pull/(\d+)")
_URL = re.compile(r"\s*\(?https?://\S+\)?")
_AGNOS = re.compile(r'AGNOS_VERSION="([^"]+)"')
_RELEASE_TAG = re.compile(r"^\[BP\s*[\d.]+\]\s*")  # "[BP 8.0] " on release integration commits


@dataclass(frozen=True)
class Item:
  text: str
  meta: str = ""                          # "#1830 @sunnyhaibin": a changelog entry's PR and author
  tags: tuple[str, ...] = ()              # BP_CHANGES device tags: "C3X", "C4"
  depth: int = 0                          # 1: a bullet under the one before it


@dataclass(frozen=True)
class Section:
  title: str
  tone: str
  items: tuple[Item, ...]


@dataclass(frozen=True)
class Release:
  source: str                             # "BluePilot", "sunnypilot", "openpilot"
  version: str
  date: str = ""
  agnos: str = ""
  sections: tuple[Section, ...] = ()
  installed: bool = False                 # no newer release in the update: this one is what runs now too


@dataclass(frozen=True)
class Commit:
  sha: str
  subject: str


@dataclass(frozen=True)
class UpdateNotes:
  bp_from: str = ""
  bp_to: str = ""
  agnos_from: str = ""
  agnos_to: str = ""                      # set only when it differs from agnos_from: the install flashes AGNOS
  bp: tuple[Release, ...] = ()
  commits: tuple[Commit, ...] = ()
  commits_total: int = 0
  sp: tuple[Release, ...] = ()
  op: tuple[Release, ...] = ()
  errors: tuple[str, ...] = field(default=())

  @property
  def has_bp(self) -> bool:
    return bool(self.bp or self.commits)


def version_key(version: str) -> tuple[int, ...] | None:
  """"8.0.1" -> (8, 0, 1); "2026.002.000" -> (2026, 2, 0); None if it is not dotted numbers."""
  parts = (version or "").strip().lstrip("vV").split(".")
  try:
    return tuple(int(p) for p in parts)
  except ValueError:
    return None


def _read(path: str) -> str:
  try:
    with open(path, encoding="utf-8", errors="replace") as f:
      return f.read()
  except OSError:
    return ""


def read_bp_version(root: str) -> str:
  lines = _read(os.path.join(root, "BPVERSION")).strip().splitlines()
  return lines[0].strip() if lines else ""


_new_bp_versions: dict[str, str] = {}


def new_bp_version(description: str, root: str = FINALIZED) -> str:
  """The ready update's BluePilot version, its BPVERSION in updated's finalized copy: the description updated writes
  carries sunnypilot's. Read once per description (it names the new commit); "" while it can't be read."""
  if description not in _new_bp_versions:
    version = read_bp_version(root)
    if not version:
      return ""
    _new_bp_versions.clear()
    _new_bp_versions[description] = version
  return _new_bp_versions[description]


def read_agnos_version(root: str) -> str:
  m = _AGNOS.search(_read(os.path.join(root, "launch_env.sh")))
  return m.group(1) if m else ""


def _bp_items(raw: list) -> tuple[Item, ...]:
  items = []
  for entry in raw:
    if not isinstance(entry, str) or not entry.strip():
      continue
    text, *tags = entry.split("|")
    items.append(Item(text.strip(), tags=tuple(t.strip() for t in tags if t.strip())))
  return tuple(items)


def bp_release(version: str, entry: dict, installed: bool = False) -> Release:
  sections = tuple(Section(title, tone, _bp_items(entry.get(key) or []))
                   for key, title, tone in BP_CATEGORIES if _bp_items(entry.get(key) or []))
  return Release("BluePilot", version, agnos=str(entry.get("agnos_version") or ""), sections=sections, installed=installed)


def bp_releases(changes: dict, bp_from: str, bp_to: str) -> tuple[Release, ...]:
  """The BP_CHANGES.json entries after bp_from up to bp_to, newest first. None newer (a dev build that keeps its
  version): the bp_to entry, marked installed."""
  versions = changes.get("versions") if isinstance(changes, dict) else None
  if not isinstance(versions, dict):
    return ()
  lo, hi = version_key(bp_from), version_key(bp_to)
  picked = []
  for v, entry in versions.items():
    k = version_key(v)
    if k is None or not isinstance(entry, dict):
      continue
    if (lo is None or k > lo) and (hi is None or k <= hi):
      picked.append((k, v, entry))
  picked.sort(reverse=True)
  if picked:
    return tuple(bp_release(v, e) for _, v, e in picked[:MAX_RELEASES])
  if isinstance(versions.get(bp_to), dict):
    return (bp_release(bp_to, versions[bp_to], installed=True),)
  return ()


def clean_entry(text: str, depth: int = 0) -> Item:
  """A changelog line: "ui: fix x by @a in https://github.com/o/r/pull/12" -> Item("ui: fix x", "#12 @a")."""
  meta = []
  pr = _PR.search(text)
  by = _BY.search(text)
  if by:
    text = text[:by.start()]
  text = re.sub(r"\s+in$", "", _URL.sub("", text).strip()).rstrip(":").strip()
  if pr:
    meta.append(f"#{pr.group(1)}")
  if by:
    meta.append(by.group(1))
  return Item(text, " ".join(meta), depth=depth)


def parse_changelog(text: str, source: str) -> list[Release]:
  """CHANGELOG.md (sunnypilot) or RELEASES.md (openpilot): releases newest first. A top-level bullet with sub-bullets
  is a section of its own; the top-level bullets with none are gathered in one "Highlights" section, as are a
  section's deeper bullets under it."""
  releases: list[Release] = []
  lines = text.splitlines()
  i = 0
  while i < len(lines):
    m = _VERSION_HEADER.match(lines[i].strip())
    if not m:
      i += 1
      continue
    version, date = m.group(2), (m.group(3) or "").strip()
    if "X" in date:  # "2026-XX-XX": not released yet
      date = ""
    i += 1
    groups: list[tuple[str, list[tuple[str, int]]]] = []   # (top-level text, its sub-bullets and their indents)
    while i < len(lines) and not _VERSION_HEADER.match(lines[i].strip()):
      b = _BULLET.match(lines[i])
      if b and not _RULE.match(lines[i].strip()):
        indent, body = len(b.group(1)), b.group(2).strip()
        if indent == 0:
          groups.append((body, []))
        elif groups:
          groups[-1][1].append((body, indent))
      i += 1
    sections: list[Section] = []
    highlights: list[Item] = []
    for top, subs in groups:
      if top.lower().startswith("full changelog"):
        continue
      if subs:
        title = clean_entry(top).text
        tone = INFO if "contributor" in title.lower() else NEW
        base = min(ind for _, ind in subs)
        sections.append(Section(title, tone, tuple(clean_entry(s, int(ind > base)) for s, ind in subs)))
      else:
        highlights.append(clean_entry(top))
    if highlights:
      sections.append(Section("Highlights", NEW, tuple(highlights)))
    releases.append(Release(source, version, date, sections=tuple(sections)))
  return releases


_TAG = re.compile(r"<\s*(/?)\s*([a-zA-Z0-9]+)[^>]*>|([^<]+)")


def html_to_markdown(text: str) -> str:
  """updated's release notes (openpilot/common/markdown.parse_markdown's HTML) back to the markdown it came from, so
  parse_changelog reads them as it reads CHANGELOG.md."""
  lines: list[str] = []
  buf: list[str] = []
  prefix, depth = "", 0

  def flush(suffix: str = ""):
    nonlocal prefix
    body = html.unescape("".join(buf)).strip()
    if body:
      lines.append(prefix + body + suffix)
    buf.clear()
    prefix = ""

  for closing, tag, chunk in _TAG.findall(text or ""):
    tag = tag.lower()
    if chunk:
      buf.append(chunk.replace("\n", " "))
    elif tag == "ul":
      flush()
      depth = depth + (-1 if closing else 1)
    elif tag == "li" and not closing:
      flush()
      prefix = "  " * max(depth - 1, 0) + "* "
    elif tag in ("li", "p") or (tag.startswith("h") and not closing):
      flush()
    elif tag.startswith("h") and closing:
      flush()
      lines.append("=" * 8)
    elif tag == "br":
      flush()
  flush()
  return "\n".join(lines) + "\n"


def stock_release(notes: str, source: str = "sunnypilot") -> tuple[Release, ...]:
  """updated's release notes (HTML) as a release; its plain lines under "Release notes" when they have no version
  header; () when empty."""
  md = html_to_markdown(notes)
  releases = parse_changelog(md, source)
  if releases:
    return (releases[0],)
  items = tuple(Item(ln.lstrip("*- ").strip()) for ln in md.splitlines() if ln.strip() and not _RULE.match(ln.strip()))
  return (Release(source, "", sections=(Section("Release notes", INFO, items),)),) if items else ()


def newer_releases(new: list[Release], installed: list[Release]) -> tuple[Release, ...]:
  """The releases in the new file above the installed file's newest; none newer: the newest, marked installed."""
  if not new:
    return ()
  top = installed[0].version if installed else ""
  top_key = version_key(top)
  out = []
  for r in new:
    k = version_key(r.version)
    if r.version == top or (k is not None and top_key is not None and k <= top_key):
      break
    out.append(r)
  if out:
    return tuple(out[:MAX_RELEASES])
  r = new[0]
  return (Release(r.source, r.version, r.date, r.agnos, r.sections, installed=True),)


def git_commits(new_root: str, from_commit: str) -> tuple[tuple[Commit, ...], int]:
  """The new build's commits after from_commit (no merges), newest first, and how many there are."""
  if not from_commit or not os.path.isdir(new_root):
    return (), 0
  rng = f"{from_commit}..HEAD"
  try:
    total = int(subprocess.run(["git", "rev-list", "--count", "--no-merges", rng], cwd=new_root, capture_output=True,
                               text=True, timeout=GIT_TIMEOUT, check=True).stdout.strip() or 0)
    out = subprocess.run(["git", "log", "--no-merges", f"-n{MAX_COMMITS}", "--format=%h%x09%s", rng], cwd=new_root,
                         capture_output=True, text=True, timeout=GIT_TIMEOUT, check=True).stdout
  except (OSError, ValueError, subprocess.SubprocessError):
    return (), 0
  commits = tuple(Commit(sha, _RELEASE_TAG.sub("", subject)) for sha, subject in
                  (ln.split("\t", 1) for ln in out.splitlines() if "\t" in ln))
  return commits, total


def _load_json(path: str) -> dict:
  try:
    with open(path, encoding="utf-8") as f:
      data = json.load(f)
    return data if isinstance(data, dict) else {}
  except (OSError, ValueError):
    return {}


def read_bp_release(root: str, version: str) -> Release | None:
  """Read one BluePilot version's release notes from the installed app."""
  versions = _load_json(os.path.join(root, "BP_CHANGES.json")).get("versions")
  entry = versions.get(version) if isinstance(versions, dict) else None
  return bp_release(version, entry) if isinstance(entry, dict) else None


def load(new_root: str, cur_root: str, cur_commit: str, agnos_running: str, stock_notes: str = "") -> UpdateNotes:
  """Everything the update view shows. new_root: updated's finalized copy; cur_root: the running install;
  stock_notes: updated's UpdaterNewReleaseNotes (HTML), for when the new build's CHANGELOG.md can't be read."""
  errors = []
  bp_from, bp_to = read_bp_version(cur_root), read_bp_version(new_root)
  changes = _load_json(os.path.join(new_root, "BP_CHANGES.json"))
  if not changes and os.path.isdir(new_root):
    errors.append("BP_CHANGES.json unreadable")
  bp = bp_releases(changes, bp_from, bp_to)
  commits, total = git_commits(new_root, cur_commit)

  def releases(name: str, source: str) -> tuple[Release, ...]:
    new = parse_changelog(_read(os.path.join(new_root, name)), source)
    cur = parse_changelog(_read(os.path.join(cur_root, name)), source)
    return newer_releases(new, cur)

  sp = releases("CHANGELOG.md", "sunnypilot") or stock_release(stock_notes)
  op = releases("RELEASES.md", "openpilot")

  agnos_to = read_agnos_version(new_root)
  if not agnos_running or agnos_to == agnos_running:  # unknown (a PC) or the same: no flash to tell of
    agnos_to = ""
  return UpdateNotes(bp_from, bp_to, agnos_running, agnos_to, bp, commits, total, sp, op, tuple(errors))
