"""
What the comma 3X Software panel and the home's Software card say about the updater: pure, so they only draw it.

It starts from the stock updater's params (home_cards.software_view, the stock decisions) and adds what BluePilot's
updater wrapper writes (bluepilot/system/updated/status.py): the phase it is in and its progress, the last check's
result against origin (a local build kept, origin ahead or diverged), the last failure's reason, whether the updater
runs at all (managerState), and the history.
"""
import datetime
from dataclasses import dataclass, replace

from openpilot.bluepilot.system.updated import status as st
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib.home_cards import BAD, GOOD, IDLE, INFO, WORK, Fact

INSTALL = "install"   # reboot to swap the downloaded update in
NO_ACTION = hc.NO_ACTION

PHASE_LABELS = {
  st.PREPARING: "Preparing",
  st.CHECKING: "Checking",
  st.DOWNLOADING: "Downloading",
  st.APPLYING: "Applying",
  st.LFS: "Large files",
  st.AGNOS: "AGNOS update",
  st.FINALIZING: "Finalizing",
}
EVENT_TONES = {
  st.FOUND: INFO,
  st.DOWNLOADED: INFO,
  st.INSTALLED: GOOD,
  st.FAILURE: BAD,
  st.RECOVERED: GOOD,
  st.LOCAL: INFO,
  st.ORPHAN: WORK,
  st.AGNOS_EVENT: INFO,
}
HISTORY_EMPTY = "Nothing yet. Updates found, downloaded and installed show here, and any failure."
# what the full history counts, in this order (the kinds that happened; any other kind is listed after)
KIND_LABELS = {
  st.INSTALLED: "Installed",
  st.DOWNLOADED: "Downloaded",
  st.FOUND: "Updates found",
  st.AGNOS_EVENT: "AGNOS written",
  st.FAILURE: "Failures",
  st.RECOVERED: "Recovered",
  st.LOCAL: "Local build kept",
  st.ORPHAN: "Leftover stopped",
}
CHECK_TEXT = "Refresh"  # beside Download and Install: check origin again without taking the update


@dataclass(frozen=True)
class Progress:
  fraction: float | None  # None: the step has no percent (the bar sweeps)
  text: str


@dataclass(frozen=True)
class HistoryRow:
  title: str
  detail: str
  when: str
  tone: str


@dataclass(frozen=True)
class HistoryEntry:
  """One event in the full history: what happened, how long ago, its exact time, and the detail in full."""
  title: str
  detail: str
  when: str     # "2 h ago"
  stamp: str    # "Dec 05 14:32 UTC" ("" when the clock wasn't set)
  tone: str


@dataclass(frozen=True)
class HistoryTally:
  """How many of one kind of event the history holds, and when the last was."""
  label: str
  count: int
  last: str
  tone: str


@dataclass(frozen=True)
class PanelView:
  title: str                    # the state, large
  tone: str
  detail: str                   # one line under it
  progress: Progress | None     # while the updater works
  action: str                   # hc.CHECK, hc.DOWNLOAD, INSTALL or NO_ACTION
  action_text: str
  action_enabled: bool
  facts: tuple[Fact, ...]
  history: tuple[HistoryRow, ...]
  error: str                    # the last failure in full, "" if none
  notes: str                    # the ready update's release notes, plain text
  running: bool | None          # the updater process: None when unknown
  check_text: str = ""          # a second button, beside Download or Install, to check origin again: "" when none
  check_enabled: bool = False


def fmt_bytes(n: float | None) -> str:
  if n is None:
    return ""
  for unit, size in (("GB", 1e9), ("MB", 1e6), ("KB", 1e3)):
    if n >= size:
      return f"{n / size:.1f} {unit}"
  return f"{int(n)} B"


def fmt_duration(s: float) -> str:
  s = max(0, int(s))
  if s < 60:
    return f"{s} s"
  if s < 3600:
    return f"{s // 60} min"
  h, m = divmod(s // 60, 60)
  return f"{h} h {m} min" if m else f"{h} h"


def ago(t: float, now: float) -> str:
  if t < st.VALID_TIME or now < st.VALID_TIME:
    return "time unknown"
  d = int(now - t)
  if d < 60:
    return "now"
  if d < 3600:
    return f"{d // 60} min ago"
  if d < 86400:
    return f"{d // 3600} h ago"
  if d < 7 * 86400:
    return f"{d // 86400} d ago"
  return datetime.datetime.fromtimestamp(t).strftime("%b %d")


def commits(n: int) -> str:
  return f"{n} commit{'' if n == 1 else 's'}"


def progress(s: st.Status) -> Progress:
  parts = [s.detail] if s.detail else []
  if s.percent is not None and s.phase != st.AGNOS:
    parts.append(f"{s.percent:.0f}%")
  if s.done_bytes:
    parts.append(fmt_bytes(s.done_bytes))
  if s.rate:
    parts.append(f"{fmt_bytes(s.rate)}/s")
  fraction = None if s.percent is None else min(1.0, max(0.0, s.percent / 100))
  return Progress(fraction, ", ".join(parts))


def relation(check: dict) -> Fact | None:
  """This build against origin's commit for the target branch, from the last check."""
  result = check.get("result")
  ahead, behind = check.get("ahead"), check.get("behind")
  remote = (check.get("remote") or "")[:7]
  if result == st.UP_TO_DATE:
    return Fact("Origin", f"same commit, {remote}", GOOD)
  if result == st.KEPT_LOCAL:
    return Fact("Origin", f"{commits(ahead)} behind this build, kept" if isinstance(ahead, int) else
                f"{remote}, older than this build, kept", INFO)
  if result == st.DIVERGED:
    return Fact("Origin", f"{commits(behind or 0)} new, replaces {commits(ahead or 0)} local", WORK)
  if result == st.AVAILABLE:
    return Fact("Origin", f"{behind} new commit{'' if behind == 1 else 's'}" if behind else f"new commits, {remote}", INFO)
  if result == st.SWITCH:
    return Fact("Origin", f"{check.get('branch', '')} {remote}", INFO)
  return None


def history_rows(events: list[st.Event], now: float, most: int = st.HISTORY_LEN) -> tuple[HistoryRow, ...]:
  return tuple(HistoryRow(e.title, e.detail, ago(e.t, now), EVENT_TONES.get(e.kind, IDLE))
               for e in reversed(events[-most:]))


def stamp(t: float) -> str:
  """An event's exact time, in UTC as the device's clock and logs keep it."""
  if t < st.VALID_TIME:
    return ""
  return datetime.datetime.fromtimestamp(t, datetime.UTC).strftime("%b %d %H:%M UTC")


def history_entries(events: list[st.Event], now: float) -> tuple[HistoryEntry, ...]:
  """Every event the updater kept, newest first."""
  return tuple(HistoryEntry(e.title, e.detail, ago(e.t, now), stamp(e.t), EVENT_TONES.get(e.kind, IDLE))
               for e in reversed(events))


def history_tally(events: list[st.Event], now: float) -> tuple[HistoryTally, ...]:
  """Each kind of event that happened: how many, and when the last one was."""
  kinds = [k for k in KIND_LABELS if any(e.kind == k for e in events)]
  kinds += sorted({e.kind for e in events} - set(KIND_LABELS))
  tally = []
  for kind in kinds:
    of_kind = [e for e in events if e.kind == kind]
    last = max(of_kind, key=lambda e: e.t)
    tally.append(HistoryTally(KIND_LABELS.get(kind, kind.capitalize()), len(of_kind), ago(last.t, now),
                              EVENT_TONES.get(kind, IDLE)))
  return tuple(tally)


def _first_line(text: str) -> str:
  lines = [ln.strip() for ln in (text or "").splitlines() if ln.strip()]
  for ln in lines:
    if ln.startswith(("fatal:", "error:")):
      return ln
  return lines[0] if lines else ""


def panel_view(p: hc.UpdaterParams, s: st.Status | None, events: list[st.Event], running: bool | None,
               waiting: bool, now: float, checked: str, notes: str = "", os_version: str = "",
               onroad: bool = False) -> PanelView:
  """`checked` is the stock LastUpdateTime in words; `running` is managerState's word on the updater process (None:
  unknown). Onroad the updater doesn't run (it downloads parked only), so it isn't "not running" then."""
  base = hc.software_view(p, checked, waiting)
  if onroad:
    running = None
  version, branch, commit, date = hc.installed_parts(p)
  branch = branch or p.git_branch
  check = s.check if s is not None else {}
  failures = max(p.failed_count, s.failures if s is not None else 0)
  error = (s.error.get("text", "") if s is not None and s.error else "") or ""

  facts = [Fact("Version", version or "unknown"), Fact("Branch", branch or "unknown")]
  if p.target_branch and branch and p.target_branch != branch:
    facts.append(Fact("Next branch", p.target_branch, INFO))
  facts.append(Fact("Commit", ", ".join(x for x in (commit, date) if x) or "unknown"))
  if rel := relation(check):
    facts.append(rel)
  facts.append(Fact("Last check", checked))
  if s is not None and s.next_check and s.phase == st.IDLE and running:
    facts.append(Fact("Next check", "in " + fmt_duration(s.next_check - now) if s.next_check > now else "soon"))
  if failures:
    facts.append(Fact("Failures", f"{failures} in a row", BAD))
  if os_version:
    facts.append(Fact("AGNOS", os_version))
  if running is not None and not p.disabled:
    facts.append(Fact("Updater", "running" if running else "not running", GOOD if running else BAD))

  title, tone, detail = base.status, base.tone, ""
  action, text, enabled = base.action, base.action_text, base.action_enabled
  prog = None
  if base.action == hc.REVIEW:
    action, text = INSTALL, "Install"
    _, _, new_commit, new_date = hc.version_parts(p.new_description)
    detail = "Ready: " + (", ".join(x for x in (new_commit, new_date) if x) or p.new_description or "a new version")

  if p.disabled:
    detail = "Automatic updates are off (Disable Updates)"
  elif onroad and not (s is not None and s.phase in st.WORK_PHASES):
    detail = "Updates download only while the car is off"
  elif running is False:
    title, tone, action, text, enabled = "Updater not running", BAD, NO_ACTION, "", False
    detail = "The manager starts it again; Restart Updater if it stays down"
  elif s is not None and s.phase in st.WORK_PHASES and running is not False:
    prog = progress(s)
    title, tone = PHASE_LABELS.get(s.phase, s.phase.capitalize()), WORK
    detail = f"for {fmt_duration(now - s.phase_since)}" if s.phase_since >= st.VALID_TIME else ""
    if s.phase == st.AGNOS and s.agnos.get("to"):
      detail = f"AGNOS {s.agnos.get('from', '')} to {s.agnos['to']}"
    action, enabled = NO_ACTION, False
    text = title + (f" {s.percent:.0f}%" if s.percent is not None and s.phase != st.AGNOS else "...")
  elif base.action == hc.REVIEW:
    pass
  elif failures:
    title, tone = "Check failed", BAD
    detail = (s.error.get("reason") if s is not None and s.error else "") or _first_line(error) or "The last attempt failed"
    action, text, enabled = hc.CHECK, "Waiting..." if waiting else "Check again", not waiting
  elif check.get("result") == st.KEPT_LOCAL and not p.fetch_available:
    title, tone = "Local build", INFO
    detail = "Newer than origin: the updater keeps it"
  elif check.get("result") == st.DIVERGED and p.fetch_available:
    detail = "Installing it replaces this build's local commits"
  elif base.status == "Up to date":
    detail = f"{branch} {commit}".strip()

  # with an update to download or install, origin can still be checked again (updated takes SIGUSR1 at any time; a
  # check never fetches). Onroad the updater doesn't run, so nothing would answer.
  offer_check = action in (hc.DOWNLOAD, INSTALL)
  return PanelView(title, tone, detail, prog, action, text, enabled and not onroad, tuple(facts), history_rows(events, now), error,
                   notes, running, ("Waiting..." if waiting else CHECK_TEXT) if offer_check else "",
                   offer_check and not waiting and not onroad)


def card_view(v: PanelView, checked: str) -> tuple[hc.SoftwareView, Progress | None]:
  """The home card's three rows and its button, from the panel's view: Branch and Installed, then the step's progress,
  the failure's reason, how this build stands against origin, or when it last checked."""
  facts = {f.label: f for f in v.facts}
  installed = ", ".join(x.value for x in (facts.get("Version"), facts.get("Commit")) if x and x.value != "unknown")
  branch = facts["Branch"]
  if nxt := facts.get("Next branch"):
    branch = Fact("Branch", f"{nxt.value} on next update", INFO)
  rows = [branch, Fact("Installed", installed or "unknown")]
  if v.progress is not None:
    rows.append(Fact("Step", v.progress.text or v.title, WORK))
  elif v.tone == BAD and v.detail:
    rows.append(Fact("Reason", v.detail, BAD))
  elif v.title == "Local build" and (origin := facts.get("Origin")):
    rows.append(replace(origin, label="Origin"))
  elif v.action == INSTALL:
    rows.append(Fact("Ready", v.detail.removeprefix("Ready: "), INFO))
  else:
    rows.append(Fact("Checked", checked))
  action = hc.REVIEW if v.action == INSTALL else v.action
  text = "Review and install" if v.action == INSTALL else v.action_text
  return hc.SoftwareView(v.title, v.tone, tuple(rows), action, text, v.action_enabled), v.progress
