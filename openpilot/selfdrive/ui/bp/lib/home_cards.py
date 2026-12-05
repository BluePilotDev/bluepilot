"""Model the Software card from the updater params and installed version."""
import datetime
import functools
import os
from dataclasses import dataclass

GOOD = "good"
INFO = "info"
WORK = "work"
BAD = "bad"
IDLE = "idle"

# the Software card's action
CHECK = "check"        # SIGUSR1 to updated: look for an update
DOWNLOAD = "download"  # SIGHUP to updated: fetch the one it found
REVIEW = "review"      # the home's update view: release notes and Reboot and Update
NO_ACTION = ""

UPDATER_STATES = {
  "checking...": "Checking",
  "downloading...": "Downloading",
  "finalizing update...": "Finalizing",
}


@dataclass(frozen=True)
class Fact:
  label: str
  value: str
  tone: str = IDLE


@dataclass(frozen=True)
class SoftwareView:
  status: str       # the pill
  tone: str
  facts: tuple[Fact, ...]
  action: str       # CHECK, DOWNLOAD, REVIEW or NO_ACTION
  action_text: str
  action_enabled: bool


@dataclass(frozen=True)
class UpdaterParams:
  """The params the card reads, once a second."""
  current_description: str = ""
  target_branch: str = ""
  git_branch: str = ""
  updater_state: str = "idle"
  failed_count: int = 0
  fetch_available: bool = False
  update_available: bool = False
  new_description: str = ""
  last_update: datetime.datetime | None = None
  disabled: bool = False
  git_commit: str = ""       # the manager's, set at each start: the fallback while updated hasn't described the install
  git_commit_date: str = ""
  bp_version: str = ""       # BPVERSION: the installed BluePilot version (updated's description has sunnypilot's)


@functools.cache
def bp_version() -> str:
  """BPVERSION at the repo root, as the home header shows it; "" if unreadable."""
  try:
    with open(os.path.join(os.path.dirname(__file__), *[".."] * 5, "BPVERSION")) as f:
      return f.read().strip()
  except OSError:
    return ""


def version_parts(description: str) -> tuple[str, str, str, str]:
  """"8.0 / bp-8.0-tony-dev / bc11453 / Dec 05" -> its four parts, "" for the ones it lacks."""
  parts = [p.strip() for p in (description or "").split(" / ")]
  parts += [""] * (4 - len(parts))
  return parts[0], parts[1], parts[2], parts[3]


def commit_date(git_commit_date: str) -> str:
  """GitCommitDate ("'1796492062 2026-12-05 12:34:22 -0500'") as the description's date: "Dec 05"; "" if unreadable."""
  for token in (git_commit_date or "").strip("'\" ").split():
    try:
      return datetime.datetime.strptime(token, "%Y-%m-%d").strftime("%b %d")
    except ValueError:
      continue
  return ""


def installed_parts(p: "UpdaterParams") -> tuple[str, str, str, str]:
  """(version, branch, commit, date) of the install: updated's description, or while updated hasn't written one (it
  writes it at its start; one that can't run, as when an orphaned updated holds the overlay lock, never does) the
  manager's git params. The version is BluePilot's (BPVERSION) where it is known: the description's is the
  sunnypilot version underneath (sunnypilot/common/version.h)."""
  version, branch, commit, date = version_parts(p.current_description)
  if not p.current_description:
    branch, commit, date = p.git_branch, p.git_commit[:7], commit_date(p.git_commit_date)
  return p.bp_version or version, branch, commit, date


def software_view(p: UpdaterParams, checked: str, waiting: bool) -> SoftwareView:
  """`checked` is when it last checked, as words ("12 minutes ago"); `waiting` is a press updated hasn't answered."""
  version, branch, commit, date = installed_parts(p)
  branch = branch or p.git_branch
  installed = ", ".join(s for s in (version, commit, date) if s) or "unknown"
  if p.target_branch and branch and p.target_branch != branch:
    facts = [Fact("Branch", f"{p.target_branch} on next update", INFO)]
  else:
    facts = [Fact("Branch", branch or "unknown")]
  facts.append(Fact("Installed", installed))

  if p.disabled:
    return SoftwareView("Updates off", IDLE, tuple(facts), NO_ACTION, "", False)

  if p.updater_state and p.updater_state != "idle":
    label = UPDATER_STATES.get(p.updater_state, p.updater_state.rstrip(".").capitalize())
    facts.append(Fact("Checked", checked))
    return SoftwareView(label, WORK, tuple(facts), NO_ACTION, label + "...", False)

  if p.update_available:
    _, _, new_commit, new_date = version_parts(p.new_description)
    facts.append(Fact("Ready", ", ".join(s for s in (new_commit, new_date) if s) or p.new_description or "new version",
                      INFO))
    return SoftwareView("Update ready", INFO, tuple(facts), REVIEW, "Review and install", True)

  facts.append(Fact("Checked", checked))
  if p.failed_count > 0:
    return SoftwareView("Check failed", BAD, tuple(facts), CHECK, "Waiting..." if waiting else "Check again", not waiting)
  if p.fetch_available:
    return SoftwareView("Update available", INFO, tuple(facts), DOWNLOAD, "Waiting..." if waiting else "Download",
                        not waiting)
  # "Up to date" only after a check that found nothing for the branch it will update from: none yet (first boot
  # offline), or a branch picked since that updated hasn't looked at (a check of another branch always finds it)
  if p.last_update is None or (p.target_branch and branch and p.target_branch != branch):
    return SoftwareView("Not checked yet", IDLE, tuple(facts), CHECK, "Waiting..." if waiting else "Check for updates",
                        not waiting)
  return SoftwareView("Up to date", GOOD, tuple(facts), CHECK, "Waiting..." if waiting else "Check for updates",
                      not waiting)
