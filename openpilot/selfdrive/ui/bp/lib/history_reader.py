"""BluePilot: Software History's state for the comma's own pages (layouts/settings/history_dialog.py on the comma 3X,
mici/layouts/settings/history_mici.py on the comma four).

git takes a moment, so the listing and a plan are read on a worker thread: the page draws the last result and asks
again every few seconds while it's open, every second while a job runs. Older pages are kept as they load, until the
newest commit or the count changes. Words for the job's phases, the marks and the plan are here so both pages agree.
"""
import threading
import time
from datetime import datetime

from openpilot.bluepilot.system import software_history as sh
from openpilot.system.ui.lib.multilang import tr

READ_S = 4.0
RUNNING_READ_S = 1.0
PAGE = sh.MAX_PAGE

PHASES = {
  sh.FETCHING: "Fetching", sh.SUBMODULES: "Fetching submodules", sh.CHECKING_OUT: "Checking out",
  sh.REBOOTING: "Restarting", sh.BUILDING: "Building", sh.DONE: "Done", sh.FAILED: "Failed",
}
ACTIONS = {sh.REFRESH: "Checking origin", sh.CHECKOUT: "Checkout", sh.RETURN: "Return to latest"}
PANDA = {"reflash": "The panda firmware will be reflashed", "unchanged": "Panda firmware unchanged",
         "unknown": "Can't tell yet whether the panda firmware changes"}


def short(commit: str) -> str:
  return (commit or "")[:7]


def when(ts: float | int | None, fmt: str = "%b %d %H:%M") -> str:
  return datetime.fromtimestamp(ts).strftime(fmt) if ts else ""


def day(ts: float | int | None) -> str:
  return when(ts, "%A, %b %d")


def running(job: dict | None) -> bool:
  return bool(job) and job["state"] == sh.RUNNING


def job_line(job: dict | None) -> tuple[str, str]:
  """(text, "work" | "good" | "bad" | "") for the last or running job; "" text when there is none worth showing."""
  if not job:
    return "", ""
  action, phase = tr(ACTIONS.get(job["action"], job["action"])), tr(PHASES.get(job["phase"], job["phase"]))
  if job["state"] == sh.RUNNING:
    return f"{action}: {phase}" + (f". {job['step']}" if job.get("step") else ""), "work"
  if job["state"] == sh.FAILED:
    return f"{action} {tr('failed')}: {job.get('error') or tr('unknown error')}", "bad"
  if job["action"] == sh.REFRESH:
    return job.get("step") or tr("Origin checked"), "good"
  return job.get("step") or tr("Done"), "good"


def status_line(data: dict | None) -> tuple[str, str]:
  """(text, tone) for what the comma runs."""
  if not data:
    return tr("Reading the history..."), ""
  rb, run = data.get("rollback"), data["running"]["commit"]
  if rb:
    state = tr("has started") if rb["confirmed"] else tr("waiting for its first start")
    return tr("Earlier commit {} ({}). Updates are off until you return.").format(short(rb["target"]), state), "work"
  if data["running"]["detached"]:
    return tr("{} isn't on a branch.").format(short(run)), "work"
  if data["tip"] and run != data["tip"]:
    return tr("{} on {}, origin has newer commits.").format(short(run), data["branch"]), ""
  return tr("{} on {}.").format(short(run), data["branch"]), ""


def marks(commit: dict) -> list[tuple[str, str]]:
  """(label, tone) badges for a commit row."""
  out = []
  if commit.get("running"):
    out.append((tr("Running"), "good"))
  if commit.get("previous"):
    out.append((tr("Before History"), "info"))
  if commit.get("merge"):
    out.append((tr("Merge"), ""))
  out += [(path.removesuffix("_repo"), "work") for path in commit.get("submodules", [])]
  return out


def plan_lines(plan: dict) -> list[tuple[str, str]]:
  """(text, tone) lines for a confirmation, most important first."""
  to, frm = plan["to"], plan["from"]
  direction = {"older": tr("{} commits older"), "newer": tr("{} commits newer")}.get(plan["direction"], tr("{} commits apart"))
  lines = [(tr("{} from {}: {}").format(short(to["commit"]), when(to["date"]), to["subject"]), ""),
           (tr("Now {} from {}, {}").format(short(frm["commit"]), when(frm["date"]), direction.format(plan["commits"])), ""),
           (tr(PANDA[plan["panda"]]) + (f" ({plan['pandaReason']})" if plan.get("pandaReason") else ""),
            "bad" if plan["panda"] == "reflash" else "")]
  for sub in plan["submodules"]:
    lines.append((tr("{} moves {} to {}").format(sub["path"], short(sub["from"]) or "-", short(sub["to"]) or "-"), "work"))
  if plan.get("fetch"):
    lines.append((tr("Downloads what it needs first"), ""))
  lines += [(note, "") for note in plan.get("notes", [])]
  return lines


class HistoryReader:
  def __init__(self, base=None, device=None):
    self._base, self._device = base, device
    self._lock = threading.Lock()
    self.data: dict | None = None
    self.commits: list[dict] = []
    self.error = ""
    self._want = PAGE
    self._reading = False
    self._read_at = 0.0

  def force(self) -> None:
    self._read_at = 0.0

  def more(self) -> None:
    """The next page of older commits."""
    if self.data and len(self.commits) < self.data["total"]:
      self._want = len(self.commits) + PAGE
      self.force()

  def poll(self) -> None:
    with self._lock:
      due = not self._reading and time.monotonic() - self._read_at > (RUNNING_READ_S if running((self.data or {}).get("job"))
                                                                     else READ_S)
      if due:
        self._reading, self._read_at = True, time.monotonic()
    if due:
      threading.Thread(target=self._read, args=(self._want,), daemon=True).start()

  def _read(self, want: int) -> None:
    try:
      first = sh.snapshot(self._base, self._device, 0, PAGE)
      commits = list(first["commits"])
      while len(commits) < min(want, first["total"]):
        page = sh.snapshot(self._base, self._device, len(commits), PAGE)["commits"]
        if not page:
          break
        commits += page
      error = ""
    except Exception as e:  # a broken checkout still shows the page
      first, commits, error = None, [], str(e)
    with self._lock:
      if first is not None:
        self.data, self.commits = first, commits
      self.error, self._reading = error, False


class PlanReader:
  """A checkout's (or a return's) plan, read once on a worker thread: None while reading, then the plan or the reason."""

  def __init__(self, target: str, base=None, device=None):
    self.target = target
    self.plan: dict | None = None
    self.error = ""
    self.done = False
    threading.Thread(target=self._read, args=(base, device), daemon=True).start()

  def _read(self, base, device) -> None:
    try:
      plan = sh.return_plan(base, device) if self.target == sh.RETURN else sh.plan(self.target, base, device)
      self.plan = plan
    except Exception as e:
      self.error = str(e) or type(e).__name__
    self.done = True


def start(action: str, target: str = "") -> str:
  """Starts a job; the reason it couldn't, in a few words."""
  try:
    sh.start(action, target)
  except PermissionError:
    return tr("A repair, submodule sync or History job is running.")
  except (OSError, ValueError) as e:
    return str(e) or tr("Couldn't start")
  return ""
