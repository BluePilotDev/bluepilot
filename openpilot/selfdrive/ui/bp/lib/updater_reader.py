"""
Reads what the comma 3X Software panel and the home's Software card show about the updater, at most once per PERIOD
(never per frame): the stock updater's params, BluePilot's updater status and history, the ready update's release
notes, and managerState's word on the updater process.
"""
import functools
import re
import time

from openpilot.bluepilot.system.updated import status as st
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import updater_view as uv

PERIOD = 1.0
PROCESS = "updated"
_TAG = re.compile(r"<[^>]+>")


def read_updater_params(params) -> hc.UpdaterParams:
  return hc.UpdaterParams(
    current_description=params.get("UpdaterCurrentDescription") or "",
    target_branch=params.get("UpdaterTargetBranch") or "",
    git_branch=params.get("GitBranch") or "",
    updater_state=params.get("UpdaterState") or "idle",
    failed_count=params.get("UpdateFailedCount") or 0,
    fetch_available=params.get_bool("UpdaterFetchAvailable"),
    update_available=params.get_bool("UpdateAvailable"),
    new_description=params.get("UpdaterNewDescription") or "",
    last_update=params.get("LastUpdateTime"),
    disabled=params.get_bool("DisableUpdates"),
    git_commit=params.get("GitCommit") or "",
    git_commit_date=params.get("GitCommitDate") or "",
    bp_version=hc.bp_version(),
  )


def updater_running(sm) -> bool | None:
  """managerState's updater: running or not; None before managerState has been received (or if it lists none)."""
  try:
    if not sm.recv_frame["managerState"]:
      return None
    for proc in sm["managerState"].processes:
      if proc.name == PROCESS:
        return bool(proc.running)
  except Exception:
    pass
  return None


def plain_notes(raw: bytes | str | None) -> str:
  """The release notes as updated stores them (markdown made HTML) as plain lines."""
  text = raw.decode("utf-8", "replace") if isinstance(raw, bytes) else (raw or "")
  text = re.sub(r"<\s*(br|/p|/li|/h\d)\s*/?>", "\n", text, flags=re.I)
  text = re.sub(r"<\s*li\s*>", "- ", text, flags=re.I)
  lines = [ln.strip() for ln in _TAG.sub("", text).splitlines()]
  return "\n".join(ln for ln in lines if ln)


@functools.cache
def os_version() -> str:
  try:
    from openpilot.common.hardware import HARDWARE
    return HARDWARE.get_os_version() or ""
  except Exception:
    return ""


class UpdaterReader:
  def __init__(self, params, period: float = PERIOD):
    self._params = params
    self._period = period
    self._at = -float("inf")
    self.params = hc.UpdaterParams()
    self.status: st.Status | None = None
    self.history: list[st.Event] = []
    self.notes = ""
    self.running: bool | None = None

  def due(self, now: float | None = None) -> bool:
    return (time.monotonic() if now is None else now) - self._at >= self._period

  def read(self, sm, now: float | None = None) -> None:
    self._at = time.monotonic() if now is None else now
    self.params = read_updater_params(self._params)
    self.status = st.read_status(self._params)
    self.history = st.read_history(self._params)
    self.notes = plain_notes(self._params.get("UpdaterNewReleaseNotes")) if self.params.update_available else ""
    self.running = updater_running(sm)

  def force(self) -> None:
    self._at = -float("inf")

  def view(self, waiting: bool, checked: str, onroad: bool = False, now: float | None = None) -> uv.PanelView:
    return uv.panel_view(self.params, self.status, self.history, self.running, waiting,
                         st.wall_time() if now is None else now, checked, self.notes, os_version(), onroad)
