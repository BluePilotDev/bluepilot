"""BluePilot: the comma four's repairs, Submodules page and Reset to Origin page, as the comma 3X's
(layouts/settings/utilities_dialog.py, submodules_dialog.py, reset_dialog.py), on the same jobs
(bluepilot/system/software_repair.py, bluepilot/system/updated/submodules.py).

The comma four draws a row of big buttons, each a title over a one-line value, so every state here has a few short
lower-case words (a value that wraps shrinks the button's title). The repairs that remove something ask with a slider,
and reset with the red one, after a page that says what it removes and keeps.
"""
import subprocess
import time
from datetime import datetime
from collections.abc import Callable

from openpilot.bluepilot.system import software_repair as sr
from openpilot.bluepilot.system.updated import status as st
from openpilot.bluepilot.system.updated import submodules
from openpilot.selfdrive.ui.bp.layouts.settings import reset_dialog as rd
from openpilot.selfdrive.ui.bp.lib import software_cards as sc
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller

REBOOT_ICON = "icons_mici/settings/device/reboot.png"
UNINSTALL_ICON = "icons_mici/settings/device/uninstall.png"
RESTART, SYNC = "restart", "sync"
REPAIRS = (RESTART, sr.OWNERSHIP, sr.DISCARD, SYNC, sr.REBUILD, sr.RESET)
TITLES = {RESTART: "restart updater", sr.OWNERSHIP: "repair ownership", sr.DISCARD: "discard update",
          SYNC: "sync submodules", sr.REBUILD: "rebuild", sr.RESET: "reset to origin"}
IDLE = {sr.OWNERSHIP: "fixes root files", sr.REBUILD: "clears the build", sr.RESET: "keeps a backup"}
RUNNING = {sr.OWNERSHIP: "repairing...", sr.DISCARD: "removing...", sr.REBUILD: "clearing build...",
           sr.PREVIEW: "asking origin..."}
RESET_STEPS = {"Removing the downloaded update": "removing update...", "Repairing file ownership": "fixing files...",
               "Saving a backup": "saving backup...", "Resetting to origin": "resetting...",
               "Syncing submodules": "syncing...", "Rebooting": "rebooting..."}
DONE = {sr.DISCARD: "removed", sr.REBUILD: "rebooting...", sr.RESET: "rebooting..."}
FAILED = {sr.OWNERSHIP: "repair failed", sr.DISCARD: "discard failed", sr.REBUILD: "rebuild failed",
          sr.RESET: "reset failed", sr.PREVIEW: "origin unreachable"}


def short_job(job: dict | None, now: float) -> str | None:
  """The last repair in a few words: running, or finished within RECENT_S; None otherwise."""
  if not job:
    return None
  action = job["action"]
  if job["state"] == sr.RUNNING:
    return tr(RESET_STEPS.get(job.get("step", ""), "resetting...") if action == sr.RESET else RUNNING[action])
  if action == sr.PREVIEW or now - (job.get("finished") or 0) > sc.RECENT_S:
    return None
  if job["state"] == sr.FAILED:
    return tr(FAILED[action])
  if action == sr.OWNERSHIP:
    paths = job.get("result", {}).get("paths", 0)
    return tr("fixed {} files").format(paths) if paths else tr("nothing to repair")
  return tr(DONE[action])


def submodule_value(modules: list[dict] | None, sync: dict | None) -> str:
  if sync and sync.get("state") == submodules.RUNNING:
    return tr("syncing...")
  if modules is None:
    return tr("reading...")
  if not modules:
    return tr("none")
  differs = [m for m in modules if m["state"] != submodules.CURRENT]
  if sync and sync.get("state") == submodules.FAILED and differs:
    return tr("sync failed")
  if not differs:
    return tr("{} of {} current").format(len(modules), len(modules))
  if len(differs) == 1 and len(name := differs[0]["path"].rsplit("/", 1)[-1].removesuffix("_repo")) <= 8:
    return tr("{} differs").format(name)
  return tr("{} out of sync").format(len(differs))


def repair_values(data: sc.RepairData, offroad: bool, updates_disabled: bool, downloaded: bool,
                  now: float) -> dict[str, tuple[str, bool]]:
  """(value, enabled) for each repair button."""
  free = offroad and not data.busy
  differs = any(m["state"] != submodules.CURRENT for m in data.modules or [])
  values = {
    RESTART: (tr("updates are off") if updates_disabled else "", offroad and not updates_disabled),
    sr.OWNERSHIP: (tr("removes update") if downloaded else tr(IDLE[sr.OWNERSHIP]), free),
    sr.DISCARD: (tr("ready to install") if downloaded else tr("none downloaded"), free and downloaded),
    SYNC: (submodule_value(data.modules, data.sync_job), free and differs),
    sr.REBUILD: (tr("came prebuilt") if data.prebuilt else tr(IDLE[sr.REBUILD]), free and not data.prebuilt),
    sr.RESET: (tr(IDLE[sr.RESET]), free),
  }
  job = data.repair_job
  if (status := short_job(job, now)) is not None and job:
    action = sr.RESET if job["action"] == sr.PREVIEW else job["action"]
    values[action] = (status, values[action][1])
  return values


def summary(data: sc.RepairData, needs_restore: bool, now: float) -> str:
  """The Software panel's repair & tools value."""
  if needs_restore:
    return tr("restore ssh key")
  return short_job(data.repair_job, now) or tr("reset, rebuild, key")


def backup_when(branch: str) -> str:
  """bp-backup/2026-12-11-214000 as "dec 11 21:40": the branch's whole name doesn't fit a value's line."""
  try:
    return datetime.strptime(branch.removeprefix(sr.BACKUP_PREFIX), sr.BACKUP_DATE).strftime("%b %d %H:%M").lower()
  except ValueError:
    return branch.removeprefix(sr.BACKUP_PREFIX)


def when_parked(then: Callable[[], None]) -> None:
  """A slider's confirm: the job runs only if the car is still parked (the job checks again)."""
  if ui_state.is_offroad():
    then()


def start(job: str) -> str:
  """Starts a repair; the reason it couldn't, in a few words."""
  try:
    if job == SYNC:
      submodules.start("all")
    else:
      sr.start(job)
  except submodules.Busy:
    return tr("already running")
  except (OSError, ValueError):
    return tr(FAILED.get(job, "sync failed"))
  return ""


class RepairButtons:
  """The repair buttons for the utilities page, their values and what a tap does."""

  def __init__(self, reader: sc.RepairReader):
    self._reader = reader
    self._errors: dict[str, str] = {}
    self._values: dict[str, tuple[str, bool]] = {}
    self.buttons: dict[str, BigButton] = {}
    for job in REPAIRS:
      button = BigButton(tr(TITLES[job]), "")
      button.set_click_callback(lambda job=job: self._press(job))
      button.set_enabled(lambda job=job: self._values.get(job, ("", False))[1])
      self.buttons[job] = button

  def _confirm(self, title: str, then: Callable[[], None], red: bool = False) -> None:
    icon = gui_app.texture(UNINSTALL_ICON if red else REBOOT_ICON, 64, 64)
    gui_app.push_widget(BigConfirmationDialog(title, icon, lambda: when_parked(then), red=red))

  def _run(self, job: str) -> None:
    error = start(job)
    if error:
      self._errors[job] = error
    else:
      self._errors.pop(job, None)
    self._reader.force()

  def _press(self, job: str) -> None:
    if job == RESTART:
      subprocess.run(["pkill", "-TERM", "-f", sr.STOCK_TITLE], check=False)  # the manager starts it again
    elif job == sr.DISCARD:
      self._confirm(tr("discard update"), lambda: self._run(sr.DISCARD))
    elif job == sr.REBUILD:
      self._confirm(tr("rebuild & reboot"), lambda: self._run(sr.REBUILD))
    elif job == sr.RESET:
      gui_app.push_widget(ResetMici())
    else:
      self._run(job)

  def update(self) -> None:
    p = ui_state.params
    self._values = repair_values(self._reader.data, ui_state.is_offroad(), p.get_bool("DisableUpdates"),
                                 p.get_bool("UpdateAvailable"), st.wall_time())
    for job, button in self.buttons.items():
      value = self._errors.get(job) or self._values[job][0]
      if button.get_value() != value:
        button.set_value(value)


class SubmodulesMici(NavScroller):
  """sync all, then a button per submodule with its state; a tap on one out of sync syncs it."""

  def __init__(self):
    super().__init__()
    self._reader = sc.RepairReader()
    self._sync_all = BigButton(tr("sync all"), "")
    self._sync_all.set_click_callback(lambda: self._sync("all"))
    self._sync_all.set_enabled(lambda: self._can_sync() and self._differs() > 0)
    self._rows: dict[str, BigButton] = {}
    self._error = ""
    self._scroller.add_widget(self._sync_all)

  def show_event(self):
    super().show_event()
    self._error = ""
    self._reader.force()

  def _differs(self) -> int:
    return sum(m["state"] != submodules.CURRENT for m in self._reader.data.modules or [])

  def _can_sync(self) -> bool:
    data = self._reader.data
    return ui_state.is_offroad() and not data.busy

  def _sync(self, target: str) -> None:
    if not self._can_sync():
      return
    try:
      submodules.start(target)
      self._error = ""
    except (OSError, ValueError, PermissionError):
      self._error = tr("sync failed")
    self._reader.force()

  def _row(self, module: dict) -> BigButton:
    path = module["path"]
    button = BigButton(self.title(path), "")
    button.set_click_callback(lambda: self._sync(path))
    button.set_enabled(lambda: self._can_sync() and self._state(path) != submodules.CURRENT)
    return button

  def _state(self, path: str) -> str:
    return next((m["state"] for m in self._reader.data.modules or [] if m["path"] == path), submodules.CURRENT)

  @staticmethod
  def title(path: str) -> str:
    """opendbc_repo reads opendbc, neural_network_data neural network data: titles wrap between words."""
    return path.rsplit("/", 1)[-1].removesuffix("_repo").replace("_", " ")

  @staticmethod
  def value(module: dict) -> str:
    if module["state"] == submodules.CURRENT:
      return tr("at {}").format(module["pinned"][:7])
    if module["state"] == submodules.MISSING:
      return tr("not downloaded")
    return tr("local changes") if module["dirty"] else tr("out of sync")

  def _update_state(self):
    super()._update_state()
    if self.is_visible:
      self._reader.poll(ui_state.is_offroad())
    data = self._reader.data
    modules = data.modules or []
    if [m["path"] for m in modules] != list(self._rows):
      self._rows = {m["path"]: self._row(m) for m in modules}
      self._scroller._items.clear()
      self._scroller.add_widgets([self._sync_all, *self._rows.values()])
    value = self._error or submodule_value(data.modules, data.sync_job)
    if self._sync_all.get_value() != value:
      self._sync_all.set_value(value)
    for module in modules:
      row, value = self._rows[module["path"]], self.value(module)
      if row.get_value() != value:
        row.set_value(value)


class ResetMici(NavScroller):
  """Asks origin first (a preview job), then a button per thing the reset removes and keeps, then slide to reset with
  the red slider. The reset goes to the commit the preview found, and reboots when it's done."""

  def __init__(self):
    super().__init__()
    self._job: dict | None = None
    self._requested_at = 0.0
    self._resetting = False
    self._error = ""
    self._shown: tuple = ()
    self._read_at = 0.0
    self._status = BigButton(tr("reset to origin"), "")
    self._confirm = BigButton(tr("slide to reset"), "", gui_app.texture(UNINSTALL_ICON, 64, 64))
    self._confirm.set_click_callback(self._slide)
    self._confirm.set_enabled(lambda: self.phase == rd.READY and ui_state.is_offroad())
    self._retry = BigButton(tr("try again"), "")
    self._retry.set_click_callback(self._ask)

  def show_event(self):
    super().show_event()
    self._resetting = False
    if not self._follow(sr.job()):
      self._ask()

  def _follow(self, job: dict | None) -> bool:
    """Shows a preview or reset that's already running (the page was left and opened again) instead of asking."""
    if not job or job["state"] != sr.RUNNING or job["action"] not in (sr.PREVIEW, sr.RESET):
      return False
    self._requested_at, self._job, self._read_at = job.get("started") or 0.0, job, 0.0
    self._resetting, self._error = job["action"] == sr.RESET, ""
    return True

  def _ask(self) -> None:
    self._requested_at, self._job, self._resetting, self._read_at = st.wall_time(), None, False, 0.0
    self._error = start(sr.PREVIEW)

  @property
  def phase(self) -> str:
    return rd.phase(self._job, self._requested_at, self._resetting)

  def _slide(self) -> None:
    target = (self._job or {}).get("result", {}).get("target", "")

    def reset():
      try:
        sr.start(sr.RESET, target)
        self._requested_at, self._resetting, self._error = st.wall_time(), True, ""
      except (OSError, ValueError, PermissionError):
        self._error = tr("reset failed")
    gui_app.push_widget(BigConfirmationDialog(tr("reset & reboot"), gui_app.texture(UNINSTALL_ICON, 64, 64),
                                              lambda: when_parked(reset), red=True))

  def rows(self) -> list[BigButton]:
    """The buttons after the status, for the phase."""
    result = (self._job or {}).get("result", {})
    phase = self.phase
    reason = (self._job or {}).get("error") or tr("unknown error")
    if self._error or phase in (rd.PREVIEW_FAILED, rd.BUSY):
      return [self._reason(self._error or reason), self._retry]
    if phase == rd.FAILED:
      rows = [self._reason(reason)]
      if result.get("backup"):
        rows.append(BigButton(tr("backup branch"), backup_when(result["backup"])))
      return rows
    if phase != rd.READY:
      return []
    rows = []
    if result.get("ahead"):
      rows.append(BigButton(tr("local commits"), tr("{} removed").format(result["ahead"])))
    if result.get("changed"):
      rows.append(BigButton(tr("changed files"), tr("{} removed").format(result["changed"])))
    if result.get("submodules"):
      rows.append(BigButton(tr("submodule work"), tr("{} backed up").format(result["submodules"])))
    if result.get("staged"):
      rows.append(BigButton(tr("downloaded update"), tr("removed")))
    if not rows:
      rows.append(BigButton(tr("nothing to remove"), tr("matches origin")))
    rows += [BigButton(tr("kept"), tr("settings, ssh key")), BigButton(tr("removed work"), tr("saved to a branch")),
             self._confirm]
    return rows

  @staticmethod
  def _reason(text: str) -> BigButton:
    """A failure's reason as the title, which scrolls when it's long (a value would wrap past two lines)."""
    return BigButton(text, tr("why it failed"), scroll=True)

  def status(self) -> str:
    result = (self._job or {}).get("result", {})
    phase = self.phase
    if self._error:
      return self._error
    if phase == rd.READY:
      return tr("origin {}").format(result.get("target", "")[:7])
    if phase == rd.REBOOTING:
      return tr("rebooting...")
    if phase == rd.RESETTING:
      return short_job(self._job, st.wall_time()) or tr("resetting...")
    return {rd.ASKING: tr("asking origin..."), rd.BUSY: tr("already running"), rd.PREVIEW_FAILED: tr("origin unreachable"),
            rd.FAILED: tr("reset failed")}.get(phase, "")

  def _update_state(self):
    super()._update_state()
    if not self.is_visible:
      return
    if time.monotonic() - self._read_at > rd.READ_S:
      self._read_at = time.monotonic()
      self._job = sr.job()
    shown = (self.phase, self._error, tuple(sorted((self._job or {}).get("result", {}).items())))
    if shown != self._shown:
      self._shown = shown
      self._scroller._items.clear()
      self._scroller.add_widgets([self._status, *self.rows()])
    value = self.status()
    if self._status.get_value() != value:
      self._status.set_value(value)
