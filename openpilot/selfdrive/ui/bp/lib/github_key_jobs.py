"""The GitHub SSH key's state and jobs for the comma 3X and comma four UIs: the utilities pages' back up, restore, keep
and test, and the backup offered before an install that flashes AGNOS (which erases the key:
bluepilot/system/github_key.py).

The state is a few small file reads, cached for REFRESH_S. Jobs run one at a time on a thread; the page reads
`running`, `message` and `tone`. The backup before an install runs in place: it copies three small files.
"""
import datetime
import subprocess
import threading
import time
from collections.abc import Callable

from openpilot.bluepilot.system import github_key as gk
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import update_notes as un
from openpilot.selfdrive.ui.bp.lib.updater_reader import os_version
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import DialogResult
from openpilot.selfdrive.ui.bp.widgets.confirm_dialog_bp import ConfirmDialogBP

REFRESH_S = 2.0
BACKUP, RESTORE, KEEP, TEST = "backup", "restore", "keep", "test"
ERRORS = (OSError, subprocess.SubprocessError)


def short_date(stamp: str) -> str:
  """The backup's "2026-11-22 01:34:10" as "Nov 22 01:34"; anything else as it is."""
  try:
    return datetime.datetime.strptime(stamp, "%Y-%m-%d %H:%M:%S").strftime("%b %d %H:%M")
  except ValueError:
    return stamp


def short_error(error: BaseException) -> str:
  if isinstance(error, subprocess.CalledProcessError):
    detail = (error.stderr or error.stdout or "").strip().splitlines()
    return detail[-1] if detail else tr("{} exited with {}").format(error.cmd[0] if error.cmd else "a command", error.returncode)
  return str(error) or type(error).__name__


class KeyJobs:
  def __init__(self, paths: gk.Paths = gk.PATHS):
    self.paths = paths
    self.running = ""
    self.last = ""        # the last job that finished, for the result's words
    self.message = ""
    self.tone = hc.IDLE
    self._state = gk.KeyState()
    self._read_at = 0.0
    self._lock = threading.Lock()

  def state(self, force: bool = False) -> gk.KeyState:
    if force or time.monotonic() - self._read_at > REFRESH_S:
      self._state, self._read_at = gk.read_state(self.paths), time.monotonic()
    return self._state

  def start(self, job: str) -> bool:
    with self._lock:
      if self.running:
        return False
      self.running, self.message, self.tone = job, "", hc.WORK
    threading.Thread(target=self._run, args=(job,), daemon=True).start()
    return True

  def _run(self, job: str) -> None:
    try:
      message, tone = self._do(job)
    except ERRORS as error:
      cloudlog.exception(f"github key {job} failed")
      message, tone = {BACKUP: tr("Backup failed: {}"), RESTORE: tr("Restore failed: {}"), KEEP: tr("Keep failed: {}"),
                       TEST: tr("Test failed: {}")}[job].format(short_error(error)), hc.BAD
    with self._lock:
      self.message, self.tone, self.running, self.last = message, tone, "", job
      self._read_at = 0.0

  def _do(self, job: str) -> tuple[str, str]:
    if job == BACKUP:
      gk.backup(self.paths)
      return tr("Backed up to {}.").format(self.paths.backup), hc.GOOD
    if job == KEEP:
      gk.keep(self.paths)
      return tr("The key is kept after a reboot."), hc.GOOD
    if job == RESTORE:
      gk.restore(self.paths)
      if gk.check_github():
        return tr("Restored. GitHub accepted the key."), hc.GOOD
      return tr("Restored, but GitHub did not accept the key (or could not be reached)."), hc.WORK
    if gk.check_github():
      return tr("GitHub accepted the key."), hc.GOOD
    return tr("GitHub did not accept the key, or could not be reached."), hc.BAD


github_key_jobs = KeyJobs()


def pending_agnos(root: str = un.FINALIZED) -> str:
  """The AGNOS version the downloaded update flashes, or "" when it keeps the running one (or either is unknown)."""
  running, new = os_version(), un.read_agnos_version(root)
  return new if running and new and new != running else ""


def backup_due(jobs: KeyJobs | None = None) -> str:
  """The AGNOS version the downloaded update flashes when the GitHub key's backup is missing or out of date: the
  install should offer the backup first. "" when it needn't (no AGNOS flash, no key, or a current backup)."""
  agnos = pending_agnos()
  return agnos if agnos and (jobs or github_key_jobs).state(force=True).needs_backup else ""


def backup_then_reboot(reboot: Callable[[], None], jobs: KeyJobs | None = None) -> str:
  """Back the key up, then reboot. Returns "" once it reboots, or why the backup failed (and nothing rebooted)."""
  try:
    gk.backup((jobs or github_key_jobs).paths)
  except ERRORS as error:
    cloudlog.exception("github key backup before the AGNOS update failed")
    return short_error(error)
  reboot()
  return ""


def install_update(reboot: Callable[[], None], question: str | None, jobs: KeyJobs | None = None) -> None:
  """The comma 3X's install: reboot to install the downloaded update. When it flashes AGNOS and the GitHub key's backup
  is missing or out of date, ask to back the key up first; otherwise ask `question` (None: reboot without asking, as
  the home's button)."""
  agnos = backup_due(jobs)
  if not agnos:
    if question is None:
      reboot()
    else:
      gui_app.push_widget(ConfirmDialogBP(question, tr("Reboot"),
                                        callback=lambda result: reboot() if result == DialogResult.CONFIRM else None))
    return

  def confirm(result: DialogResult) -> None:
    if result != DialogResult.CONFIRM:
      return
    error = backup_then_reboot(reboot, jobs)
    if error:
      gui_app.push_widget(ConfirmDialogBP(tr("The GitHub SSH key could not be backed up, so the update was not installed: {}")
                                        .format(error), tr("OK"), cancel_text=""))

  question = tr("This update flashes AGNOS {}, which erases the GitHub SSH key. Back it up to /data and reboot?").format(agnos)
  gui_app.push_widget(ConfirmDialogBP(question, tr("Back Up and Reboot"), callback=confirm))
