"""BluePilot: the comma four's repair & tools page and its install guard, as the comma 3X's Repair & Utilities
(layouts/settings/utilities_dialog.py).

The page, opened from the Software panel: the repairs (repair_mici.py: restart updater, repair ownership, discard
update, sync submodules, rebuild, reset to origin), then a card with the GitHub SSH key's state in a few words (what
needs doing, or when it was backed up) or the last job's result, then back up key, restore key (keep key for a key only
in /home), test github and the Comma Utility download. A restore over a key already on the device asks with a slider.

The install guard: the Software panel's install now and the home's update alert reboot to install. When the update
flashes AGNOS and the key's backup is missing or out of date, they ask with a slider to back the key up first.
"""
import threading
from collections.abc import Callable

from openpilot.common.hardware import HARDWARE
from openpilot.selfdrive.ui.bp.lib import comma_utility as cu
from openpilot.selfdrive.ui.bp.lib import github_key_jobs as kj
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import software_cards as sc
from openpilot.selfdrive.ui.bp.lib import update_notes
from openpilot.selfdrive.ui.bp.mici.layouts.settings.repair_mici import RepairButtons
from openpilot.selfdrive.ui.mici.layouts.settings.software import InstallUpdateButton
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller

UPDATE_ICON = "icons_mici/settings/device/update.png"
REBOOT_ICON = "icons_mici/settings/device/reboot.png"
UPDATE_ALERT = "UpdateAvailable"

# the last job's result, by job and tone, in the comma four's short lower-case words (a card shows one short line)
RESULTS = {
  (kj.BACKUP, hc.GOOD): "backed up",
  (kj.BACKUP, hc.BAD): "backup failed",
  (kj.KEEP, hc.GOOD): "kept",
  (kj.KEEP, hc.BAD): "keep failed",
  (kj.RESTORE, hc.GOOD): "restored",
  (kj.RESTORE, hc.WORK): "restored, no github",
  (kj.RESTORE, hc.BAD): "restore failed",
  (kj.TEST, hc.GOOD): "github accepts it",
  (kj.TEST, hc.BAD): "github refused",
}
RUNNING = {kj.BACKUP: "backing up...", kj.RESTORE: "restoring...", kj.KEEP: "keeping...", kj.TEST: "testing..."}


def key_status(state) -> str:
  """The key card's one line: what needs doing, or when it was backed up."""
  if state.needs_restore:
    return tr("missing: restore it")
  if state.on_device and not state.kept:
    return tr("lost at reboot")
  if state.on_device and not state.backed_up:
    return tr("not backed up")
  if state.needs_backup:
    return tr("backup is old")
  if not state.on_device:
    return tr("none")
  day = kj.short_date(state.backup_date).rsplit(" ", 1)[0] if state.backup_date else ""  # "Nov 22", no time: one line
  return tr("backed up {}").format(day) if day else tr("backed up")


def install_guard(reboot: Callable[[], None]) -> bool:
  """Before an install: when it flashes AGNOS and the key's backup is due, push a slider that backs the key up and then
  reboots, and return True; False when the caller should go ahead as it would have."""
  agnos = kj.backup_due()
  if not agnos:
    return False

  def confirm():
    error = kj.backup_then_reboot(reboot)
    if error:
      gui_app.push_widget(BigDialog(tr("key backup failed"), tr("nothing was installed: {}").format(error)))

  gui_app.push_widget(BigConfirmationDialog(tr("agnos {}: back up key & install").format(agnos),
                                            gui_app.texture(REBOOT_ICON, 64, 70), confirm))
  return True


class InstallUpdateButtonBP(InstallUpdateButton):
  """Upstream's install now, with the key backup first when the update flashes AGNOS, and the new build's BluePilot
  version where upstream shows its sunnypilot one."""

  def _update_state(self):
    super()._update_state()
    description = ui_state.params.get("UpdaterNewDescription") or ""
    version = update_notes.new_bp_version(description) if ui_state.params.get_bool("UpdateAvailable") else ""
    _, branch, _, _ = hc.version_parts(description)
    if version and branch:
      value = f"{version} ({branch})"
      if self.get_value() != value:
        self.set_value(value)

  def _handle_mouse_release(self, mouse_pos: MousePos):
    def reboot():
      self.set_enabled(False)
      threading.Thread(target=lambda: ui_state.params.put_bool("DoReboot", True, block=True), daemon=True).start()

    if install_guard(reboot):
      BigButton._handle_mouse_release(self, mouse_pos)  # the press, without upstream's reboot
    else:
      super()._handle_mouse_release(mouse_pos)


def guard_update_alert(alerts) -> None:
  """The home's update alert (upstream's reboots on a tap) with the same backup first."""
  def install():
    if not install_guard(HARDWARE.reboot):
      HARDWARE.reboot()

  for item in alerts.alert_items:
    if item.alert_data.key == UPDATE_ALERT:
      item.set_click_callback(install)


class UtilitiesMici(NavScroller):
  def __init__(self, jobs: kj.KeyJobs | None = None):
    super().__init__()
    self._jobs = jobs or kj.github_key_jobs
    self._state = self._jobs.state()
    self._status = BigButton(tr("ssh key"), key_status(self._state))
    self._backup = BigButton(tr("back up key"), "", gui_app.texture(UPDATE_ICON, 64, 75))
    self._backup.set_click_callback(lambda: self._start(kj.BACKUP))
    self._backup.set_enabled(lambda: not self._jobs.running and self._state.on_device)
    self._restore = BigButton(tr("restore key"), "")
    self._restore.set_click_callback(self._restore_or_keep)
    self._restore.set_enabled(lambda: not self._jobs.running and ui_state.is_offroad() and
                              (self._keep_instead() or self._state.backed_up))
    self._test = BigButton(tr("test github"), "")
    self._test.set_click_callback(lambda: self._start(kj.TEST))
    self._test.set_enabled(lambda: not self._jobs.running and self._state.on_device)
    self._utility = BigButton(tr("comma utility"), "")
    self._utility.set_click_callback(cu.comma_utility.start)
    self._utility.set_enabled(cu.comma_utility.can_start)
    self._reader = sc.RepairReader()
    self._repairs = RepairButtons(self._reader)
    self._scroller.add_widgets([*self._repairs.buttons.values(), self._status, self._backup, self._restore, self._test,
                                self._utility])

  def _start(self, job: str) -> None:
    self._jobs.start(job)

  def _keep_instead(self) -> bool:
    return self._state.on_device and not self._state.kept

  def show_event(self):
    super().show_event()
    if not self._jobs.running:
      self._jobs.message = ""
    self._state = self._jobs.state(force=True)
    self._reader.force()

  def _restore_or_keep(self) -> None:
    if self._keep_instead():
      self._jobs.start(kj.KEEP)
    elif self._state.on_device:
      gui_app.push_widget(BigConfirmationDialog(tr("replace key with backup"), gui_app.texture(UPDATE_ICON, 64, 75),
                                                lambda: self._start(kj.RESTORE)))
    else:
      self._jobs.start(kj.RESTORE)

  def _set(self, button: BigButton, text: str | None = None, value: str | None = None) -> None:
    if text is not None and button.text != text:
      button.set_text(text)
    if value is not None and button.get_value() != value:
      button.set_value(value)

  def _update_state(self):
    super()._update_state()
    if self.is_visible:
      self._reader.poll(ui_state.is_offroad())
    self._repairs.update()
    self._state = state = self._jobs.state()
    jobs = self._jobs
    result = tr(RUNNING[jobs.running]) if jobs.running else tr(RESULTS.get((jobs.last, jobs.tone), "")) if jobs.message else ""
    self._set(self._status, value=result or key_status(state))
    self._set(self._backup, value=tr("backup is old") if state.needs_backup and state.backed_up else "")
    if self._keep_instead():
      self._set(self._restore, tr("keep key"), tr("keep after reboot"))
    else:
      self._set(self._restore, tr("restore key"), tr("key is missing") if state.needs_restore else "")
    self._set(self._utility, value={
      cu.DownloadState.READY: tr("download to /data"),
      cu.DownloadState.DOWNLOADING: tr("downloading..."),
      cu.DownloadState.SAVED: tr("saved to /data"),
      cu.DownloadState.FAILED: tr("failed, tap to retry"),
    }[cu.comma_utility.state])
