"""Full-screen Repair & Utilities page on the comma 3X, opened from the Software panel.

Left, the repairs (bluepilot/system/software_repair.py), each a row with what it does or how its last run went and a
button: restart the updater, repair file ownership, discard a downloaded update, sync the submodules, rebuild on the
next start, and reset to origin (red, behind its own page with a hold to confirm, reset_dialog.py). They run while
parked, one at a time; the ones that remove something ask first.

Right, the GitHub SSH key a device needs to install from a private repository: whether it is on the device, kept
after a reboot and backed up in /data, with Back Up, Restore (or Keep Key, for a key only in /home) and Test. The
button that fixes what the card shows is drawn in the accent color. Below it, the Comma Utility download.

The key's jobs run on a thread (lib/github_key_jobs.py); a restore over a key already on the device asks first.
"""
import os
import subprocess
from dataclasses import dataclass

import raylib_nb as rl

from openpilot.bluepilot.system import software_repair as sr
from openpilot.bluepilot.system.updated import status as st
from openpilot.bluepilot.system.updated import submodules
from openpilot.selfdrive.ui.bp.lib import comma_utility as cu
from openpilot.selfdrive.ui.bp.lib import github_key_jobs as kj
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import software_cards as sc
from openpilot.selfdrive.ui.bp.lib import software_icons as icons
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.lib.updater_draw import TONES
from openpilot.selfdrive.ui.bp.widgets.fullscreen_page import FullscreenPage
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import DialogResult
from openpilot.selfdrive.ui.bp.widgets.confirm_dialog_bp import ConfirmDialogBP

CARD = rl.Color(21, 21, 21, 255)
DIVIDER = rl.Color(44, 44, 44, 255)
DIM = rl.Color(150, 150, 150, 255)
MUTED = rl.Color(200, 200, 200, 255)
BUTTON = rl.Color(255, 255, 255, 18)
BUTTON_DOWN = rl.Color(255, 255, 255, 40)
BUTTON_LINE = rl.Color(255, 255, 255, 40)
PAD = 40
GAP = 25
RADIUS = 28
REPAIR_SHARE = 0.58    # the repairs' share of the width
TITLE_SIZE = 48
LABEL_SIZE = 38
VALUE_SIZE = 40
TEXT_SIZE = 38
ROW_H = 72             # the key card's lines
BUTTON_H = 96
BUTTON_SIZE = 40
REPAIR_BUTTON_W = 250
REPAIR_ICON = 72
UTILITY_H = 296
STOCK_TITLE = "openpilot.system.updated.updated"
UTILITY_COMMAND = "bash " + cu.DESTINATION

BACKUP, RESTORE, KEEP, TEST, DOWNLOAD = kj.BACKUP, kj.RESTORE, kj.KEEP, kj.TEST, "download"
RESTART, OWNERSHIP, DISCARD, SYNC, REBUILD, RESET = "restart", sr.OWNERSHIP, sr.DISCARD, "sync", sr.REBUILD, sr.RESET


@dataclass(frozen=True)
class Repair:
  job: str
  icon: str
  title: str
  detail: str
  tone: str
  button: str
  enabled: bool
  danger: bool = False


def repair_rows(data: sc.RepairData, offroad: bool, updates_disabled: bool, downloaded: bool, now: float,
                errors: dict[str, str] | None = None) -> list[Repair]:
  """The repairs, each with what it does, or its last run when that was one of them."""
  errors = errors or {}
  free = offroad and not data.busy
  differs = sum(m["state"] != submodules.CURRENT for m in data.modules or [])
  rows = [
    Repair(RESTART, icons.RESTART, tr("Restart updater"),
           tr("Updates are off") if updates_disabled else tr("A download in progress starts over"),
           hc.IDLE, tr("Restart"), offroad and not updates_disabled),
    Repair(OWNERSHIP, icons.OWNERSHIP, tr("Repair file ownership"),
           tr("Gives root's files back to comma; removes the downloaded update") if downloaded
           else tr("Gives root's files back to comma"),
           hc.IDLE, tr("Repair"), free),
    Repair(DISCARD, icons.DISCARD, tr("Discard downloaded update"),
           tr("Removes the update waiting to install") if downloaded else tr("No update downloaded"),
           hc.IDLE, tr("Discard"), free and downloaded),
    Repair(SYNC, icons.SUBMODULES, tr("Sync submodules"),
           tr("{} differ from their pins").format(differs) if differs > 1 else
           tr("1 differs from its pin") if differs else tr("All at their pinned commits"),
           hc.WORK if differs else hc.IDLE, tr("Sync All"), free and differs > 0),
    Repair(REBUILD, icons.REBUILD, tr("Rebuild on next start"),
           tr("This build came prebuilt") if data.prebuilt else tr("Clears the build, then reboots"),
           hc.IDLE, tr("Rebuild"), free and not data.prebuilt),
    Repair(RESET, icons.RESET, tr("Reset to origin"), tr("Local work goes to a backup branch"),
           hc.IDLE, tr("Reset"), free, danger=True),
  ]
  status = sc.repair_status(data.repair_job, now)
  job = data.repair_job
  if status is not None and job:
    action = RESET if job["action"] in (sr.PREVIEW, sr.RESET) else job["action"]
    rows = [Repair(r.job, r.icon, r.title, status[0], status[1], r.button, r.enabled, r.danger) if r.job == action else r
            for r in rows]
  sync = data.sync_job
  if sync and sync["target"] == "all":
    if sync["state"] == submodules.RUNNING:
      rows[3] = Repair(SYNC, rows[3].icon, rows[3].title, tr("Syncing..."), hc.WORK, rows[3].button, False)
    elif sync["state"] == submodules.FAILED and differs:
      rows[3] = Repair(SYNC, rows[3].icon, rows[3].title, tr("Failed: {}").format(sync.get("error") or ""), hc.BAD,
                       rows[3].button, rows[3].enabled)
  for i, r in enumerate(rows):
    if r.job in errors:
      rows[i] = Repair(r.job, r.icon, r.title, errors[r.job], hc.BAD, r.button, r.enabled, r.danger)
  return rows


def _text(text: str, x: float, y: float, size: int, color: rl.Color, weight: FontWeight = FontWeight.MEDIUM) -> None:
  rl.draw_text_ex(gui_app.font(weight), text, rl.Vector2(x, y), size, 0, color)


def _roundness(rect: rl.Rectangle, radius: float) -> float:
  return min(1.0, 2 * radius / max(min(rect.width, rect.height), 1))


def key_rows(state) -> list[tuple[str, str, str]]:
  """(label, value, tone) for the key card."""
  date = kj.short_date(state.backup_date)
  if state.on_device:
    device = (tr("Present"), hc.GOOD)
    kept = (tr("Kept"), hc.GOOD) if state.kept else (tr("Lost at reboot"), hc.WORK)
  else:
    device = (tr("Missing"), hc.BAD if state.backed_up else hc.IDLE)
    kept = ("-", hc.IDLE)
  if not state.backed_up:
    backup = (tr("None"), hc.BAD if state.on_device else hc.IDLE)
  elif state.backup_current:
    backup = (tr("Current, {}").format(date) if date else tr("Current"), hc.GOOD)
  elif state.on_device:
    backup = (tr("A different key, {}").format(date) if date else tr("A different key"), hc.WORK)
  else:
    backup = (tr("Saved {}").format(date) if date else tr("Saved"), hc.GOOD)
  return [(tr("On this device"), *device), (tr("After a reboot"), *kept), (tr("Backup in /data"), *backup)]


def key_buttons(state, running: str, offroad: bool) -> list[tuple[str, str, bool, bool]]:
  """(job, label, enabled, primary): Back Up, then Keep Key for a key only in /home or else Restore, then Test."""
  idle = not running
  second = (KEEP, tr("Keep Key"), idle and offroad, True) if state.on_device and not state.kept else \
           (RESTORE, tr("Restore"), idle and offroad and state.backed_up, state.needs_restore)
  return [(BACKUP, tr("Back Up"), idle and state.on_device, state.needs_backup and state.kept), second,
          (TEST, tr("Test"), idle and state.on_device, False)]


def utility_button() -> tuple[str, bool]:
  return {
    cu.DownloadState.READY: tr("Download"),
    cu.DownloadState.DOWNLOADING: tr("Downloading..."),
    cu.DownloadState.SAVED: tr("Download Again"),
    cu.DownloadState.FAILED: tr("Retry"),
  }[cu.comma_utility.state], cu.comma_utility.can_start()


class UtilitiesDialog(FullscreenPage):
  def __init__(self, jobs: kj.KeyJobs = kj.github_key_jobs):
    super().__init__(tr("Repair & Utilities"))
    self._jobs = jobs
    self._state = jobs.state()
    self._utility_saved = False
    self._repairs = sc.RepairReader()
    self._errors: dict[str, str] = {}
    self._targets: list[tuple[rl.Rectangle, str]] = []

  def show_event(self):
    super().show_event()
    if not self._jobs.running:
      self._jobs.message = ""
    self._state = self._jobs.state(force=True)
    self._errors = {}
    self._repairs.force()

  def _update_state(self):
    super()._update_state()
    self._state = self._jobs.state()
    self._utility_saved = os.path.isfile(cu.DESTINATION)
    if self.is_visible:
      self._repairs.poll(ui_state.is_offroad())

  def _rows(self) -> list[Repair]:
    p = ui_state.params
    return repair_rows(self._repairs.data, ui_state.is_offroad(), p.get_bool("DisableUpdates"),
                       p.get_bool("UpdateAvailable"), st.wall_time(), self._errors)

  # -- actions ------------------------------------------------------------------------------------------------------

  def _confirm(self, text: str, button: str, then) -> None:
    def done(result: DialogResult):
      if result == DialogResult.CONFIRM and ui_state.is_offroad():
        then()
    gui_app.push_widget(ConfirmDialogBP(text, button, callback=done))

  def _start_repair(self, job: str) -> None:
    self._errors.pop(job, None)
    try:
      if job == SYNC:
        submodules.start("all")
      else:
        sr.start(job)
    except (OSError, ValueError) as error:  # Busy is a PermissionError, an OSError
      self._errors[job] = str(error)
    self._repairs.force()

  def _press(self, job: str) -> None:
    if job == DOWNLOAD:
      cu.comma_utility.start()
    elif job == RESTART:
      self._confirm(tr("Restart the updater? A download in progress starts over."), tr("Restart"),
                    lambda: subprocess.run(["pkill", "-TERM", "-f", STOCK_TITLE], check=False))
    elif job == OWNERSHIP and ui_state.params.get_bool("UpdateAvailable"):
      # the updater makes its overlay again from the checkout, so a downloaded update goes
      self._confirm(tr("Repair file ownership? It also removes the downloaded update; the next check finds it again."),
                    tr("Repair"), lambda: self._start_repair(OWNERSHIP))
    elif job in (OWNERSHIP, SYNC):
      self._start_repair(job)
    elif job == DISCARD:
      self._confirm(tr("Remove the downloaded update? The next check finds it again."), tr("Discard"),
                    lambda: self._start_repair(DISCARD))
    elif job == REBUILD:
      self._confirm(tr("Clear the build and reboot? The next start builds everything, much slower than usual."),
                    tr("Rebuild"), lambda: self._start_repair(REBUILD))
    elif job == RESET:
      from openpilot.selfdrive.ui.bp.layouts.settings.reset_dialog import ResetDialog

      gui_app.push_widget(ResetDialog())
    elif job == RESTORE and self._state.on_device:
      def confirm(result: DialogResult):
        if result == DialogResult.CONFIRM:
          self._jobs.start(RESTORE)
      when = kj.short_date(self._state.backup_date) or tr("the backup")
      gui_app.push_widget(ConfirmDialogBP(tr("Replace the GitHub key on this device with the one saved {}?").format(when),
                                        tr("Restore"), callback=confirm))
    else:
      self._jobs.start(job)

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    for rect, job in self._targets:
      if rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), rect):
        self._press(job)
        return

  # -- drawing ------------------------------------------------------------------------------------------------------

  def _down(self, rect: rl.Rectangle) -> bool:
    pos = gui_app.last_mouse_event.pos
    return self.is_pressed and rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), rect)

  def _button(self, rect: rl.Rectangle, job: str, label: str, enabled: bool, primary: bool) -> None:
    sc.button(rect, label, enabled, enabled and self._down(rect), "primary" if primary else "plain", BUTTON_SIZE)
    if enabled:
      self._targets.append((rect, job))

  def _wrapped(self, text: str, x: float, y: float, w: float, color: rl.Color, max_lines: int = 3) -> float:
    lines = wrap_text(gui_app.font(FontWeight.MEDIUM), text, TEXT_SIZE, int(w))[:max(max_lines, 0)]
    for i, line in enumerate(lines):
      _text(line, x, y + i * TEXT_SIZE * FONT_SCALE, TEXT_SIZE, color)
    return y + len(lines) * TEXT_SIZE * FONT_SCALE

  def _render_body(self, rect: rl.Rectangle) -> None:
    self._targets = []
    repair_w = (rect.width - GAP) * REPAIR_SHARE
    self._draw_repairs(rl.Rectangle(rect.x, rect.y, repair_w, rect.height))
    side_x, side_w = rect.x + repair_w + GAP, rect.width - repair_w - GAP
    self._draw_key(rl.Rectangle(side_x, rect.y, side_w, rect.height - UTILITY_H - GAP))
    self._draw_utility(rl.Rectangle(side_x, rect.y + rect.height - UTILITY_H, side_w, UTILITY_H))

  def _draw_repairs(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rounded(rect, sc.roundness(rect, RADIUS), 12, CARD)
    rows = self._rows()
    row_h = rect.height / len(rows)
    for i, row in enumerate(rows):
      r = rl.Rectangle(rect.x, rect.y + i * row_h, rect.width, row_h)
      if row.danger:
        rl.draw_rectangle_rounded(r, sc.roundness(r, RADIUS) if i == len(rows) - 1 else 0, 12, sc.DANGER_BG)
      if i:
        rl.draw_line_ex(rl.Vector2(r.x + PAD, r.y), rl.Vector2(r.x + r.width - PAD, r.y), 2, DIVIDER)
      icon_color = sc.DANGER_TEXT if row.danger else sc.ACCENT_TEXT
      box = rl.Rectangle(r.x + PAD, r.y + (row_h - REPAIR_ICON) / 2, REPAIR_ICON, REPAIR_ICON)
      sc.icon_box(box, row.icon, icon_color, tint(sc.DANGER, 36) if row.danger else sc.ICON_BG)
      button = rl.Rectangle(r.x + r.width - PAD - REPAIR_BUTTON_W, r.y + (row_h - BUTTON_H) / 2, REPAIR_BUTTON_W, BUTTON_H)
      enabled = row.enabled and not (row.job == RESTART and not ui_state.is_offroad())
      sc.button(button, row.button, enabled, enabled and self._down(button), "danger" if row.danger else "plain", BUTTON_SIZE)
      if enabled:
        self._targets.append((button, row.job))
      x = box.x + box.width + 28
      sc.row_text(x, button.x - 24 - x, r, row.title, row.detail, sc.DANGER_TEXT if row.danger else rl.WHITE,
                  sc.tone_color(row.tone), 44, 36)

  def _draw_key(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rounded(rect, sc.roundness(rect, RADIUS), 12, CARD)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    _text(tr("GitHub SSH Key"), x, y, TITLE_SIZE, rl.WHITE, FontWeight.BOLD)
    y += TITLE_SIZE * FONT_SCALE + GAP / 2
    medium, bold = gui_app.font(FontWeight.MEDIUM), gui_app.font(FontWeight.SEMI_BOLD)
    for i, (label, value, tone) in enumerate(key_rows(self._state)):
      row_y = y + i * ROW_H
      _text(fit(medium, label, LABEL_SIZE, w * 0.45), x, row_y + (ROW_H - LABEL_SIZE * FONT_SCALE) / 2, LABEL_SIZE, DIM)
      text = fit(bold, value, VALUE_SIZE, w * 0.55)
      size = measure_text_cached(bold, text, VALUE_SIZE)
      _text(text, x + w - size.x, row_y + (ROW_H - size.y) / 2, VALUE_SIZE, rl.WHITE if tone == hc.IDLE else TONES[tone],
            FontWeight.SEMI_BOLD)
      rl.draw_line_ex(rl.Vector2(x, row_y + ROW_H), rl.Vector2(x + w, row_y + ROW_H), 2, DIVIDER)
    y += 3 * ROW_H + GAP / 2

    buttons_y = rect.y + rect.height - PAD - BUTTON_H
    jobs = self._jobs
    if jobs.running:
      message, tone = {BACKUP: tr("Backing up..."), RESTORE: tr("Restoring..."), KEEP: tr("Saving to the system..."),
                       TEST: tr("Testing GitHub...")}[jobs.running], hc.WORK
    elif jobs.message:
      message, tone = jobs.message, jobs.tone
    elif self._state.needs_restore:
      message, tone = tr("No key on this device. An AGNOS update erases it: restore it from the backup."), hc.WORK
    elif self._state.on_device and not self._state.kept:
      message, tone = tr("This key is only in /home and goes at the next reboot."), hc.WORK
    elif self._state.needs_backup:
      message, tone = tr("Back up the key before an AGNOS update, which erases it."), hc.WORK
    elif not self._state.on_device:
      message, tone = tr("No GitHub key. A device that installs from a public repository needs none."), hc.IDLE
    else:
      message, tone = tr("The key is backed up in /data. Updates that flash AGNOS offer a backup first."), hc.IDLE
    if not ui_state.is_offroad() and not jobs.running:
      message, tone = tr("Park to restore or keep the key."), hc.IDLE
    self._wrapped(message, x, y, w, MUTED if tone == hc.IDLE else TONES[tone],
                  max_lines=int((buttons_y - GAP / 2 - y) // (TEXT_SIZE * FONT_SCALE)))

    buttons = key_buttons(self._state, jobs.running, ui_state.is_offroad())
    bw = (w - (len(buttons) - 1) * GAP) / len(buttons)
    for i, (job, label, enabled, primary) in enumerate(buttons):
      self._button(rl.Rectangle(x + i * (bw + GAP), buttons_y, bw, BUTTON_H), job, label, enabled, primary)

  def _draw_utility(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rounded(rect, sc.roundness(rect, RADIUS), 12, CARD)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    _text(tr("Comma Utility"), x, y, TITLE_SIZE, rl.WHITE, FontWeight.BOLD)
    state = cu.comma_utility.state
    if state is cu.DownloadState.FAILED:
      status, tone = tr("Download failed"), hc.BAD
    elif self._utility_saved:
      status, tone = tr("Saved in /data"), hc.GOOD
    else:
      status, tone = tr("Not downloaded"), hc.IDLE
    font = gui_app.font(FontWeight.SEMI_BOLD)
    size = measure_text_cached(font, status, LABEL_SIZE)
    _text(status, x + w - size.x, y + (TITLE_SIZE - LABEL_SIZE) * FONT_SCALE / 2, LABEL_SIZE, sc.tone_color(tone, MUTED),
          FontWeight.SEMI_BOLD)
    y += TITLE_SIZE * FONT_SCALE + GAP / 2
    # a menu over SSH for keys, branches, routes and storage
    run = tr("Run: ")
    medium = gui_app.font(FontWeight.MEDIUM)
    _text(run, x, y, TEXT_SIZE, MUTED)
    run_w = measure_text_cached(medium, run, TEXT_SIZE).x
    _text(fit(font, UTILITY_COMMAND, TEXT_SIZE, w - run_w), x + run_w, y, TEXT_SIZE, rl.WHITE, FontWeight.SEMI_BOLD)
    label, enabled = utility_button()
    self._button(rl.Rectangle(x, rect.y + rect.height - PAD - BUTTON_H, w, BUTTON_H), DOWNLOAD, label, enabled,
                 not self._utility_saved)
