"""Full-screen Utilities page on the comma 3X, opened from the Software panel.

Left, the GitHub SSH key a device needs to install from a private repository: whether it is on the device, kept after
a reboot and backed up in /data, with Back Up, Restore (or Keep Key, for a key only in /home) and Test. The
button that fixes what the card shows is drawn in the accent color. Right, the Comma Utility download.

The key's jobs run on a thread (lib/github_key_jobs.py); a restore over a key already on the device asks first.
"""
import os

import raylib_nb as rl

from openpilot.selfdrive.ui.bp.lib import comma_utility as cu
from openpilot.selfdrive.ui.bp.lib import github_key_jobs as kj
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.lib.updater_draw import TONES
from openpilot.selfdrive.ui.bp.widgets.fullscreen_page import FullscreenPage
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from bluepilot.ui.lib.colors import BPColors

CARD = rl.Color(21, 21, 21, 255)
DIVIDER = rl.Color(56, 56, 56, 255)
DIM = rl.Color(150, 150, 150, 255)
MUTED = rl.Color(200, 200, 200, 255)
BUTTON = rl.Color(255, 255, 255, 18)
BUTTON_DOWN = rl.Color(255, 255, 255, 40)
BUTTON_LINE = rl.Color(255, 255, 255, 40)
PAD = 40
GAP = 25
RADIUS = 28
KEY_SHARE = 0.6        # the key card's share of the width
TITLE_SIZE = 52
LABEL_SIZE = 40
VALUE_SIZE = 44
TEXT_SIZE = 40
ROW_H = 112
BUTTON_H = 110
BUTTON_SIZE = 42
UTILITY_COMMAND = "bash " + cu.DESTINATION

BACKUP, RESTORE, KEEP, TEST, DOWNLOAD = kj.BACKUP, kj.RESTORE, kj.KEEP, kj.TEST, "download"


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
    super().__init__(tr("Utilities"))
    self._jobs = jobs
    self._state = jobs.state()
    self._utility_saved = False
    self._targets: list[tuple[rl.Rectangle, str]] = []

  def show_event(self):
    super().show_event()
    if not self._jobs.running:
      self._jobs.message = ""
    self._state = self._jobs.state(force=True)

  def _update_state(self):
    super()._update_state()
    self._state = self._jobs.state()
    self._utility_saved = os.path.isfile(cu.DESTINATION)

  # -- actions ------------------------------------------------------------------------------------------------------

  def _press(self, job: str) -> None:
    if job == DOWNLOAD:
      cu.comma_utility.start()
    elif job == RESTORE and self._state.on_device:
      def confirm(result: DialogResult):
        if result == DialogResult.CONFIRM:
          self._jobs.start(RESTORE)
      when = kj.short_date(self._state.backup_date) or tr("the backup")
      gui_app.push_widget(ConfirmDialog(tr("Replace the GitHub key on this device with the one saved {}?").format(when),
                                        tr("Restore"), callback=confirm))
    else:
      self._jobs.start(job)

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    for rect, job in self._targets:
      if rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), rect):
        self._press(job)
        return

  # -- drawing ------------------------------------------------------------------------------------------------------

  def _button(self, rect: rl.Rectangle, job: str, label: str, enabled: bool, primary: bool) -> None:
    pos = gui_app.last_mouse_event.pos
    pressed = enabled and self.is_pressed and rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), rect)
    r = _roundness(rect, 24)
    if enabled and primary:
      rl.draw_rectangle_rounded(rect, r, 12, BPColors.darker(BPColors.ACCENT) if pressed else BPColors.ACCENT)
    else:
      rl.draw_rectangle_rounded(rect, r, 12, BUTTON_DOWN if pressed else (BUTTON if enabled else tint(rl.WHITE, 8)))
      rl.draw_rectangle_rounded_lines_ex(rect, r, 12, 2, BUTTON_LINE)
    font = gui_app.font(FontWeight.SEMI_BOLD)
    text = fit(font, label, BUTTON_SIZE, rect.width - 24)
    size = measure_text_cached(font, text, BUTTON_SIZE)
    _text(text, rect.x + (rect.width - size.x) / 2, rect.y + (rect.height - size.y) / 2, BUTTON_SIZE,
          rl.WHITE if enabled else DIM, FontWeight.SEMI_BOLD)
    if enabled:
      self._targets.append((rect, job))

  def _wrapped(self, text: str, x: float, y: float, w: float, color: rl.Color, max_lines: int = 3) -> float:
    lines = wrap_text(gui_app.font(FontWeight.MEDIUM), text, TEXT_SIZE, int(w))[:max_lines]
    for i, line in enumerate(lines):
      _text(line, x, y + i * TEXT_SIZE * FONT_SCALE, TEXT_SIZE, color)
    return y + len(lines) * TEXT_SIZE * FONT_SCALE

  def _render_body(self, rect: rl.Rectangle) -> None:
    self._targets = []
    key_w = (rect.width - GAP) * KEY_SHARE
    self._draw_key(rl.Rectangle(rect.x, rect.y, key_w, rect.height))
    self._draw_utility(rl.Rectangle(rect.x + key_w + GAP, rect.y, rect.width - key_w - GAP, rect.height))

  def _draw_key(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rounded(rect, _roundness(rect, RADIUS), 12, CARD)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    _text(tr("GitHub SSH Key"), x, y, TITLE_SIZE, rl.WHITE, FontWeight.BOLD)
    y += TITLE_SIZE * FONT_SCALE + GAP
    medium, bold = gui_app.font(FontWeight.MEDIUM), gui_app.font(FontWeight.SEMI_BOLD)
    for i, (label, value, tone) in enumerate(key_rows(self._state)):
      row_y = y + i * ROW_H
      _text(fit(medium, label, LABEL_SIZE, w * 0.45), x, row_y + (ROW_H - LABEL_SIZE) / 2, LABEL_SIZE, DIM)
      text = fit(bold, value, VALUE_SIZE, w * 0.55)
      size = measure_text_cached(bold, text, VALUE_SIZE)
      _text(text, x + w - size.x, row_y + (ROW_H - size.y) / 2, VALUE_SIZE, rl.WHITE if tone == hc.IDLE else TONES[tone],
            FontWeight.SEMI_BOLD)
      rl.draw_line_ex(rl.Vector2(x, row_y + ROW_H), rl.Vector2(x + w, row_y + ROW_H), 2, DIVIDER)
    y += 3 * ROW_H + GAP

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
    self._wrapped(message, x, y, w, MUTED if tone == hc.IDLE else TONES[tone], max_lines=int((buttons_y - y) // (TEXT_SIZE * FONT_SCALE)))

    buttons = key_buttons(self._state, jobs.running, ui_state.is_offroad())
    bw = (w - (len(buttons) - 1) * GAP) / len(buttons)
    for i, (job, label, enabled, primary) in enumerate(buttons):
      self._button(rl.Rectangle(x + i * (bw + GAP), buttons_y, bw, BUTTON_H), job, label, enabled, primary)

  def _draw_utility(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rounded(rect, _roundness(rect, RADIUS), 12, CARD)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    _text(tr("Comma Utility"), x, y, TITLE_SIZE, rl.WHITE, FontWeight.BOLD)
    y += TITLE_SIZE * FONT_SCALE + GAP
    y = self._wrapped(tr("A menu over SSH for keys, branches, routes and storage. Downloads to /data; run it with:"),
                      x, y, w, MUTED, max_lines=4)
    y += GAP / 2
    mono = gui_app.font(FontWeight.SEMI_BOLD)
    _text(fit(mono, UTILITY_COMMAND, LABEL_SIZE, w), x, y, LABEL_SIZE, rl.WHITE, FontWeight.SEMI_BOLD)
    y += LABEL_SIZE * FONT_SCALE + GAP
    state = cu.comma_utility.state
    if state is cu.DownloadState.FAILED:
      status, tone = tr("The download failed."), hc.BAD
    elif self._utility_saved:
      status, tone = tr("Saved in /data."), hc.GOOD
    else:
      status, tone = tr("Not downloaded."), hc.IDLE
    _text(status, x, y, TEXT_SIZE, MUTED if tone == hc.IDLE else TONES[tone])
    label, enabled = utility_button()
    self._button(rl.Rectangle(x, rect.y + rect.height - PAD - BUTTON_H, w, BUTTON_H), DOWNLOAD, label, enabled,
                 not self._utility_saved)
