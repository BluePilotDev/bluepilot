"""
BluePilot: the comma 3X Software panel, drawn as cards.

Left: the updater's state (what it is doing, with the step's progress, or how this build stands), with the one action
that fits (check, download, install and reboot), and beside Download or Install a Refresh that checks origin again;
under it the details (version, branch, commit, origin against this
build, last and next check, failures, AGNOS, whether the updater runs). Right: the history (updates found, downloaded,
installed, failures and recoveries, a local build kept, a leftover updater stopped; a tap opens all of it, full
screen), and the panel's other actions:
branch, restart the updater, what's new, uninstall, and (with advanced controls shown) turning updates off or on.

It subclasses sunnypilot's panel and keeps its flows (the branch picker, Disable Updates with its reboot prompt,
upstream's uninstall prompt); it only draws them differently. What it shows is updater_view.panel_view, read once a
second by UpdaterReader. A tap on the failure reason shows the whole failure.
"""
import math
import subprocess
import time
from collections.abc import Callable

import raylib_nb as rl

from openpilot.bluepilot.system.updated import status as st
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import updater_view as uv
from openpilot.selfdrive.ui.bp.layouts.settings.updater_history import UpdaterHistoryDialog
from openpilot.selfdrive.ui.bp.lib.comma_utility import DownloadState, comma_utility
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.lib.updater_reader import UpdaterReader
from openpilot.selfdrive.ui.layouts.settings.software import time_ago
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.software import SoftwareLayoutSP
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from bluepilot.ui.lib.colors import BPColors

CARD = rl.Color(21, 21, 21, 255)
TRACK = rl.Color(44, 44, 44, 255)
BUTTON = rl.Color(255, 255, 255, 18)
BUTTON_DOWN = rl.Color(255, 255, 255, 40)
BUTTON_LINE = rl.Color(255, 255, 255, 40)
DIM = rl.Color(150, 150, 150, 255)
MUTED = rl.Color(200, 200, 200, 255)
TONES = {
  hc.GOOD: rl.Color(80, 211, 50, 255),
  hc.INFO: BPColors.ACCENT,
  hc.WORK: rl.Color(255, 176, 32, 255),
  hc.BAD: rl.Color(234, 70, 70, 255),
  hc.IDLE: rl.Color(170, 170, 170, 255),
}

GAP = 24
PAD = 36
RADIUS = 28
SIDE_W = 600                # the right column: history, then the actions
TITLE_SIZE = 64
HEADER_SIZE = 48
TEXT_SIZE = 42
LABEL_SIZE = 40
VALUE_SIZE = 44
BUTTON_SIZE = 44
MAIN_BUTTON_W, BUTTON_H = 420, 100
CHECK_BUTTON_W = 300        # Refresh, beside Download or Install
ACTION_H, ACTION_GAP = 96, 16
BAR_H = 16
CELL_H = 104
HISTORY_ROW_H = 112
SWEEP_S = 1.6
UPDATED_TIMEOUT = 10.0      # as upstream's panel: how long a press waits for updated to answer
STOCK_TITLE = "openpilot.system.updated.updated"

BRANCH, RESTART, NOTES, UNINSTALL, UPDATES = "branch", "restart", "notes", "uninstall", "updates"
CHECK, HISTORY = "check", "history"
COMMA_UTILITY = "comma_utility"


def _font(weight: FontWeight = FontWeight.MEDIUM) -> rl.Font:
  return gui_app.font(weight)


def _text(text: str, x: float, y: float, size: int, color: rl.Color, weight: FontWeight = FontWeight.MEDIUM) -> None:
  rl.draw_text_ex(_font(weight), text, rl.Vector2(x, y), size, 0, color)


def _roundness(rect: rl.Rectangle, radius: float) -> float:
  return min(1.0, 2 * radius / max(min(rect.width, rect.height), 1))


def _card(rect: rl.Rectangle, color: rl.Color = CARD, radius: float = RADIUS) -> None:
  rl.draw_rectangle_rounded(rect, _roundness(rect, radius), 12, color)


def _bar(rect: rl.Rectangle, fraction: float | None, color: rl.Color) -> None:
  """A progress bar; with no fraction a segment sweeps the track."""
  _card(rect, TRACK, rect.height / 2)
  if fraction is None:
    seg = rect.width * 0.25
    x = rect.x + (rect.width - seg) * (0.5 + 0.5 * math.sin(time.monotonic() * 2 * math.pi / SWEEP_S))
    _card(rl.Rectangle(x, rect.y, seg, rect.height), color, rect.height / 2)
  elif fraction > 0:
    _card(rl.Rectangle(rect.x, rect.y, max(rect.height, rect.width * fraction), rect.height), color, rect.height / 2)


class SoftwareLayoutBP(SoftwareLayoutSP):
  def __init__(self):
    super().__init__()
    self._reader = UpdaterReader(ui_state.params)
    self._view = uv.panel_view(hc.UpdaterParams(), None, [], None, False, st.wall_time(), "never")
    self._waiting_since = 0.0
    self._advanced = False
    # what a tap can hit, as drawn last frame: (name, rect, action); the names are for the tests
    self._targets: list[tuple[str, rl.Rectangle, Callable[[], None]]] = []

  # -- state --------------------------------------------------------------------------------------------------------

  def show_event(self):
    super().show_event()
    self._reader.force()

  def _waiting(self) -> bool:
    s, p = self._reader.status, self._reader.params
    busy = p.updater_state != "idle" or (s is not None and s.phase in st.WORK_PHASES and s.phase != st.PREPARING)
    if self._waiting_since and (busy or time.monotonic() - self._waiting_since > UPDATED_TIMEOUT):
      self._waiting_since = 0.0
    return bool(self._waiting_since)

  def _update_state(self):
    # not super()'s: upstream's reads the params every frame for list rows this panel doesn't draw
    if not self._reader.due():
      return
    self._reader.read(ui_state.sm)
    self._advanced = ui_state.params.get_bool("ShowAdvancedControls")
    p = self._reader.params
    self.disable_updates_toggle.action_item.set_state(p.disabled)
    self._view = self._reader.view(self._waiting(), time_ago(p.last_update), onroad=ui_state.is_onroad())

  # -- actions ------------------------------------------------------------------------------------------------------

  def _signal(self, sig: str) -> None:
    self._waiting_since = time.monotonic()
    self._reader.force()
    subprocess.run(["pkill", f"-{sig}", "-f", STOCK_TITLE], check=False)

  def _main_action(self) -> None:
    v = self._view
    if not v.action_enabled or not ui_state.is_offroad():
      return
    if v.action == hc.CHECK:
      self._signal("SIGUSR1")
    elif v.action == hc.DOWNLOAD:
      self._signal("SIGHUP")
    elif v.action == uv.INSTALL:
      def confirm(result: DialogResult):
        if result == DialogResult.CONFIRM and ui_state.is_offroad():
          ui_state.params.put_bool("DoReboot", True, block=True)
      gui_app.push_widget(ConfirmDialog(tr("Install the update and reboot now?"), tr("Reboot"), callback=confirm))

  def _check(self) -> None:
    """Refresh: check origin again with an update already found or downloaded (a check never fetches)."""
    if self._view.check_enabled:
      self._signal("SIGUSR1")

  def _history(self) -> None:
    gui_app.push_widget(UpdaterHistoryDialog())

  def _restart(self) -> None:
    def confirm(result: DialogResult):
      if result == DialogResult.CONFIRM:
        self._reader.force()
        subprocess.run(["pkill", "-TERM", "-f", STOCK_TITLE], check=False)  # the manager starts it again
    gui_app.push_widget(ConfirmDialog(tr("Restart the updater? A download in progress starts over."), tr("Restart"),
                                      callback=confirm))

  def _notes(self) -> None:
    gui_app.push_widget(ConfirmDialog(self._view.notes or tr("No release notes."), tr("OK"), cancel_text=""))

  def _error(self) -> None:
    gui_app.push_widget(ConfirmDialog(self._view.error, tr("OK"), cancel_text=""))

  def _toggle_updates(self) -> None:
    """sunnypilot's Disable Updates, with its reboot prompt."""
    if not ui_state.is_offroad():
      return
    self.disable_updates_toggle.action_item.set_state(not self._reader.params.disabled)
    self._on_disable_updates_toggled(not self._reader.params.disabled)

  def _handle_reboot(self, result: DialogResult) -> None:
    super()._handle_reboot(result if ui_state.is_offroad() else DialogResult.CANCEL)

  def _actions(self) -> list[tuple[str, str, Callable[[], None], bool]]:
    """(name, label, action, enabled) for the buttons under the history."""
    offroad = not ui_state.is_onroad()
    actions = [(BRANCH, tr("Branch"), self._on_select_branch, offroad),
               (RESTART, tr("Restart"), self._restart, offroad and not self._reader.params.disabled)]
    if self._view.notes:
      actions.append((NOTES, tr("What's New"), self._notes, True))
    if self._advanced:
      actions.append((UPDATES, tr("Updates On") if self._reader.params.disabled else tr("Updates Off"),
                      self._toggle_updates, offroad))
    utility_label = {
      DownloadState.READY: tr("Comma Utility"),
      DownloadState.DOWNLOADING: tr("Downloading…"),
      DownloadState.SAVED: tr("Saved to /data"),
      DownloadState.FAILED: tr("Retry Utility"),
    }[comma_utility.state]
    actions.append((COMMA_UTILITY, utility_label, comma_utility.start, comma_utility.can_start()))
    actions.append((UNINSTALL, tr("Uninstall"), self._on_uninstall, True))
    return actions

  def _down(self, rect: rl.Rectangle) -> bool:
    """A finger is on rect."""
    pos = gui_app.last_mouse_event.pos
    return self.is_pressed and rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), rect)

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    for _, rect, action in reversed(self._targets):
      if rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), rect):
        action()
        return

  # -- drawing ------------------------------------------------------------------------------------------------------

  def _render(self, rect: rl.Rectangle):
    self._targets = []
    side_w = min(SIDE_W, rect.width * 0.4)
    left_w = rect.width - side_w - GAP
    hero_h = PAD + TITLE_SIZE + 14 + TEXT_SIZE + 26 + BUTTON_H + PAD
    self._draw_hero(rl.Rectangle(rect.x, rect.y, left_w, hero_h))
    self._draw_facts(rl.Rectangle(rect.x, rect.y + hero_h + GAP, left_w, rect.height - hero_h - GAP))

    actions = self._actions()
    rows = math.ceil(len(actions) / 2)
    actions_h = rows * ACTION_H + (rows - 1) * ACTION_GAP
    side_x = rect.x + left_w + GAP
    self._draw_history(rl.Rectangle(side_x, rect.y, side_w, rect.height - actions_h - GAP))
    self._draw_actions(actions, rl.Rectangle(side_x, rect.y + rect.height - actions_h, side_w, actions_h))

  def _draw_hero(self, rect: rl.Rectangle) -> None:
    v = self._view
    _card(rect)
    tone = TONES[v.tone]
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    rl.draw_circle(int(x + 14), int(y + TITLE_SIZE / 2 + 2), 14, tone)
    title_x = x + 46
    _text(fit(_font(FontWeight.BOLD), tr(v.title), TITLE_SIZE, w - 46), title_x, y, TITLE_SIZE, rl.WHITE, FontWeight.BOLD)
    y += TITLE_SIZE + 14
    if v.detail:
      detail = fit(_font(), tr(v.detail), TEXT_SIZE, w)
      _text(detail, x, y, TEXT_SIZE, TONES[hc.BAD] if v.tone == hc.BAD else MUTED)
      if v.error:
        self._targets.append(("error", rl.Rectangle(x, y - 10, w, TEXT_SIZE + 20), self._error))

    # the bottom row: the step's progress on the left, the action on the right. While the updater works there is
    # nothing to press: the progress takes the row
    by = rect.y + rect.height - PAD - BUTTON_H
    button = rl.Rectangle(rect.x + rect.width - PAD - MAIN_BUTTON_W, by, MAIN_BUTTON_W, BUTTON_H)
    busy = v.progress is not None and not v.action_enabled
    left_w = w if busy else button.x - GAP - x
    if v.progress is not None:
      if v.progress.text:
        _text(fit(_font(), v.progress.text, LABEL_SIZE, left_w), x, by + 6, LABEL_SIZE, MUTED)
      _bar(rl.Rectangle(x, by + BUTTON_H - BAR_H - 14, left_w, BAR_H), v.progress.fraction, tone)
    if v.action_text and not busy:
      self._draw_main_button(button)
    if v.check_text and not busy:
      self._draw_check_button(rl.Rectangle(button.x - GAP - CHECK_BUTTON_W, by, CHECK_BUTTON_W, BUTTON_H))

  def _draw_check_button(self, b: rl.Rectangle) -> None:
    v = self._view
    pressed = v.check_enabled and self._down(b)
    _card(b, BUTTON_DOWN if pressed else BUTTON, 24)
    rl.draw_rectangle_rounded_lines_ex(b, _roundness(b, 24), 12, 2, BUTTON_LINE)
    label = fit(_font(FontWeight.BOLD), tr(v.check_text), BUTTON_SIZE, b.width - 32)
    size = measure_text_cached(_font(FontWeight.BOLD), label, BUTTON_SIZE)
    _text(label, b.x + (b.width - size.x) / 2, b.y + (b.height - size.y) / 2, BUTTON_SIZE,
          rl.WHITE if v.check_enabled else DIM, FontWeight.BOLD)
    if v.check_enabled:
      self._targets.append((CHECK, b, self._check))

  def _draw_main_button(self, b: rl.Rectangle) -> None:
    v = self._view
    pressed = self._down(b)
    if not v.action_enabled:
      _card(b, BUTTON, 24)
    elif v.action in (hc.DOWNLOAD, uv.INSTALL):
      _card(b, BPColors.darker(BPColors.ACCENT) if pressed else BPColors.ACCENT, 24)
    else:
      _card(b, BUTTON_DOWN if pressed else BUTTON, 24)
      rl.draw_rectangle_rounded_lines_ex(b, _roundness(b, 24), 12, 2, BUTTON_LINE)
    label = fit(_font(FontWeight.BOLD), tr(v.action_text), BUTTON_SIZE, b.width - 40)
    size = measure_text_cached(_font(FontWeight.BOLD), label, BUTTON_SIZE)
    _text(label, b.x + (b.width - size.x) / 2, b.y + (b.height - size.y) / 2, BUTTON_SIZE,
          rl.WHITE if v.action_enabled else DIM, FontWeight.BOLD)
    if v.action_enabled:
      self._targets.append(("main", b, self._main_action))

  def _draw_facts(self, rect: rl.Rectangle) -> None:
    _card(rect)
    x, y = rect.x + PAD, rect.y + PAD
    _text(tr("Details"), x, y, HEADER_SIZE, rl.WHITE, FontWeight.BOLD)
    y += HEADER_SIZE + 24
    facts = self._view.facts
    col_w = (rect.width - 2 * PAD - GAP) / 2
    rows = math.ceil(len(facts) / 2)
    cell_h = min(CELL_H, (rect.y + rect.height - PAD - y) / max(rows, 1))
    for i, fact in enumerate(facts):
      cx = x + (i % 2) * (col_w + GAP)
      cy = y + (i // 2) * cell_h
      _text(fit(_font(), tr(fact.label), LABEL_SIZE, col_w), cx, cy, LABEL_SIZE, DIM)
      color = rl.WHITE if fact.tone == hc.IDLE else TONES[fact.tone]
      _text(fit(_font(FontWeight.SEMI_BOLD), fact.value, VALUE_SIZE, col_w), cx, cy + LABEL_SIZE + 6, VALUE_SIZE, color,
            FontWeight.SEMI_BOLD)

  def _draw_history(self, rect: rl.Rectangle) -> None:
    _card(rect)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    _text(tr("History"), x, y, HEADER_SIZE, rl.WHITE, FontWeight.BOLD)
    rows = self._view.history
    if rows:
      # the whole card opens the full history; the header says so
      more = f"{tr('All')} {len(rows)}  >"
      size = measure_text_cached(_font(FontWeight.SEMI_BOLD), more, LABEL_SIZE)
      _text(more, x + w - size.x, y + (HEADER_SIZE - LABEL_SIZE) / 2, LABEL_SIZE,
            BPColors.ACCENT if not self._down(rect) else MUTED, FontWeight.SEMI_BOLD)
      self._targets.append((HISTORY, rect, self._history))
    y += HEADER_SIZE + 24
    if not rows:
      for i, line in enumerate(wrap_text(_font(), tr(uv.HISTORY_EMPTY), TEXT_SIZE, int(w))[:6]):
        _text(line, x, y + i * (TEXT_SIZE + 10), TEXT_SIZE, DIM)
      return
    for row in rows:
      if y + HISTORY_ROW_H > rect.y + rect.height - PAD + 10:
        break
      tone = TONES[row.tone]
      rl.draw_circle(int(x + 9), int(y + VALUE_SIZE / 2 + 2), 9, tone)
      _text(fit(_font(FontWeight.SEMI_BOLD), tr(row.title), VALUE_SIZE, w - 30), x + 30, y, VALUE_SIZE, rl.WHITE,
            FontWeight.SEMI_BOLD)
      sub = f"{row.when}, {row.detail}" if row.detail else row.when
      _text(fit(_font(), sub, LABEL_SIZE, w - 30), x + 30, y + VALUE_SIZE + 6, LABEL_SIZE, DIM)
      y += HISTORY_ROW_H

  def _draw_actions(self, actions: list[tuple[str, str, Callable[[], None], bool]], rect: rl.Rectangle) -> None:
    w = (rect.width - ACTION_GAP) / 2
    for i, (name, label, action, enabled) in enumerate(actions):
      b = rl.Rectangle(rect.x + (i % 2) * (w + ACTION_GAP), rect.y + (i // 2) * (ACTION_H + ACTION_GAP), w, ACTION_H)
      if len(actions) % 2 and i == len(actions) - 1:
        b.width = rect.width  # an odd last one takes the row
      pressed = enabled and self._down(b)
      _card(b, BUTTON_DOWN if pressed else (BUTTON if enabled else tint(rl.WHITE, 8)), 24)
      rl.draw_rectangle_rounded_lines_ex(b, _roundness(b, 24), 12, 2, BUTTON_LINE)
      text = fit(_font(FontWeight.SEMI_BOLD), label, BUTTON_SIZE, b.width - 32)
      size = measure_text_cached(_font(FontWeight.SEMI_BOLD), text, BUTTON_SIZE)
      color = (TONES[hc.BAD] if name == UNINSTALL else rl.WHITE) if enabled else DIM
      _text(text, b.x + (b.width - size.x) / 2, b.y + (b.height - size.y) / 2, BUTTON_SIZE, color, FontWeight.SEMI_BOLD)
      if enabled:
        self._targets.append((name, b, action))
