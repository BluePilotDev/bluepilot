"""
BluePilot: the comma 3X Software panel, drawn as cards.

Left: update status, progress and actions, with the installed build and check details below. Right: a preview of
recent events that opens full history, followed by branch, restart, release notes, submodules, utilities and uninstall
actions. Utilities opens a page with the GitHub SSH key's backup and restore and the Comma Utility download; it reads
Restore SSH Key when the key is gone and a backup can bring it back (after an AGNOS update). Install backs the key up
first when the update flashes AGNOS (lib/github_key_jobs.py).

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
from openpilot.selfdrive.ui.bp.layouts.settings.submodules_dialog import SubmodulesDialog
from openpilot.selfdrive.ui.bp.layouts.settings.updater_history import UpdaterHistoryDialog
from openpilot.selfdrive.ui.bp.layouts.settings.utilities_dialog import UtilitiesDialog
from openpilot.selfdrive.ui.bp.lib import github_key_jobs as kj
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.lib.updater_draw import TONES, draw_badge
from openpilot.selfdrive.ui.bp.lib.updater_reader import UpdaterReader
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.software import SoftwareLayoutSP
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, MousePos, gui_app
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

GAP = 24
PAD = 36
RADIUS = 28
SIDE_W = 600                # the right column: history, then the actions
HEADER_SIZE = 48
BADGE_SIZE, BADGE_H = 50, 76
TEXT_SIZE = 42
LABEL_SIZE = 36
VALUE_SIZE = 44
BUTTON_SIZE = 44
ACTION_SIZE = 38
MAIN_BUTTON_W, BUTTON_H = 420, 100
CHECK_BUTTON_W = 300        # Refresh, beside Download or Install
BUTTON_PAD_X, BUTTON_PAD_Y = 20, 10
ACTION_H, ACTION_GAP = 96, 16
BAR_H = 16
HISTORY_ROW_H = 112
HISTORY_BADGE_H = 58
HISTORY_LINK_H = 78
SWEEP_S = 1.6
UPDATED_TIMEOUT = 10.0      # as upstream's panel: how long a press waits for updated to answer
STOCK_TITLE = "openpilot.system.updated.updated"

BRANCH, RESTART, NOTES, UNINSTALL, UPDATES = "branch", "restart", "notes", "uninstall", "updates"
CHECK, HISTORY = "check", "history"
UTILITIES = "utilities"
SUBMODULES = "submodules"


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


def _draw_button_label(rect: rl.Rectangle, label: str, color: rl.Color, size: int = BUTTON_SIZE,
                       weight: FontWeight = FontWeight.BOLD) -> None:
  font = _font(weight)
  width = rect.width - 2 * BUTTON_PAD_X
  height = rect.height - 2 * BUTTON_PAD_Y
  if not label or width <= 0 or height <= 0:
    return

  measured = measure_text_cached(font, label, size)
  if measured.x <= width and measured.y <= height:
    lines = [label]
  else:
    # Leave room for two lines and step down only as far as the translated label needs.
    size = max(1, min(size, int(height / (2 * FONT_SCALE))))
    lines = wrap_text(font, label, size, width)
    while len(lines) > 2 and size > 1:
      size -= 1
      lines = wrap_text(font, label, size, width)

  line_h = size * FONT_SCALE
  center_y = rect.y + (rect.height - (len(lines) - 1) * line_h) / 2
  for i, line in enumerate(lines):
    measured = measure_text_cached(font, line, size)
    _text(line, rect.x + (rect.width - measured.x) / 2, center_y + i * line_h - measured.y / 2, size, color, weight)


class SoftwareLayoutBP(SoftwareLayoutSP):
  def __init__(self):
    super().__init__()
    self._reader = UpdaterReader(ui_state.params)
    self._view = uv.panel_view(hc.UpdaterParams(), None, [], None, False, st.wall_time(), "never")
    self._waiting_since = 0.0
    self._advanced = False
    self._key = kj.github_key_jobs.state()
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
    self._key = kj.github_key_jobs.state()
    p = self._reader.params
    self.disable_updates_toggle.action_item.set_state(p.disabled)
    now = st.wall_time()
    self._view = self._reader.view(self._waiting(), uv.last_check(p.last_update, now), onroad=ui_state.is_onroad(), now=now)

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
      def reboot():
        if ui_state.is_offroad():
          ui_state.params.put_bool("DoReboot", True, block=True)
      kj.install_update(reboot, tr("Install the update and reboot now?"))

  def _check(self) -> None:
    """Refresh: check origin again with an update already found or downloaded (a check never fetches)."""
    if self._view.check_enabled:
      self._signal("SIGUSR1")

  def _history(self) -> None:
    gui_app.push_widget(UpdaterHistoryDialog())

  def _submodules(self) -> None:
    gui_app.push_widget(SubmodulesDialog())

  def _utilities(self) -> None:
    gui_app.push_widget(UtilitiesDialog())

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
    actions.append((SUBMODULES, tr("Submodules"), self._submodules, offroad))
    if self._advanced:
      actions.append((UPDATES, tr("Updates On") if self._reader.params.disabled else tr("Updates Off"),
                      self._toggle_updates, offroad))
    actions.append((UTILITIES, tr("Restore SSH Key") if self._key.needs_restore else tr("Utilities"), self._utilities, True))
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
    v = self._view
    content_w = left_w - 2 * PAD
    bold = _font(FontWeight.BOLD)
    action_w = math.ceil(measure_text_cached(bold, tr(v.action_text), BUTTON_SIZE).x) + 2 * BUTTON_PAD_X
    main_room = content_w
    check_w = 0.0
    if v.check_text:
      wanted = math.ceil(measure_text_cached(bold, tr(v.check_text), BUTTON_SIZE).x) + 2 * BUTTON_PAD_X
      check_w = min(max(CHECK_BUTTON_W, wanted), (content_w - GAP) / 2)
      main_room -= check_w + GAP
    button_w = min(max(MAIN_BUTTON_W, action_w), main_room)
    badge_w = measure_text_cached(_font(FontWeight.SEMI_BOLD), tr(v.title), BADGE_SIZE).x + BADGE_SIZE
    inline = bool(v.action_text and not (v.detail or v.progress or v.check_text)
                  and content_w >= button_w + GAP + badge_w)
    hero_h = 2 * PAD + BADGE_H
    if inline:
      hero_h = 2 * PAD + BUTTON_H
    else:
      if v.detail:
        hero_h += GAP + TEXT_SIZE * FONT_SCALE
      if v.action_text or v.progress is not None:
        hero_h += GAP + BUTTON_H
    self._draw_hero(rl.Rectangle(rect.x, rect.y, left_w, hero_h), button_w, check_w, inline)
    self._draw_facts(rl.Rectangle(rect.x, rect.y + hero_h + GAP, left_w, rect.height - hero_h - GAP))

    actions = self._actions()
    rows = math.ceil(len(actions) / 2)
    actions_h = rows * ACTION_H + (rows - 1) * ACTION_GAP
    side_x = rect.x + left_w + GAP
    self._draw_history(rl.Rectangle(side_x, rect.y, side_w, rect.height - actions_h - GAP))
    self._draw_actions(actions, rl.Rectangle(side_x, rect.y + rect.height - actions_h, side_w, actions_h))

  def _draw_hero(self, rect: rl.Rectangle, button_w: float, check_w: float, inline: bool) -> None:
    v = self._view
    _card(rect)
    tone = TONES[v.tone]
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    badge_y = y + (BUTTON_H - BADGE_H) / 2 if inline else y
    badge_w = w - button_w - GAP if inline else w
    draw_badge(tr(v.title), v.tone, rl.Rectangle(x, badge_y, badge_w, BADGE_H), BADGE_SIZE)
    y += BADGE_H + GAP
    if v.detail:
      detail = fit(_font(), tr(v.detail), TEXT_SIZE, w)
      _text(detail, x, y, TEXT_SIZE, TONES[hc.BAD] if v.tone == hc.BAD else MUTED)
      if v.error:
        self._targets.append(("error", rl.Rectangle(x, y - 10, w, TEXT_SIZE * FONT_SCALE + 20), self._error))

    # the bottom row: the step's progress on the left, the action on the right. While the updater works there is
    # nothing to press: the progress takes the row
    by = rect.y + rect.height - PAD - BUTTON_H
    button = rl.Rectangle(x + w - button_w, by, button_w, BUTTON_H)
    busy = v.progress is not None and not v.action_enabled
    left_w = w if busy else button.x - GAP - x
    if v.progress is not None:
      if v.progress.text:
        _text(fit(_font(), v.progress.text, LABEL_SIZE, left_w), x, by + 6, LABEL_SIZE, MUTED)
      _bar(rl.Rectangle(x, by + BUTTON_H - BAR_H - 14, left_w, BAR_H), v.progress.fraction, tone)
    if v.action_text and not busy:
      self._draw_main_button(button)
    if v.check_text and not busy:
      self._draw_check_button(rl.Rectangle(button.x - GAP - check_w, by, check_w, BUTTON_H))

  def _draw_check_button(self, b: rl.Rectangle) -> None:
    v = self._view
    pressed = v.check_enabled and self._down(b)
    _card(b, BUTTON_DOWN if pressed else BUTTON, 24)
    rl.draw_rectangle_rounded_lines_ex(b, _roundness(b, 24), 12, 2, BUTTON_LINE)
    _draw_button_label(b, tr(v.check_text), rl.WHITE if v.check_enabled else DIM)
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
    _draw_button_label(b, tr(v.action_text), rl.WHITE if v.action_enabled else DIM)
    if v.action_enabled:
      self._targets.append(("main", b, self._main_action))

  def _draw_facts(self, rect: rl.Rectangle) -> None:
    _card(rect)
    x, y = rect.x + PAD, rect.y + PAD
    w = rect.width - 2 * PAD
    installed, branch, *facts = self._view.facts
    _text(tr(installed.label), x, y, LABEL_SIZE, DIM)
    y += LABEL_SIZE * FONT_SCALE + 4
    _text(fit(_font(FontWeight.SEMI_BOLD), installed.value, HEADER_SIZE, w), x, y, HEADER_SIZE, rl.WHITE,
          FontWeight.SEMI_BOLD)
    y += HEADER_SIZE * FONT_SCALE + 4
    _text(fit(_font(), branch.value, TEXT_SIZE, w), x, y, TEXT_SIZE, MUTED)
    y += TEXT_SIZE * FONT_SCALE + GAP
    rl.draw_line_ex(rl.Vector2(x, y), rl.Vector2(x + w, y), 2, TRACK)
    y += GAP
    col_w = (w - GAP) / 2
    rows = math.ceil(len(facts) / 2)
    cell_h = min(126, (rect.y + rect.height - PAD - y) / max(rows, 1))
    value_size = min(VALUE_SIZE, max(1, int((cell_h - 4) / FONT_SCALE) - LABEL_SIZE))
    for i, fact in enumerate(facts):
      cx = x + (i % 2) * (col_w + GAP)
      cy = y + (i // 2) * cell_h
      _text(fit(_font(), tr(fact.label), LABEL_SIZE, col_w), cx, cy, LABEL_SIZE, DIM)
      color = rl.WHITE if fact.tone == hc.IDLE else TONES[fact.tone]
      _text(fit(_font(FontWeight.SEMI_BOLD), fact.value, value_size, col_w), cx, cy + LABEL_SIZE * FONT_SCALE + 4,
            value_size, color, FontWeight.SEMI_BOLD)

  def _draw_history(self, rect: rl.Rectangle) -> None:
    _card(rect)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    _text(tr("History"), x, y, HEADER_SIZE, rl.WHITE, FontWeight.BOLD)
    rows = self._view.history[:3]
    y += HEADER_SIZE * FONT_SCALE + GAP
    if not rows:
      for i, line in enumerate(wrap_text(_font(), tr(uv.HISTORY_EMPTY), TEXT_SIZE, int(w))):
        _text(line, x, y + i * TEXT_SIZE * FONT_SCALE, TEXT_SIZE, DIM)
      return
    self._targets.append((HISTORY, rect, self._history))
    link = rl.Rectangle(x, rect.y + rect.height - PAD - HISTORY_LINK_H, w, HISTORY_LINK_H)
    _card(link, BUTTON_DOWN if self._down(rect) else BUTTON, 24)
    label = fit(_font(FontWeight.SEMI_BOLD), tr("View history"), ACTION_SIZE, w - 32)
    size = measure_text_cached(_font(FontWeight.SEMI_BOLD), label, ACTION_SIZE)
    _text(label, x + (w - size.x) / 2, link.y + (link.height - size.y) / 2, ACTION_SIZE, BPColors.ACCENT,
          FontWeight.SEMI_BOLD)
    for row in rows:
      if y + HISTORY_ROW_H > link.y:
        break
      draw_badge(tr(row.title), row.tone, rl.Rectangle(x, y, w, HISTORY_BADGE_H), LABEL_SIZE)
      sub = f"{row.commit}{uv.DETAIL_SEPARATOR}{row.when}" if row.commit else row.when
      _text(fit(_font(), sub, LABEL_SIZE, w - LABEL_SIZE / 2), x + LABEL_SIZE / 2, y + HISTORY_BADGE_H, LABEL_SIZE, MUTED)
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
      color = DIM
      if enabled:
        color = TONES[hc.BAD] if name == UNINSTALL else TONES[hc.WORK] if name == UTILITIES and self._key.needs_restore else rl.WHITE
      _draw_button_label(b, label, color, ACTION_SIZE, FontWeight.SEMI_BOLD)
      if enabled:
        self._targets.append((name, b, action))
