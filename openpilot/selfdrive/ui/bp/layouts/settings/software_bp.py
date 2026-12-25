"""
BluePilot: the comma 3X Software panel, drawn as cards.

Across the top, the update: its status, progress, Refresh and the main action. Below on the left, the installed build
with its facts, the automatic-updates switch (advanced controls) and Uninstall. On the right, a row for each place to
go, with its state underneath: Branch, What's New, History (the latest event), Submodules (how many match their pins)
and Repair & Utilities (the repairs, the GitHub SSH key's backup and restore, the Comma Utility). That row asks to
restore the key when it is gone and a backup can bring it back (after an AGNOS update), and shows a running or
just-finished repair. Install backs the key up first when the update flashes AGNOS (lib/github_key_jobs.py).

It subclasses sunnypilot's panel and keeps its flows (the branch picker, Disable Updates with its reboot prompt,
upstream's uninstall prompt); it only draws them differently. What it shows is updater_view.panel_view, read once a
second by UpdaterReader. A tap on the failure reason shows the whole failure.
"""
import math
import subprocess
import time
from collections.abc import Callable
from dataclasses import dataclass

import raylib_nb as rl

from openpilot.bluepilot.system.updated import status as st
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import software_cards as sc
from openpilot.selfdrive.ui.bp.lib import software_icons as icons
from openpilot.selfdrive.ui.bp.lib import updater_view as uv
from openpilot.selfdrive.ui.bp.layouts.settings.history_dialog import HistoryDialog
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
from openpilot.selfdrive.ui.bp.widgets.confirm_dialog_bp import ConfirmDialogBP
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
SIDE_W = 700                # the right column: the rows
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
ROW_H, ROW_GAP = 132, 14
FACT_ROW_H, FACT_SIZE = 66, 40
FOOT_H = 92                 # the switch and Uninstall
UNINSTALL_W = 260
SWITCH_W, SWITCH_H = 104, 56
BAR_H = 16
SWEEP_S = 1.6
UPDATED_TIMEOUT = 10.0      # as upstream's panel: how long a press waits for updated to answer
STOCK_TITLE = "openpilot.system.updated.updated"

BRANCH, NOTES, UNINSTALL, UPDATES = "branch", "notes", "uninstall", "updates"
CHECK, HISTORY, COMMITS = "check", "history", "commits"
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


@dataclass(frozen=True)
class Row:
  name: str
  icon: str
  title: str
  value: str
  tone: str
  action: Callable[[], None]
  enabled: bool


class SoftwareLayoutBP(SoftwareLayoutSP):
  def __init__(self):
    super().__init__()
    self._reader = UpdaterReader(ui_state.params)
    self._view = uv.panel_view(hc.UpdaterParams(), None, [], None, False, st.wall_time(), "never")
    self._waiting_since = 0.0
    self._advanced = False
    self._key = kj.github_key_jobs.state()
    self._repairs = sc.RepairReader()
    # what a tap can hit, as drawn last frame: (name, rect, action); the names are for the tests
    self._targets: list[tuple[str, rl.Rectangle, Callable[[], None]]] = []

  # -- state --------------------------------------------------------------------------------------------------------

  def show_event(self):
    super().show_event()
    self._reader.force()
    self._repairs.force()

  def _waiting(self) -> bool:
    s, p = self._reader.status, self._reader.params
    busy = p.updater_state != "idle" or (s is not None and s.phase in st.WORK_PHASES and s.phase != st.PREPARING)
    if self._waiting_since and (busy or time.monotonic() - self._waiting_since > UPDATED_TIMEOUT):
      self._waiting_since = 0.0
    return bool(self._waiting_since)

  def _update_state(self):
    # not super()'s: upstream's reads the params every frame for list rows this panel doesn't draw
    if self.is_visible:
      self._repairs.poll(ui_state.is_offroad())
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

  def _commits(self) -> None:
    gui_app.push_widget(HistoryDialog())

  def _utilities(self) -> None:
    gui_app.push_widget(UtilitiesDialog())

  def _notes(self) -> None:
    gui_app.push_widget(ConfirmDialogBP(self._view.notes or tr("No release notes."), tr("OK"), cancel_text=""))

  def _error(self) -> None:
    gui_app.push_widget(ConfirmDialogBP(self._view.error, tr("OK"), cancel_text=""))

  def _toggle_updates(self) -> None:
    """sunnypilot's Disable Updates, with its reboot prompt."""
    if not ui_state.is_offroad():
      return
    self.disable_updates_toggle.action_item.set_state(not self._reader.params.disabled)
    self._on_disable_updates_toggled(not self._reader.params.disabled)

  def _handle_reboot(self, result: DialogResult) -> None:
    super()._handle_reboot(result if ui_state.is_offroad() else DialogResult.CANCEL)

  def _rows(self) -> list[Row]:
    """The rows beside the build: what each opens, with its state underneath."""
    v, offroad = self._view, not ui_state.is_onroad()
    facts = {f.label: f for f in v.facts}
    branch = facts["Branch"].value if "Branch" in facts else ""
    nxt = facts.get("Next branch")
    rows = [Row(BRANCH, icons.BRANCH, tr("Branch"), tr("Next: {}").format(nxt.value) if nxt else branch,
                hc.INFO if nxt else hc.IDLE, self._on_select_branch, offroad)]
    if v.notes:
      rows.append(Row(NOTES, icons.NOTES, tr("What's New"), tr("Release notes"), hc.IDLE, self._notes, True))
    if v.history:
      latest = v.history[0]
      rows.append(Row(HISTORY, icons.HISTORY, tr("Update log"), f"{tr(latest.title)}, {latest.when}", hc.IDLE, self._history, True))
    else:
      rows.append(Row(HISTORY, icons.HISTORY, tr("Update log"), tr("Nothing yet"), hc.IDLE, self._history, False))
    rows.append(Row(COMMITS, icons.BRANCH, tr("History"), tr("Check out an earlier commit"), hc.IDLE, self._commits, True))
    text, tone = sc.submodule_summary(self._repairs.data.modules)
    rows.append(Row(SUBMODULES, icons.SUBMODULES, tr("Submodules"), text, tone, self._submodules, offroad))
    status = sc.repair_status(self._repairs.data.repair_job, st.wall_time())
    if self._key.needs_restore:
      value, tone = tr("Restore the GitHub SSH key"), hc.WORK
    elif status is not None:
      value, tone = status
    else:
      value, tone = tr("Reset, rebuild, SSH key"), hc.IDLE
    rows.append(Row(UTILITIES, icons.REPAIR, tr("Repair & Utilities"), value, tone, self._utilities, True))
    return rows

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
    v = self._view
    content_w = rect.width - 2 * PAD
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
    self._draw_hero(rl.Rectangle(rect.x, rect.y, rect.width, hero_h), button_w, check_w, inline)

    body_y = rect.y + hero_h + GAP
    body_h = rect.y + rect.height - body_y
    side_w = min(SIDE_W, rect.width * 0.45)
    left_w = rect.width - side_w - GAP
    self._draw_facts(rl.Rectangle(rect.x, body_y, left_w, body_h))
    self._draw_rows(self._rows(), rl.Rectangle(rect.x + left_w + GAP, body_y, side_w, body_h))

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
    """The installed build as a heading, then each fact as a line (the branch is on its row), then the switch for
    automatic updates (advanced controls) and Uninstall."""
    sc.card(rect)
    x, y = rect.x + PAD, rect.y + PAD
    w = rect.width - 2 * PAD
    installed, *facts = self._view.facts
    facts = [f for f in facts if f.label != "Branch"]
    _text(fit(_font(), tr(installed.label), LABEL_SIZE, w), x, y, LABEL_SIZE, DIM)
    y += LABEL_SIZE * FONT_SCALE + 4
    _text(fit(_font(FontWeight.BOLD), installed.value, HEADER_SIZE, w), x, y, HEADER_SIZE, rl.WHITE, FontWeight.BOLD)
    y += HEADER_SIZE * FONT_SCALE + GAP / 2

    bottom_y = rect.y + rect.height - PAD - FOOT_H
    line_h = min(FACT_ROW_H, (bottom_y - GAP / 2 - y) / max(len(facts), 1))
    size = min(FACT_SIZE, max(1, int(line_h / FONT_SCALE) - 8))
    medium, semi = _font(), _font(FontWeight.SEMI_BOLD)
    for i, fact in enumerate(facts):
      fy = y + i * line_h
      rl.draw_line_ex(rl.Vector2(x, fy), rl.Vector2(x + w, fy), 2, sc.DIVIDER)
      label = fit(medium, tr(fact.label), size, w * 0.45)
      value = fit(semi, fact.value, size, w * 0.55 - GAP)
      measured = measure_text_cached(semi, value, size)
      ty = fy + (line_h - size * FONT_SCALE) / 2
      _text(label, x, ty, size, DIM)
      _text(value, x + w - measured.x, ty, size, rl.WHITE if fact.tone == hc.IDLE else TONES[fact.tone], FontWeight.SEMI_BOLD)

    uninstall_w = max(UNINSTALL_W, measure_text_cached(semi, tr("Uninstall"), ACTION_SIZE).x + 2 * BUTTON_PAD_X)
    uninstall = rl.Rectangle(x + w - uninstall_w, bottom_y, uninstall_w, FOOT_H)
    sc.button(uninstall, tr("Uninstall"), True, self._down(uninstall), "danger", ACTION_SIZE)
    self._targets.append((UNINSTALL, uninstall, self._on_uninstall))
    if self._advanced:
      self._draw_updates_switch(rl.Rectangle(x, bottom_y, uninstall.x - GAP - x, FOOT_H))

  def _draw_updates_switch(self, rect: rl.Rectangle) -> None:
    on, enabled = not self._reader.params.disabled, ui_state.is_offroad()
    track = rl.Rectangle(rect.x, rect.y + (rect.height - SWITCH_H) / 2, SWITCH_W, SWITCH_H)
    color = TONES[hc.GOOD] if on else TRACK
    sc.card(track, color if enabled else tint(color, 90), SWITCH_H / 2)
    knob = SWITCH_H - 12
    kx = track.x + track.width - 6 - knob if on else track.x + 6
    rl.draw_circle_v(rl.Vector2(kx + knob / 2, track.y + SWITCH_H / 2), knob / 2, rl.WHITE)
    label_x = track.x + track.width + 20
    _text(fit(_font(), tr("Automatic updates"), LABEL_SIZE, rect.x + rect.width - label_x), label_x,
          rect.y + (rect.height - LABEL_SIZE * FONT_SCALE) / 2, LABEL_SIZE, MUTED if enabled else DIM)
    if enabled:
      self._targets.append((UPDATES, rect, self._toggle_updates))

  def _draw_rows(self, rows: list[Row], rect: rl.Rectangle) -> None:
    row_h = min(ROW_H, (rect.height - (len(rows) - 1) * ROW_GAP) / max(len(rows), 1))
    for i, row in enumerate(rows):
      r = rl.Rectangle(rect.x, rect.y + i * (row_h + ROW_GAP), rect.width, row_h)
      sc.nav_row(r, row.icon, row.title, row.value, row.tone, row.enabled, row.enabled and self._down(r))
      if row.enabled:
        self._targets.append((row.name, r, row.action))
