"""
BluePilot: the comma four Software panel. Upstream's (version, check for update, install, branch, uninstall) with a
status card after the version: what the updater is doing with the step's progress, or how this build stands against
origin, or the last failure's reason. A tap on it opens the updater's history. History (earlier commits, history_mici.py),
submodules and repair & tools sit before uninstall: submodules opens a page per submodule with a sync (repair_mici.py); repair & tools opens the repairs, the
GitHub SSH key's backup and restore and the Comma Utility download (utilities_mici.py), and reads "restore ssh key"
when the key is gone and a backup can bring it back, or a repair's state. Install now backs the key up first when the
update flashes AGNOS.

The card shows updater_view.panel_view, read once a second by UpdaterReader, as the comma 3X panel does.
"""
import time
from collections.abc import Callable

import raylib_nb as rl

from openpilot.bluepilot.system.updated import status as st
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import updater_view as uv
from openpilot.selfdrive.ui.bp.lib import github_key_jobs as kj
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit
from openpilot.selfdrive.ui.bp.lib.updater_draw import TONES, draw_badge
from openpilot.selfdrive.ui.bp.lib.updater_reader import UpdaterReader
from openpilot.selfdrive.ui.bp.lib import software_cards as sc
from openpilot.selfdrive.ui.bp.mici.layouts.settings import repair_mici as rm
from openpilot.selfdrive.ui.bp.mici.layouts.settings.history_mici import HistoryMici
from openpilot.selfdrive.ui.bp.mici.layouts.settings.utilities_mici import InstallUpdateButtonBP, UtilitiesMici
from openpilot.selfdrive.ui.mici.layouts.settings.software import (InstallUpdateButton, SoftwareInfoLayoutMici,
                                                                   SoftwareLayoutMici)
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller import NavScroller

CARD_W, CARD_H = 402, 180
CARD_BG = rl.Color(255, 255, 255, 20)
CARD_PRESSED = rl.Color(255, 255, 255, 40)
TRACK = rl.Color(255, 255, 255, 30)
MUTED = rl.Color(255, 255, 255, 150)
PAD = 22
BADGE_SIZE, BADGE_H = 32, 50
TEXT_SIZE = 32
BAR_H = 10
SWEEP_S = 1.6


class UpdaterStatusMici(Widget):
  """The updater's state as a card in the Software panel's row; a tap opens the history."""

  def __init__(self, on_open: Callable[[], None] | None = None):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, CARD_W, CARD_H))
    self._reader = UpdaterReader(ui_state.params)
    self._view = uv.panel_view(hc.UpdaterParams(), None, [], None, False, st.wall_time(), "never")
    self._title, self._detail = self._words(self._view, "Never")
    self.set_click_callback(on_open)

  @property
  def disabled(self) -> bool:
    """Automatic updates are off (Disable Updates), as of the last read."""
    return self._reader.params.disabled

  def force(self) -> None:
    self._reader.force()

  @staticmethod
  def _words(v: uv.PanelView, checked: str) -> tuple[str, str]:
    """The card's title and its detail: the step with its progress, the reason, how this build stands against origin, or
    when it last checked."""
    title = v.title
    detail = v.progress.text if v.progress is not None and v.progress.text else v.detail
    if not detail:
      detail = next((f.value for f in v.facts if f.label == "Origin"), "") or f"Last check: {checked}"
    return title, detail

  @property
  def history(self) -> tuple[uv.HistoryRow, ...]:
    return self._view.history

  def show_event(self):
    super().show_event()
    self._reader.force()

  def _update_state(self):
    if not self._reader.due():
      return
    self._reader.read(ui_state.sm)
    now = st.wall_time()
    checked = uv.last_check(self._reader.params.last_update, now)
    self._view = self._reader.view(False, checked, onroad=ui_state.started, now=now)
    self._title, self._detail = self._words(self._view, checked)

  def _render(self, rect: rl.Rectangle):
    v = self._view
    rl.draw_rectangle_rounded(rect, 0.25, 12, CARD_PRESSED if self.is_pressed else CARD_BG)
    tone = TONES[v.tone]
    x, w = rect.x + PAD, rect.width - 2 * PAD
    medium = gui_app.font(FontWeight.MEDIUM)
    draw_badge(tr(self._title), v.tone, rl.Rectangle(x, rect.y + PAD, w, BADGE_H), BADGE_SIZE)
    lines = wrap_text(medium, self._detail, TEXT_SIZE, int(w))[:2]
    for i, line in enumerate(lines):
      rl.draw_text_ex(medium, fit(medium, line, TEXT_SIZE, w), rl.Vector2(x, rect.y + PAD + BADGE_H + 8 + i * 38),
                      TEXT_SIZE, 0, TONES[hc.BAD] if v.tone == hc.BAD else MUTED)
    if v.progress is not None:
      bar = rl.Rectangle(x, rect.y + rect.height - 10 - BAR_H, w, BAR_H)
      rl.draw_rectangle_rounded(bar, 1.0, 8, TRACK)
      f = v.progress.fraction
      if f is None:
        seg = w * 0.3
        sx = x + (w - seg) * ((time.monotonic() % SWEEP_S) / SWEEP_S)
        rl.draw_rectangle_rounded(rl.Rectangle(sx, bar.y, seg, BAR_H), 1.0, 8, tone)
      elif f > 0:
        rl.draw_rectangle_rounded(rl.Rectangle(x, bar.y, max(BAR_H, w * f), BAR_H), 1.0, 8, tone)


class SoftwareInfoLayoutMiciBP(SoftwareInfoLayoutMici):
  """Upstream's version card with BluePilot's version (BPVERSION): updated's description and the Version param carry
  sunnypilot's."""

  def _update_state(self):
    super()._update_state()
    version = hc.bp_version()
    if not version:
      return
    _, _, _, date = hc.version_parts(ui_state.params.get("UpdaterCurrentDescription") or "")
    text = f"{version} ({date})" if date else version
    if self.subtext1.text != text:
      self.subtext1.set_text(text)


class UpdaterHistoryMici(NavScroller):
  """The updater's history, newest first: what happened, then when and the detail."""

  def __init__(self, rows: tuple[uv.HistoryRow, ...]):
    super().__init__()
    if not rows:
      self._scroller.add_widgets([BigButton(tr(uv.HISTORY_EMPTY), "")])
      return
    self._scroller.add_widgets([BigButton(tr(r.title), uv.DETAIL_SEPARATOR.join((r.when, *r.detail.splitlines())), scroll=True)
                                for r in rows])


class SoftwareLayoutMiciBP(SoftwareLayoutMici):
  def __init__(self):
    super().__init__()
    self._status = UpdaterStatusMici(self._open_history)
    self._repairs = sc.RepairReader()
    self._history_button = BigButton(tr("history"), tr("earlier commits"))
    self._history_button.set_click_callback(lambda: gui_app.push_widget(HistoryMici()))
    self._submodules_button = BigButton(tr("submodules"), "")
    self._submodules_button.set_click_callback(lambda: gui_app.push_widget(rm.SubmodulesMici()))
    self._utility_button = BigButton(tr("repair & tools"), tr("reset, rebuild, key"))
    self._utility_button.set_click_callback(lambda: gui_app.push_widget(UtilitiesMici()))
    items = [InstallUpdateButtonBP() if isinstance(i, InstallUpdateButton) else
             SoftwareInfoLayoutMiciBP() if type(i) is SoftwareInfoLayoutMici else i for i in self._scroller._items]
    items.insert(1, self._status)                # after the version
    items[-1:-1] = [self._history_button, self._submodules_button, self._utility_button]  # before uninstall
    self._scroller._items.clear()
    for item in items:
      self._scroller.add_widget(item)

  def show_event(self):
    super().show_event()
    self._repairs.force()

  def _update_state(self):
    super()._update_state()
    if self.is_visible:
      self._repairs.poll(ui_state.is_offroad())
    data = self._repairs.data
    value = rm.summary(data, kj.github_key_jobs.state().needs_restore, st.wall_time())
    if self._utility_button.get_value() != value:
      self._utility_button.set_value(value)
    value = rm.submodule_value(data.modules, data.sync_job)
    if self._submodules_button.get_value() != value:
      self._submodules_button.set_value(value)

  def _open_history(self) -> None:
    gui_app.push_widget(UpdaterHistoryMici(self._status.history))
