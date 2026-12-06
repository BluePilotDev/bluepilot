"""
BluePilot: the comma four Software panel. Upstream's (version, check for update, install, branch, uninstall) with a
status card after the version: what the updater is doing with the step's progress, or how this build stands against
origin, or the last failure's reason. A tap on it opens the history. A restart updater button sits before uninstall.

The card shows updater_view.panel_view, read once a second by UpdaterReader, as the comma 3X panel does.
"""
import subprocess
import time
from collections.abc import Callable

import raylib_nb as rl

from openpilot.bluepilot.system.updated import status as st
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import updater_view as uv
from openpilot.selfdrive.ui.bp.lib.comma_utility import DownloadState, comma_utility
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit
from openpilot.selfdrive.ui.bp.lib.updater_reader import UpdaterReader
from openpilot.selfdrive.ui.layouts.settings.software import time_ago
from openpilot.selfdrive.ui.mici.layouts.settings.software import SoftwareLayoutMici
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller import NavScroller
from bluepilot.ui.lib.colors import BPColors

CARD_W, CARD_H = 402, 180
CARD_BG = rl.Color(255, 255, 255, 20)
CARD_PRESSED = rl.Color(255, 255, 255, 40)
TRACK = rl.Color(255, 255, 255, 30)
MUTED = rl.Color(255, 255, 255, 150)
TONES = {
  hc.GOOD: rl.Color(80, 211, 50, 255),
  hc.INFO: BPColors.ACCENT,
  hc.WORK: rl.Color(255, 176, 32, 255),
  hc.BAD: rl.Color(234, 70, 70, 255),
  hc.IDLE: rl.Color(170, 170, 170, 255),
}
PAD = 22
TITLE_SIZE = 44
TEXT_SIZE = 32
BAR_H = 10
SWEEP_S = 1.6
STOCK_TITLE = "openpilot.system.updated.updated"


class UpdaterStatusMici(Widget):
  """The updater's state as a card in the Software panel's row; a tap opens the history."""

  def __init__(self, on_open: Callable[[], None] | None = None):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, CARD_W, CARD_H))
    self._reader = UpdaterReader(ui_state.params)
    self._view = uv.panel_view(hc.UpdaterParams(), None, [], None, False, st.wall_time(), "never")
    self._title, self._detail = self._words(self._view, "never")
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
      detail = next((f.value for f in v.facts if f.label == "Origin"), "") or f"checked {checked}"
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
    checked = time_ago(self._reader.params.last_update)
    self._view = self._reader.view(False, checked, onroad=ui_state.started)
    self._title, self._detail = self._words(self._view, checked)

  def _render(self, rect: rl.Rectangle):
    v = self._view
    rl.draw_rectangle_rounded(rect, 0.25, 12, CARD_PRESSED if self.is_pressed else CARD_BG)
    tone = TONES[v.tone]
    x, w = rect.x + PAD, rect.width - 2 * PAD
    bold = gui_app.font(FontWeight.BOLD)
    medium = gui_app.font(FontWeight.MEDIUM)
    rl.draw_circle(int(x + 10), int(rect.y + PAD + TITLE_SIZE / 2), 10, tone)
    rl.draw_text_ex(bold, fit(bold, self._title, TITLE_SIZE, w - 32), rl.Vector2(x + 32, rect.y + PAD), TITLE_SIZE, 0,
                    rl.WHITE)
    lines = wrap_text(medium, self._detail, TEXT_SIZE, int(w))[:2]
    for i, line in enumerate(lines):
      rl.draw_text_ex(medium, fit(medium, line, TEXT_SIZE, w), rl.Vector2(x, rect.y + PAD + TITLE_SIZE + 10 + i * 38),
                      TEXT_SIZE, 0, TONES[hc.BAD] if v.tone == hc.BAD else MUTED)
    if v.progress is not None:
      bar = rl.Rectangle(x, rect.y + rect.height - PAD - BAR_H, w, BAR_H)
      rl.draw_rectangle_rounded(bar, 1.0, 8, TRACK)
      f = v.progress.fraction
      if f is None:
        seg = w * 0.3
        sx = x + (w - seg) * ((time.monotonic() % SWEEP_S) / SWEEP_S)
        rl.draw_rectangle_rounded(rl.Rectangle(sx, bar.y, seg, BAR_H), 1.0, 8, tone)
      elif f > 0:
        rl.draw_rectangle_rounded(rl.Rectangle(x, bar.y, max(BAR_H, w * f), BAR_H), 1.0, 8, tone)


class UpdaterHistoryMici(NavScroller):
  """The updater's history, newest first: what happened, then when and the detail."""

  def __init__(self, rows: tuple[uv.HistoryRow, ...]):
    super().__init__()
    if not rows:
      self._scroller.add_widgets([BigButton("no history yet", "updates found, downloaded and installed show here")])
      return
    self._scroller.add_widgets([BigButton(r.title.lower(), f"{r.when}, {r.detail}" if r.detail else r.when, scroll=True)
                                for r in rows])


class SoftwareLayoutMiciBP(SoftwareLayoutMici):
  def __init__(self):
    super().__init__()
    self._status = UpdaterStatusMici(self._open_history)
    restart = BigButton("restart updater", "", gui_app.texture("icons_mici/settings/device/reboot.png", 64, 64))
    restart.set_click_callback(self._restart)
    restart.set_enabled(lambda: ui_state.is_offroad() and not self._status.disabled)
    self._utility_button = BigButton(tr("Comma Utility"), tr("Download to /data"))
    self._utility_button.set_click_callback(comma_utility.start)
    self._utility_button.set_enabled(comma_utility.can_start)
    items = self._scroller._items.copy()
    items.insert(1, self._status)                # after the version
    items[-1:-1] = [restart, self._utility_button]  # before uninstall
    self._scroller._items.clear()
    for item in items:
      self._scroller.add_widget(item)

  def _update_state(self):
    super()._update_state()
    value = {
      DownloadState.READY: tr("Download to /data"),
      DownloadState.DOWNLOADING: tr("Downloading…"),
      DownloadState.SAVED: tr("Saved to /data"),
      DownloadState.FAILED: tr("Failed. Tap to retry."),
    }[comma_utility.state]
    if self._utility_button.get_value() != value:
      self._utility_button.set_value(value)

  def _open_history(self) -> None:
    gui_app.push_widget(UpdaterHistoryMici(self._status.history))

  def _restart(self) -> None:
    self._status.force()
    subprocess.run(["pkill", "-TERM", "-f", STOCK_TITLE], check=False)  # the manager starts it again
