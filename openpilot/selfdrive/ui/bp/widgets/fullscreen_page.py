"""Shared fullscreen layout for BluePilot's update and changelog pages."""
from abc import abstractmethod
from collections.abc import Callable

import raylib_nb as rl

from bluepilot.ui.lib.colors import BPColors
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import tint
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

HEADER_H = 110
PAGE_MARGIN = 25
HEADER_PAD = 36


class _CloseButton(Widget):
  def _render(self, rect: rl.Rectangle) -> None:
    roundness = min(1.0, 48 / max(min(rect.width, rect.height), 1))
    rl.draw_rectangle_rounded(rect, roundness, 12, tint(rl.WHITE, 40 if self.is_pressed else 13))
    rl.draw_rectangle_rounded_lines_ex(rect, roundness, 12, 2, tint(rl.WHITE, 40))
    font = gui_app.font(FontWeight.BOLD)
    label = tr("Close")
    size = measure_text_cached(font, label, 48)
    rl.draw_text_ex(font, label, rl.Vector2(rect.x + (rect.width - size.x) / 2,
                                           rect.y + (rect.height - size.y) / 2), 48, 0, rl.WHITE)


class FullscreenPage(Widget):
  def __init__(self, title: str, on_close: Callable[[], None] | None = None):
    super().__init__()
    self._title = title
    self._on_close = on_close
    self._close = self._child(_CloseButton())
    self._close.set_click_callback(self._close_page)

  @property
  def covers_screen(self) -> bool:
    return True

  def _close_page(self) -> None:
    if self._on_close is not None:
      self._on_close()
    gui_app.pop_widget()

  def _update_state(self) -> None:
    if ui_state.is_onroad() and gui_app.get_active_widget() is self:
      self.set_visible(False)
      gui_app.pop_widget()

  def _render(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rec(rect, rl.BLACK)
    rl.draw_rectangle_rec(rl.Rectangle(rect.x, rect.y, rect.width, HEADER_H), BPColors.CHANGES_HEADER_BG)
    self._close.render(rl.Rectangle(rect.x + HEADER_PAD, rect.y + 12, 205, HEADER_H - 24))
    font = gui_app.font(FontWeight.SEMI_BOLD)
    size = measure_text_cached(font, self._title, 58)
    rl.draw_text_ex(font, self._title, rl.Vector2(rect.x + (rect.width - size.x) / 2,
                                                 rect.y + (HEADER_H - size.y) / 2), 58, 0, rl.WHITE)
    self._render_header_detail(rl.Rectangle(rect.x, rect.y, rect.width, HEADER_H))
    self._render_body(rl.Rectangle(rect.x + PAGE_MARGIN, rect.y + HEADER_H + PAGE_MARGIN,
                                   rect.width - 2 * PAGE_MARGIN, rect.height - HEADER_H - 2 * PAGE_MARGIN))

  def _render_header_detail(self, rect: rl.Rectangle) -> None:
    pass

  @abstractmethod
  def _render_body(self, rect: rl.Rectangle) -> None:
    pass
