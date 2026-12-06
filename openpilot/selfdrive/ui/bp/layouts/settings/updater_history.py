"""Full-screen update history on the comma 3X, from newest to oldest."""
import raylib_nb as rl

from openpilot.bluepilot.system.updated import status as st
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import updater_view as uv
from openpilot.selfdrive.ui.bp.lib.updater_draw import draw_badge
from openpilot.selfdrive.ui.bp.lib.updater_reader import UpdaterReader
from openpilot.selfdrive.ui.bp.widgets.fullscreen_page import FullscreenPage, HEADER_PAD
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.scroll_panel import GuiScrollPanel
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text

CARD = rl.Color(21, 21, 21, 255)
DIVIDER = rl.Color(56, 56, 56, 255)
DIM = rl.Color(150, 150, 150, 255)
MUTED = rl.Color(200, 200, 200, 255)
PAD = 36
GAP = 32
TEXT_SIZE = 40
BADGE_SIZE, BADGE_H = 36, 60
ROW_PAD = 18


def _text(text: str, x: float, y: float, size: int, color: rl.Color, weight: FontWeight = FontWeight.MEDIUM) -> None:
  rl.draw_text_ex(gui_app.font(weight), text, rl.Vector2(x, y), size, 0, color)


def _lines(text: str, width: int) -> list[str]:
  return [line for para in text.splitlines() if para.strip()
          for line in wrap_text(gui_app.font(FontWeight.MEDIUM), para.strip(), TEXT_SIZE, width)]


class UpdaterHistoryDialog(FullscreenPage):
  def __init__(self):
    super().__init__(tr("Update History"))
    self._reader = UpdaterReader(ui_state.params)
    self._entries: tuple[uv.HistoryRow, ...] = ()
    self._error = ""
    self._scroll = GuiScrollPanel()
    self._layout_key: tuple[tuple[uv.HistoryRow, ...], str, int, int] | None = None
    self._rows: list[tuple[uv.HistoryRow, list[str], float]] = []
    self._error_lines: list[str] = []
    self._content_h = 0.0

  def show_event(self):
    super().show_event()
    self._reader.force()
    self._scroll.set_offset(0)

  def _update_state(self):
    super()._update_state()
    if not self.is_visible or not self._reader.due():
      return
    self._reader.read(ui_state.sm)
    self._entries = uv.history_rows(self._reader.history, st.wall_time())
    s = self._reader.status
    self._error = (s.error.get("text", "") or "").strip() if s is not None and s.error else ""

  def _render_header_detail(self, rect: rl.Rectangle) -> None:
    n = len(self._entries)
    if n:
      count = f"{n} event{'' if n == 1 else 's'}"
      size = measure_text_cached(gui_app.font(FontWeight.MEDIUM), count, TEXT_SIZE)
      _text(count, rect.x + rect.width - HEADER_PAD - size.x, rect.y + (rect.height - size.y) / 2, TEXT_SIZE, DIM)

  def _lay_out(self, detail_w: int, width: int) -> None:
    key = (self._entries, self._error, detail_w, width)
    if key == self._layout_key:
      return
    self._layout_key = key
    self._rows = []
    for event in self._entries:
      detail = _lines(event.detail, detail_w)
      height = max(BADGE_H, len(detail) * TEXT_SIZE * FONT_SCALE) + 2 * ROW_PAD
      self._rows.append((event, detail, height))
    self._error_lines = _lines(self._error, width)
    self._content_h = 2 * ROW_PAD + sum(h for _, _, h in self._rows)
    if self._error_lines:
      self._content_h += BADGE_H + ROW_PAD + len(self._error_lines) * TEXT_SIZE * FONT_SCALE

  def _render_body(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rounded(rect, min(1.0, 56 / max(min(rect.width, rect.height), 1)), 12, CARD)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    if not self._entries and not self._error:
      _text(tr(uv.HISTORY_EMPTY), x, rect.y + PAD, TEXT_SIZE, DIM)
      return

    font = gui_app.font(FontWeight.MEDIUM)
    event_w = min(505, w * 0.3)
    date_w = max((measure_text_cached(font, e.stamp or tr("Time unknown"), TEXT_SIZE).x for e in self._entries), default=0)
    detail_x = x + event_w + GAP
    self._lay_out(int(w - event_w - date_w - 2 * GAP), int(w))
    view = rl.Rectangle(rect.x, rect.y + ROW_PAD, rect.width, rect.height - 2 * ROW_PAD)
    offset = self._scroll.update(view, rl.Rectangle(view.x, view.y, view.width, self._content_h))
    rl.begin_scissor_mode(int(view.x), int(view.y), int(view.width), int(view.height))
    bottom = view.y + view.height
    y = view.y + offset
    for i, (event, detail, height) in enumerate(self._rows):
      if y >= bottom:
        break
      if y + height > view.y:
        row_y = y + ROW_PAD
        draw_badge(tr(event.title), event.tone, rl.Rectangle(x, row_y, event_w, BADGE_H), BADGE_SIZE)
        date = event.stamp or tr("Time unknown")
        size = measure_text_cached(font, date, TEXT_SIZE)
        _text(date, x + w - size.x, row_y + (BADGE_H - size.y) / 2, TEXT_SIZE, DIM)
        detail_y = row_y + max(0, (BADGE_H - len(detail) * TEXT_SIZE * FONT_SCALE) / 2)
        for i, line in enumerate(detail):
          _text(line, detail_x, detail_y + i * TEXT_SIZE * FONT_SCALE, TEXT_SIZE, MUTED)
        if i < len(self._rows) - 1 or self._error_lines:
          line_y = y + height
          rl.draw_line_ex(rl.Vector2(x, line_y), rl.Vector2(x + w, line_y), 2, DIVIDER)
      y += height
    else:
      if self._error_lines and y < bottom:
        y += ROW_PAD
        draw_badge(tr("Last failure details"), hc.BAD, rl.Rectangle(x, y, w, BADGE_H), BADGE_SIZE)
        y += BADGE_H + ROW_PAD
        for i, line in enumerate(self._error_lines):
          ty = y + i * TEXT_SIZE * FONT_SCALE
          if view.y - TEXT_SIZE * FONT_SCALE < ty < bottom:
            _text(line, x, ty, TEXT_SIZE, MUTED)
    rl.end_scissor_mode()
