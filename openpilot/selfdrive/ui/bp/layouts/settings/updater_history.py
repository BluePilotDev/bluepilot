"""
BluePilot: the updater's full history on the comma 3X, full screen, opened from the Software panel's History card.

Left: what the history holds, by kind (installed, downloaded, found, failures...), with how many and when the last
was, and the last failure in full. Right: every event the updater kept (status.HISTORY_LEN), newest first, each with
how long ago, its exact time (UTC, as the device's clock and logs keep it) and its detail unshortened, on a timeline.

It reads the history itself, once a second (UpdaterReader), so it stays current while open. What it shows is
updater_view.history_entries and history_tally.
"""
import raylib_nb as rl

from openpilot.bluepilot.system.updated import status as st
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import updater_view as uv
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit
from openpilot.selfdrive.ui.bp.lib.updater_reader import UpdaterReader
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.scroll_panel import GuiScrollPanel
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget
from bluepilot.ui.lib.colors import BPColors

CARD = rl.Color(21, 21, 21, 255)
RAIL = rl.Color(60, 60, 60, 255)
DIM = rl.Color(150, 150, 150, 255)
MUTED = rl.Color(200, 200, 200, 255)
TONES = {
  hc.GOOD: rl.Color(80, 211, 50, 255),
  hc.INFO: BPColors.ACCENT,
  hc.WORK: rl.Color(255, 176, 32, 255),
  hc.BAD: rl.Color(234, 70, 70, 255),
  hc.IDLE: rl.Color(170, 170, 170, 255),
}

HEADER_H = 110
MARGIN = 40
GAP = 30
PAD = 36
RADIUS = 28
SUMMARY_W = 720
TITLE_SIZE = 64
HEADER_SIZE = 48
ENTRY_SIZE = 46     # an event's title
TEXT_SIZE = 40      # its time, its detail
COUNT_SIZE = 52
DOT_R = 12
RAIL_X = 22         # the timeline's line, from the card's padded edge
TEXT_X = 60         # an event's text, from the same edge
ENTRY_GAP = 34
TALLY_H = 74        # one kind per line: label, when the last was, how many
CLOSE_R = 40


def _font(weight: FontWeight = FontWeight.MEDIUM) -> rl.Font:
  return gui_app.font(weight)


def _text(text: str, x: float, y: float, size: int, color: rl.Color, weight: FontWeight = FontWeight.MEDIUM) -> None:
  rl.draw_text_ex(_font(weight), text, rl.Vector2(x, y), size, 0, color)


def _card(rect: rl.Rectangle) -> None:
  rl.draw_rectangle_rounded(rect, min(1.0, 2 * RADIUS / max(min(rect.width, rect.height), 1)), 12, CARD)


def _line_h(size: int) -> float:
  return size * FONT_SCALE


class UpdaterHistoryDialog(Widget):
  def __init__(self):
    super().__init__()
    self._reader = UpdaterReader(ui_state.params)
    self._entries: tuple[uv.HistoryEntry, ...] = ()
    self._tally: tuple[uv.HistoryTally, ...] = ()
    self._error = ""
    self._scroll = GuiScrollPanel()
    # each entry's detail, wrapped to the timeline's width, and the timeline's height: laid out once per (entries, width)
    self._laid_out: tuple[tuple[uv.HistoryEntry, ...], int] | None = None
    self._details: list[list[str]] = []
    self._content_h = 0.0
    self._close_rect = rl.Rectangle(0, 0, 0, 0)

  def show_event(self):
    super().show_event()
    self._reader.force()
    self._scroll.set_offset(0)

  def _update_state(self):
    if not self._reader.due():
      return
    self._reader.read(ui_state.sm)
    now = st.wall_time()
    self._entries = uv.history_entries(self._reader.history, now)
    self._tally = uv.history_tally(self._reader.history, now)
    s = self._reader.status
    self._error = ((s.error.get("text", "") if s is not None and s.error else "") or "").strip()

  def _close(self) -> None:
    gui_app.pop_widget()

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    if rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), self._close_rect):
      self._close()

  # -- drawing ------------------------------------------------------------------------------------------------------

  def _render(self, rect: rl.Rectangle):
    rl.draw_rectangle_rec(rect, rl.BLACK)
    self._draw_header(rl.Rectangle(rect.x, rect.y, rect.width, HEADER_H))
    body = rl.Rectangle(rect.x + MARGIN, rect.y + HEADER_H + MARGIN / 2, rect.width - 2 * MARGIN,
                        rect.height - HEADER_H - MARGIN * 1.5)
    summary_w = min(SUMMARY_W, body.width * 0.4)
    self._draw_summary(rl.Rectangle(body.x, body.y, summary_w, body.height))
    self._draw_timeline(rl.Rectangle(body.x + summary_w + GAP, body.y, body.width - summary_w - GAP, body.height))

  def _draw_header(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rec(rect, BPColors.CHANGES_HEADER_BG)
    # close: a white circle with a dark X, its tap area larger than it
    tap = CLOSE_R * 2 + 30
    self._close_rect = rl.Rectangle(rect.x + 15, rect.y + (rect.height - tap) / 2, tap, tap)
    cx, cy = int(self._close_rect.x + tap / 2), int(self._close_rect.y + tap / 2)
    pos = gui_app.last_mouse_event.pos
    down = self.is_pressed and rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), self._close_rect)
    rl.draw_circle(cx, cy, CLOSE_R, rl.Color(180, 180, 180, 255) if down else rl.WHITE)
    for dx in (-18, 18):
      rl.draw_line_ex(rl.Vector2(cx - dx, cy - 18), rl.Vector2(cx + dx, cy + 18), 5, BPColors.CHANGES_HEADER_BG)

    title = tr("Update History")
    size = measure_text_cached(_font(FontWeight.SEMI_BOLD), title, TITLE_SIZE)
    _text(title, rect.x + (rect.width - size.x) / 2, rect.y + (rect.height - size.y) / 2, TITLE_SIZE, rl.WHITE,
          FontWeight.SEMI_BOLD)
    n = len(self._entries)
    count = "" if not n else f"the last {n} events" if n >= st.HISTORY_LEN else f"{n} event{'' if n == 1 else 's'}"
    size = measure_text_cached(_font(), count, TEXT_SIZE)
    _text(count, rect.x + rect.width - MARGIN - size.x, rect.y + (rect.height - size.y) / 2, TEXT_SIZE, DIM)

  def _draw_summary(self, rect: rl.Rectangle) -> None:
    _card(rect)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    bottom = rect.y + rect.height - PAD
    _text(tr("Summary"), x, y, HEADER_SIZE, rl.WHITE, FontWeight.BOLD)
    y += HEADER_SIZE + 24
    if not self._tally:
      for line in wrap_text(_font(), tr("Nothing yet."), TEXT_SIZE, int(w)):
        _text(line, x, y, TEXT_SIZE, DIM)
        y += _line_h(TEXT_SIZE)
    # the counts share a right-aligned column, the times one left of it
    count_w = max((measure_text_cached(_font(FontWeight.BOLD), str(t.count), COUNT_SIZE).x for t in self._tally),
                  default=0)
    when_w = max((measure_text_cached(_font(), t.last, TEXT_SIZE).x for t in self._tally), default=0)
    for t in self._tally:
      if y + TALLY_H > bottom:
        break
      tone = TONES[t.tone]
      rl.draw_circle(int(x + DOT_R), int(y + ENTRY_SIZE / 2 + 4), DOT_R, tone)
      count = str(t.count)
      cw = measure_text_cached(_font(FontWeight.BOLD), count, COUNT_SIZE).x
      _text(count, x + w - cw, y - (COUNT_SIZE - ENTRY_SIZE) / 2, COUNT_SIZE, tone, FontWeight.BOLD)
      lw = measure_text_cached(_font(), t.last, TEXT_SIZE).x
      when_x = x + w - count_w - 28 - lw
      _text(t.last, when_x, y + (ENTRY_SIZE - TEXT_SIZE) / 2 + 2, TEXT_SIZE, DIM)
      _text(fit(_font(FontWeight.SEMI_BOLD), tr(t.label), ENTRY_SIZE, w - 44 - count_w - when_w - 56), x + 44, y,
            ENTRY_SIZE, rl.WHITE, FontWeight.SEMI_BOLD)
      y += TALLY_H

    # the last failure in full, as much as the card holds
    if self._error and y + HEADER_SIZE + 24 + _line_h(TEXT_SIZE) <= bottom:
      y += 10
      rl.draw_line_ex(rl.Vector2(x, y), rl.Vector2(x + w, y), 2, RAIL)
      y += 24
      _text(tr("Last failure"), x, y, ENTRY_SIZE, TONES[hc.BAD], FontWeight.SEMI_BOLD)
      y += ENTRY_SIZE + 14
      lines = [ln for para in self._error.splitlines() if para.strip()
               for ln in wrap_text(_font(), para.strip(), TEXT_SIZE, int(w))]
      room = max(0, int((bottom - y) // _line_h(TEXT_SIZE)))
      if len(lines) > room > 0:
        lines = lines[:room - 1] + [fit(_font(), lines[room - 1] + " ...", TEXT_SIZE, w)]
      for line in lines[:room]:
        _text(line, x, y, TEXT_SIZE, MUTED)
        y += _line_h(TEXT_SIZE)

  def _lay_out(self, text_w: int) -> None:
    """Each entry's detail wrapped to the timeline's width, and the timeline's height: once per entries and width."""
    if self._laid_out == (self._entries, text_w):
      return
    self._laid_out = (self._entries, text_w)
    self._details = [wrap_text(_font(), e.detail, TEXT_SIZE, text_w) if e.detail else [] for e in self._entries]
    self._content_h = sum(self._entry_h(d) + ENTRY_GAP for d in self._details)

  @staticmethod
  def _entry_h(detail: list[str]) -> float:
    return ENTRY_SIZE * FONT_SCALE + 6 + _line_h(TEXT_SIZE) + len(detail) * _line_h(TEXT_SIZE)

  def _draw_timeline(self, rect: rl.Rectangle) -> None:
    _card(rect)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    if not self._entries:
      for i, line in enumerate(wrap_text(_font(), tr(uv.HISTORY_EMPTY), TEXT_SIZE, int(w))):
        _text(line, x, rect.y + PAD + i * _line_h(TEXT_SIZE), TEXT_SIZE, DIM)
      return
    text_w = int(w - TEXT_X)
    self._lay_out(text_w)
    view = rl.Rectangle(rect.x, rect.y + PAD / 2, rect.width, rect.height - PAD)
    offset = self._scroll.update(view, rl.Rectangle(view.x, view.y, view.width, self._content_h + PAD))

    rl.begin_scissor_mode(int(view.x), int(view.y), int(view.width), int(view.height))
    y = view.y + PAD / 2 + offset
    for i, (e, detail) in enumerate(zip(self._entries, self._details, strict=True)):
      h = self._entry_h(detail)
      if y > view.y + view.height:
        break
      if y + h + ENTRY_GAP >= view.y:
        dot_y = y + ENTRY_SIZE / 2 + 4
        if i < len(self._entries) - 1:  # the line down to the next event
          rl.draw_line_ex(rl.Vector2(x + RAIL_X, dot_y), rl.Vector2(x + RAIL_X, y + h + ENTRY_GAP + ENTRY_SIZE / 2 + 4),
                          4, RAIL)
        rl.draw_circle(int(x + RAIL_X), int(dot_y), DOT_R, TONES[e.tone])
        when_w = measure_text_cached(_font(), e.when, TEXT_SIZE).x
        _text(fit(_font(FontWeight.SEMI_BOLD), tr(e.title), ENTRY_SIZE, text_w - when_w - 30), x + TEXT_X, y,
              ENTRY_SIZE, rl.WHITE, FontWeight.SEMI_BOLD)
        _text(e.when, x + w - when_w, y + (ENTRY_SIZE - TEXT_SIZE) / 2, TEXT_SIZE, DIM)
        ty = y + ENTRY_SIZE * FONT_SCALE + 6
        _text(e.stamp or tr("time unknown"), x + TEXT_X, ty, TEXT_SIZE, DIM)
        for line in detail:
          ty += _line_h(TEXT_SIZE)
          _text(line, x + TEXT_X, ty, TEXT_SIZE, MUTED)
      y += h + ENTRY_GAP
    rl.end_scissor_mode()
