"""
BluePilot TICI: the JetLink log, opened from the Big Model panel's button on a failure (big_model.py's notice). The
newest JetLink lines from the swaglog files (lib/jetlink_log.py), newest first, read on a thread when it opens so the
panel does not stall. Drag to scroll; Close goes back to the panel.

Text is 40 or larger, as the panel's. The lines are the device's own log text, so they are drawn as written.
"""
import threading

import raylib_nb as rl

from openpilot.selfdrive.ui.bp.lib import driving_models as dm
from openpilot.selfdrive.ui.bp.lib import jetlink_log
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import TONE_COLORS
from openpilot.system.ui.lib.application import FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.scroll_panel import GuiScrollPanel
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget

CARD = rl.Color(21, 21, 21, 255)
SUB = rl.Color(31, 31, 31, 255)
DIM = rl.Color(150, 150, 150, 255)
MUTED = rl.Color(200, 200, 200, 255)
SELECTED = rl.Color(70, 91, 234, 255)
RADIUS = 28

PAD = 28
TEXT_SIZE = 40
LINE_H = 48
TITLE_SIZE = 56
BUTTON_W, BUTTON_H = 280, 92
TITLE_H = 120


def _roundness(rect: rl.Rectangle, radius: float) -> float:
  return min(1.0, 2 * radius / max(min(rect.width, rect.height), 1))


class BigModelLogLayout(Widget):
  """The JetLink log, full panel: a title, the lines in a scrolling card, Close."""

  def __init__(self):
    super().__init__()
    self._scroll = GuiScrollPanel()
    self._entries: list[str] | None = None   # None while the swaglog is read
    self._note = ""
    self._wrapped: list[tuple[str, rl.Color]] = []
    self._wrapped_width = -1.0
    self._close = rl.Rectangle(0, 0, 0, 0)
    threading.Thread(target=self._read, daemon=True).start()

  def _read(self) -> None:
    lines, note = jetlink_log.read_lines()
    # a plain assignment: the render thread reads the pair, and a half-set pair shows as the reading still
    self._note, self._entries = note, lines

  def _wrap(self, width: float) -> None:
    """The entries wrapped to the card's width, once per width; each line's tone by its level."""
    if self._entries is None or width == self._wrapped_width:
      return
    self._wrapped_width = width
    font = gui_app.font(FontWeight.MEDIUM)
    out: list[tuple[str, rl.Color]] = []
    for entry in self._entries:
      color = TONE_COLORS[dm.ERROR] if " ERROR " in entry or " CRITICAL " in entry else MUTED
      for raw in entry.splitlines() or [""]:
        for line in wrap_text(font, raw, TEXT_SIZE, width) or [""]:
          out.append((line, color))
    self._wrapped = out

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    if rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), self._close):
      gui_app.pop_widget()

  def _render(self, rect: rl.Rectangle):
    rl.draw_rectangle_rounded(rect, _roundness(rect, RADIUS), 12, CARD)
    bold = gui_app.font(FontWeight.BOLD)
    medium = gui_app.font(FontWeight.MEDIUM)
    rl.draw_text_ex(bold, tr("JetLink log"), rl.Vector2(rect.x + PAD, rect.y + PAD + 6), TITLE_SIZE, 0, rl.WHITE)
    self._close = rl.Rectangle(rect.x + rect.width - PAD - BUTTON_W, rect.y + PAD, BUTTON_W, BUTTON_H)
    rl.draw_rectangle_rounded(self._close, 0.45, 10, SELECTED)
    label = tr("Close")
    label_w = measure_text_cached(bold, label, TITLE_SIZE).x
    rl.draw_text_ex(bold, label, rl.Vector2(self._close.x + (BUTTON_W - label_w) / 2,
                                            self._close.y + (BUTTON_H - TITLE_SIZE) / 2), TITLE_SIZE, 0, rl.WHITE)

    body = rl.Rectangle(rect.x + PAD, rect.y + PAD + TITLE_H, rect.width - 2 * PAD, rect.height - 2 * PAD - TITLE_H)
    rl.draw_rectangle_rounded(body, _roundness(body, RADIUS), 12, SUB)
    inner = rl.Rectangle(body.x + 24, body.y + 16, body.width - 48, body.height - 32)
    self._wrap(inner.width)
    if self._entries is None or not self._wrapped:
      rl.draw_text_ex(medium, tr(self._note or "Reading the log..."), rl.Vector2(inner.x, inner.y), TEXT_SIZE, 0, DIM)
      return

    content_h = len(self._wrapped) * LINE_H
    offset = self._scroll.update(inner, rl.Rectangle(0, 0, inner.width, content_h))
    rl.begin_scissor_mode(int(inner.x), int(inner.y), int(inner.width), int(inner.height))
    for i, (line, color) in enumerate(self._wrapped):
      ly = inner.y + i * LINE_H + offset
      if ly + LINE_H < inner.y or ly > inner.y + inner.height:
        continue
      rl.draw_text_ex(medium, line, rl.Vector2(inner.x, ly), TEXT_SIZE, 0, color)
    rl.end_scissor_mode()
