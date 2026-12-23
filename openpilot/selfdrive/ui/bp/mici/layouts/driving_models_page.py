"""
BluePilot MICI: the Driving Models page, the comma four's counterpart of TICI's home card
(bluepilot/ui/widgets/model_info.py). A page of the main scroller, right of home, shown only offroad and only while a
big model is in play: without one the swipe order is stock.

Two tiles side by side on the 536x240 screen: the big model on the left (JetLink's or a chestnut's) and the on-device
model on the right, an arrow between them because the on-device model drives whenever the big one cannot. Each tile
has its role (with the link's USB speed as a badge at its right), the model's name, its state as a chip, the one line
that matters (why it cannot run, else the build's progress, else the link) and the build's progress bar. The tile of
the model that drives is outlined and tinted in its tone; the standby one is dimmed.

What it shows is driving_models.view (selfdrive/ui/bp/lib/driving_models.py), the same view TICI's card draws, read
by driving_models_reader.ViewReader. Tapping the page opens the Models settings panel. The page is always there: the
on-device model alone until a chestnut or JetLink is detected, then the big model beside it.
"""
from collections.abc import Callable

import raylib_nb as rl

from openpilot.selfdrive.ui.bp.lib import driving_models as dm
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import TONE_COLORS, draw_progress, draw_tile_frame, fit, tint
from openpilot.selfdrive.ui.bp.lib.driving_models_reader import ViewReader
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget

# sizes on the 536x240 canvas: the name at stock MICI's model text size and up, nothing under the 22 px floor
PAD = 8
GAP = 28            # between the tiles: the fallback arrow
TILE_PAD = 14
ROLE_SIZE = 24
NAME_SIZE = 34      # one line
NAME_WRAP_SIZE = 30  # two lines, when one at NAME_SIZE does not fit
CHIP_SIZE = 26
CHIP_H = 38
CHIP_PAD_X = 12
BADGE_SIZE = 22     # the USB speed, at the top right on the role's line
BADGE_H = 30
LINE_SIZE = 24
LINE_GAP = 4
PROGRESS_H = 8
RADIUS = 0.12

ROLES = {dm.BIG: "big model", dm.SMALL: "on-device"}

TILE_BG = rl.Color(255, 255, 255, 18)
TILE_BORDER = rl.Color(255, 255, 255, 40)
NAME_COLOR = rl.Color(255, 255, 255, 230)
DIM_COLOR = rl.Color(255, 255, 255, 120)
STANDBY_COLOR = rl.Color(255, 255, 255, 110)
ARROW_COLOR = rl.Color(255, 255, 255, 90)
PROGRESS_TRACK = rl.Color(255, 255, 255, 36)


def keep_page_in_view(scroller, home: Widget, joined: bool) -> None:
  """The page joins (or leaves) the main scroller's swipe order just right of home. With a page past it in view (the
  parked camera preview), move the scroll by one page, so that page stays in view rather than this one taking its place
  (or the one after it sliding off). Called as the scroller lays out, before it places its pages: their rects are
  still where the last frame put them."""
  if home.rect.x + home.rect.width / 2 >= scroller.rect.x:
    return  # home in view: the page's slot is off to its right, out of view
  panel = scroller.scroll_panel
  panel.set_offset(panel.get_offset() + (-home.rect.width if joined else home.rect.width))


def name_lines(font, name: str, width: float) -> tuple[int, list[str]]:
  """The model's name as drawn: (size, lines). One line at NAME_SIZE where it fits, else two at NAME_WRAP_SIZE, the
  second cut with an ellipsis. The name's date ("Name (November 04, 2026)") is left out: no room."""
  name = dm.short_name(name)
  if measure_text_cached(font, name, NAME_SIZE).x <= width:
    return NAME_SIZE, [name]
  lines = wrap_text(font, name, NAME_WRAP_SIZE, int(width))
  if len(lines) <= 2:
    return NAME_WRAP_SIZE, [fit(font, line, NAME_WRAP_SIZE, width) for line in lines]
  return NAME_WRAP_SIZE, [fit(font, lines[0], NAME_WRAP_SIZE, width), fit(font, " ".join(lines[1:]), NAME_WRAP_SIZE, width)]


class DrivingModelsPageMici(Widget):
  def __init__(self, reader: ViewReader | None = None):
    super().__init__()
    self._reader = reader if reader is not None else ViewReader()
    self._view = self._reader.view
    self._was_shown = False
    self._shown_frame: int | None = None
    self._hidden_callback: Callable[[], None] | None = None
    self._order_callback: Callable[[bool], None] | None = None
    self.set_visible(self._shown)

  def set_hidden_callback(self, callback: Callable[[], None] | None) -> None:
    """Called when the page leaves the swipe order offroad while it is the page in view: the scroller would otherwise
    snap to the next page. Onroad the main layout scrolls where it wants."""
    self._hidden_callback = callback

  def set_order_callback(self, callback: Callable[[bool], None] | None) -> None:
    """Called with True when the page joins the swipe order, and with False when it leaves while another page is in
    view: the main layout keeps the page in view where it is (keep_page_in_view)."""
    self._order_callback = callback

  def _in_view(self) -> bool:
    """Is the page, where the scroller last put it, the one in its viewport?"""
    parent = self._parent_rect
    return parent is not None and abs(self._rect.x - parent.x) < self._rect.width / 2

  def _shown(self) -> bool:
    """Offroad with a big model in play (JetLink's or a chestnut's, as TICI's card shows one); else the page is not in
    the swipe order and everyone else's pages are as stock. The view is read here rather than in _update_state: the
    scroller renders only visible pages, so a hidden page must still see a big model arrive. Decided once a UI frame
    (the scroller and render() both ask), and with the link off and no chestnut by the reader's cheap check alone:
    no JetLink status, no view."""
    if self._shown_frame == ui_state.sm.frame:
      return self._was_shown
    self._shown_frame = ui_state.sm.frame
    shown = not ui_state.started and self._reader.big_in_play() and self._read()
    if shown != self._was_shown:
      if not shown and self._in_view():
        if not ui_state.started and self._hidden_callback:
          self._hidden_callback()
      elif self._order_callback:
        self._order_callback(shown)
    self._was_shown = shown
    return shown

  def _read(self) -> bool:
    self._view = self._reader.update()
    return self._view.big is not None

  def _render(self, rect: rl.Rectangle):
    if (big := self._view.big) is None:
      return  # hidden: render() asks _shown first
    tile_w = (rect.width - 2 * PAD - GAP) / 2
    tile_h = rect.height - 2 * PAD
    left = rl.Rectangle(rect.x + PAD, rect.y + PAD, tile_w, tile_h)
    right = rl.Rectangle(left.x + tile_w + GAP, left.y, tile_w, tile_h)

    self._tile(big, left)
    self._arrow(left.x + tile_w, rect.y + rect.height / 2)
    self._tile(self._view.small, right)

  @staticmethod
  def _arrow(x: float, cy: float):
    """From the big model to the on-device one, which drives when the big one cannot."""
    x0, x1, head = x + 6, x + GAP - 6, 9
    rl.draw_line_ex(rl.Vector2(x0, cy), rl.Vector2(x1 - 2, cy), 3, ARROW_COLOR)
    rl.draw_triangle_fan([rl.Vector2(x1 - head, cy - head), rl.Vector2(x1 - head, cy + head), rl.Vector2(x1, cy)], 3, ARROW_COLOR)

  @staticmethod
  def _chip(text: str, tone: rl.Color, x: float, y: float, max_w: float, outline: bool = False,
            text_size: int = CHIP_SIZE, h: float = CHIP_H) -> float:
    """A rounded chip at (x, y); returns its width."""
    font = gui_app.font(FontWeight.BOLD)
    text = fit(font, text, text_size, max_w - 2 * CHIP_PAD_X)
    size = measure_text_cached(font, text, text_size)
    w = size.x + 2 * CHIP_PAD_X
    chip = rl.Rectangle(x, y, w, h)
    rl.draw_rectangle_rounded(chip, 1.0, 12, tint(tone, 45))
    if outline:
      rl.draw_rectangle_rounded_lines_ex(chip, 1.0, 12, 2, tint(tone, 150))
    rl.draw_text_ex(font, text, rl.Vector2(x + CHIP_PAD_X, y + (h - size.y) / 2), text_size, 0, tone)
    return w

  def _tile(self, tile: dm.Tile, rect: rl.Rectangle):
    tone = TONE_COLORS[tile.tone]
    draw_tile_frame(tile, rect, RADIUS, TILE_BG, TILE_BORDER, fill_alpha=34, border_alpha=120)

    x, w = rect.x + TILE_PAD, rect.width - 2 * TILE_PAD
    role_font = gui_app.font(FontWeight.SEMI_BOLD)
    font = gui_app.font(FontWeight.ROMAN)
    y = rect.y + TILE_PAD

    rl.draw_text_ex(role_font, ROLES[tile.role], rl.Vector2(x, y), ROLE_SIZE, 0, DIM_COLOR)
    if tile.badge:  # the link's USB speed, right-aligned on the role's line: always room for it there
      badge_w = measure_text_cached(gui_app.font(FontWeight.BOLD), tile.badge, BADGE_SIZE).x + 2 * CHIP_PAD_X
      self._chip(tile.badge, TONE_COLORS[tile.badge_tone], x + w - badge_w, y + (ROLE_SIZE - BADGE_H) / 2, w,
                 outline=True, text_size=BADGE_SIZE, h=BADGE_H)
    y += ROLE_SIZE + 6

    size, lines = name_lines(role_font, tile.name, w)
    for line in lines:
      rl.draw_text_ex(role_font, line, rl.Vector2(x, y), size, 0, STANDBY_COLOR if tile.standby else NAME_COLOR)
      y += size
    y += 8

    if tile.tag:
      self._chip(tile.tag.lower(), tone, x, y, w)
      y += CHIP_H + 8

    bottom = rect.y + rect.height - TILE_PAD
    bar_room = (PROGRESS_H + 8) if tile.progress is not None else 0
    # the detail wraps onto as many lines as the tile has left, the last cut with an ellipsis
    if (line := dm.compact_detail(tile)) is not None:
      text, line_tone = line
      color = DIM_COLOR if line_tone in (dm.IDLE, dm.PLAIN) else TONE_COLORS[line_tone]
      room = int((bottom - bar_room - y + LINE_GAP) // (LINE_SIZE + LINE_GAP))
      lines = wrap_text(font, text, LINE_SIZE, int(w))
      if room > 0 and lines:
        if len(lines) > room:
          lines = lines[:room - 1] + [fit(font, " ".join(lines[room - 1:]), LINE_SIZE, w)]
        for text_line in lines:
          rl.draw_text_ex(font, text_line, rl.Vector2(x, y), LINE_SIZE, 0, color)
          y += LINE_SIZE + LINE_GAP

    if tile.progress is not None:
      draw_progress(rl.Rectangle(x, bottom - PROGRESS_H, w, PROGRESS_H), tile.progress, tone, PROGRESS_TRACK)
