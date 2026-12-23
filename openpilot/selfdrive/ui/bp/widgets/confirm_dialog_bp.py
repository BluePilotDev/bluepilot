"""BluePilot's confirmation dialog on the comma 3X: a rounded card sized to its message, centered on the screen, with
pill buttons. The confirm button takes the blue of the BluePilot logo.

ConfirmDialogBP keeps ConfirmDialog's arguments, callback and keys (Enter confirms, Escape cancels), so a call site
swaps the class and nothing else. alert_dialog_bp is alert_dialog: one OK button.
"""
from collections.abc import Callable

import raylib_nb as rl

from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.widgets.button import Button
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog

# The logo's blue, sampled from bluepilot/assets/images/boot_logo.png. Dark text on it reads at about 8:1; white
# text would be about 2.5:1.
LOGO_BLUE = rl.Color(79, 170, 250, 255)
LOGO_BLUE_DOWN = rl.Color(58, 142, 222, 255)
ON_BLUE = rl.Color(6, 22, 40, 255)

CARD = rl.Color(24, 25, 28, 255)
CARD_LINE = rl.Color(46, 48, 52, 255)
QUIET = rl.Color(50, 52, 57, 255)        # Cancel
QUIET_DOWN = rl.Color(74, 77, 83, 255)
QUIET_LINE = rl.Color(64, 67, 72, 255)
TEXT = rl.Color(236, 236, 236, 255)

CARD_MAX_W = 1500
SIDE = 160           # least space left and right of a plain card
RICH_SIDE = 100      # a rich (HTML) card is wider, as upstream's
EDGE = 60            # least space above and below the card
RADIUS = 44
PAD = 72
TEXT_TOP = 84
TEXT_GAP = 72        # message to buttons
BUTTON_H = 140
BUTTON_GAP = 36
BUTTON_FONT = 54
TEXT_SIZES = (62, 56, 50, 44)  # the largest that fits
LINE = 1.25


def _roundness(rect: rl.Rectangle, radius: float) -> float:
  return min(1.0, 2 * radius / max(min(rect.width, rect.height), 1))


class PillButton(Button):
  """A fully rounded button: the logo blue for the action, a quiet gray for Cancel."""

  def __init__(self, text: str, click_callback: Callable[[], None], primary: bool):
    super().__init__(text, click_callback, font_size=BUTTON_FONT,
                     font_weight=FontWeight.BOLD if primary else FontWeight.SEMI_BOLD, elide_right=True)
    self._primary = primary
    self._label.set_text_color(ON_BLUE if primary else TEXT)

  def fill(self) -> rl.Color:
    if self._primary:
      return LOGO_BLUE_DOWN if self.is_pressed else LOGO_BLUE
    return QUIET_DOWN if self.is_pressed else QUIET

  def _update_state(self) -> None:
    pass

  def _render(self, _) -> None:
    rl.draw_rectangle_rounded(self._rect, 1.0, 24, self.fill())
    if not self._primary:
      rl.draw_rectangle_rounded_lines_ex(self._rect, 1.0, 24, 2, QUIET_LINE)
    self._label.render(self._rect)


def message_layout(text: str, width: float, max_height: float, measure=None) -> tuple[int, list[str]]:
  """The largest text size whose wrapped lines fit `max_height`, and those lines. The smallest size wins if none fit."""
  measure = measure or (lambda t, size: wrap_text(gui_app.font(FontWeight.MEDIUM), t, size, width))
  for size in TEXT_SIZES:
    lines = measure(text, size)
    if len(lines) * size * LINE <= max_height:
      return size, lines
  return TEXT_SIZES[-1], measure(text, TEXT_SIZES[-1])


def card_rect(screen_w: float, screen_h: float, text_h: float, rich: bool) -> rl.Rectangle:
  """The card: as wide as the screen allows up to CARD_MAX_W, as tall as its message (a rich one fills the height)."""
  side = RICH_SIDE if rich else SIDE
  w = min(CARD_MAX_W, screen_w - 2 * side) if not rich else screen_w - 2 * side
  h = screen_h - 2 * EDGE if rich else min(screen_h - 2 * EDGE, TEXT_TOP + text_h + TEXT_GAP + BUTTON_H + PAD)
  return rl.Rectangle((screen_w - w) / 2, (screen_h - h) / 2, w, h)


def button_rects(card: rl.Rectangle, two: bool) -> list[rl.Rectangle]:
  """[confirm] for one button; [cancel, confirm] for two, confirm on the right."""
  y = card.y + card.height - PAD - BUTTON_H
  inner = card.width - 2 * PAD
  if not two:
    return [rl.Rectangle(card.x + PAD, y, inner, BUTTON_H)]
  w = (inner - BUTTON_GAP) / 2
  return [rl.Rectangle(card.x + PAD, y, w, BUTTON_H), rl.Rectangle(card.x + PAD + w + BUTTON_GAP, y, w, BUTTON_H)]


class ConfirmDialogBP(ConfirmDialog):
  def __init__(self, text: str, confirm_text: str, cancel_text: str | None = None, rich: bool = False,
               callback: Callable[[DialogResult], None] | None = None):
    super().__init__(text, confirm_text, cancel_text, rich=rich, callback=callback)
    self._text = text
    self._cancel_button = PillButton(self._cancel_text or tr("Cancel"), self._cancel_button_callback, primary=False)
    self._confirm_button = PillButton(confirm_text, self._confirm_button_callback, primary=True)

  def set_text(self, text):
    self._text = text
    super().set_text(text)

  def _render(self, rect: rl.Rectangle):
    screen_w, screen_h = gui_app.width, gui_app.height
    rl.draw_rectangle(0, 0, int(screen_w), int(screen_h), rl.BLACK)

    side = RICH_SIDE if self._rich else SIDE
    text_w = min(CARD_MAX_W, screen_w - 2 * side) - 2 * PAD
    room = screen_h - 2 * EDGE - TEXT_TOP - TEXT_GAP - BUTTON_H - PAD
    size, lines = (0, []) if self._rich else message_layout(self._text, text_w, room)
    card = card_rect(screen_w, screen_h, len(lines) * size * LINE, self._rich)

    rl.draw_rectangle_rounded(card, _roundness(card, RADIUS), 24, CARD)
    rl.draw_rectangle_rounded_lines_ex(card, _roundness(card, RADIUS), 24, 2, CARD_LINE)

    top = card.y + (TEXT_TOP if not self._rich else PAD)
    if self._rich:
      text_rect = rl.Rectangle(card.x + PAD, top, card.width - 2 * PAD, card.height - (top - card.y) - TEXT_GAP - BUTTON_H - PAD)
      html_rect = rl.Rectangle(text_rect.x, text_rect.y, text_rect.width, self._html_renderer.get_total_height(int(text_rect.width)))
      self._html_renderer.set_rect(html_rect)
      self._scroller.render(text_rect)
    else:
      font = gui_app.font(FontWeight.MEDIUM)
      for i, line in enumerate(lines):
        w = measure_text_cached(font, line, size).x
        rl.draw_text_ex(font, line, rl.Vector2(card.x + (card.width - w) / 2, top + i * size * LINE), size, 0, TEXT)

    if rl.is_key_pressed(rl.KeyboardKey.KEY_ENTER):
      self._confirm_button_callback()
    elif rl.is_key_pressed(rl.KeyboardKey.KEY_ESCAPE):
      self._cancel_button_callback()

    if self._cancel_text:
      cancel, confirm = button_rects(card, two=True)
      self._cancel_button.render(cancel)
      self._confirm_button.render(confirm)
    else:
      self._confirm_button.render(button_rects(card, two=False)[0])


def alert_dialog_bp(message: str, button_text: str | None = None) -> ConfirmDialogBP:
  return ConfirmDialogBP(message, button_text if button_text is not None else tr("OK"), cancel_text="")
