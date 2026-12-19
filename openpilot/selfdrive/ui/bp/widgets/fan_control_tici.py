"""The comma 3X's fan control: a card over the screen with the fan slider (fan_slider.py), opened by a tap on the fan at
the top of the BluePilot sidebar.

The card says what the fan does now and what the slider is set to. Done, a tap outside the card, or Escape closes it.
It closes itself when the car starts or stops, so it never sits over the driving view it was not opened on.
"""
import raylib_nb as rl

from openpilot.bluepilot.system.hardware import fan_speed
from openpilot.selfdrive.ui.bp.widgets.confirm_dialog_bp import CARD, CARD_LINE, PillButton
from openpilot.selfdrive.ui.bp.widgets.fan_slider import FanReadout, FanSlider, value_text
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget

CARD_W = 1400
PAD = 72
RADIUS = 44
TITLE_FONT = 70
READOUT_FONT = 48
VALUE_FONT = 96
LABEL_FONT = 44
SLIDER_H = 140  # the touch area; the track and knob are drawn inside it
TRACK_H = 28
KNOB_R = 46
BUTTON_H = 130
LINE = 1.25  # the hint's line height, in font sizes
# the card's height above the hint (title, value, slider, end labels) and below it (gap, Done, padding)
ABOVE_HINT = PAD + TITLE_FONT + 46 + VALUE_FONT + 30 + SLIDER_H - 6 + LABEL_FONT + 34
BELOW_HINT = 40 + BUTTON_H + PAD
TEXT = rl.Color(236, 236, 236, 255)
QUIET_TEXT = rl.Color(160, 162, 168, 255)
SCRIM = rl.Color(0, 0, 0, 190)


def card_rect(screen_w: float, screen_h: float, hint_lines: int) -> rl.Rectangle:
  """The card, centered, as tall as its hint needs."""
  h = ABOVE_HINT + hint_lines * LABEL_FONT * LINE + BELOW_HINT
  return rl.Rectangle((screen_w - CARD_W) / 2, (screen_h - h) / 2, CARD_W, h)


def _inside(rect: rl.Rectangle, pos: MousePos) -> bool:
  return rect.x <= pos.x <= rect.x + rect.width and rect.y <= pos.y <= rect.y + rect.height


class FanControlDialogTici(Widget):
  def __init__(self):
    super().__init__()
    self._slider = self._child(FanSlider(TRACK_H, KNOB_R, self._save))
    self._done = self._child(PillButton(tr("Done"), self._close, primary=True))
    self._started = False
    self._press_outside = False

  def show_event(self) -> None:
    super().show_event()
    self._slider.set_value(fan_speed.read(ui_state.params))
    self._started = ui_state.started
    self._press_outside = False

  def _save(self, percent: int) -> None:
    fan_speed.write(ui_state.params, percent)

  def _close(self) -> None:
    if gui_app.get_active_widget() is self:
      gui_app.pop_widget()

  def _update_state(self) -> None:
    if ui_state.started != self._started:
      self._close()

  def _hint_lines(self) -> list[str]:
    hint = tr("The fan still speeds up on its own when the comma is hot.")
    return wrap_text(gui_app.font(FontWeight.MEDIUM), hint, LABEL_FONT, CARD_W - 2 * PAD)

  def _card(self) -> rl.Rectangle:
    return card_rect(gui_app.width, gui_app.height, len(self._hint_lines()))

  def _handle_mouse_press(self, mouse_pos: MousePos) -> None:
    self._press_outside = not _inside(self._card(), mouse_pos)

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    # a tap that starts and ends outside the card closes it; a slider drag that ends outside does not
    if self._press_outside and not _inside(self._card(), mouse_pos):
      self._close()
    self._press_outside = False

  def _render(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle(0, 0, int(gui_app.width), int(gui_app.height), SCRIM)
    card = self._card()
    roundness = min(1.0, 2 * RADIUS / card.height)
    rl.draw_rectangle_rounded(card, roundness, 24, CARD)
    rl.draw_rectangle_rounded_lines_ex(card, roundness, 24, 2, CARD_LINE)

    left, right = card.x + PAD, card.x + card.width - PAD
    bold, medium = gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.MEDIUM)

    top = card.y + PAD
    rl.draw_text_ex(bold, tr("Fan"), rl.Vector2(left, top), TITLE_FONT, 0, TEXT)
    readout = FanReadout.text()
    size = measure_text_cached(medium, readout, READOUT_FONT)
    rl.draw_text_ex(medium, readout, rl.Vector2(right - size.x, top + (TITLE_FONT - size.y) / 2), READOUT_FONT, 0, QUIET_TEXT)

    value = value_text(self._slider.value)
    rl.draw_text_ex(bold, value, rl.Vector2(left, top + TITLE_FONT + 46), VALUE_FONT, 0, TEXT)

    slider_y = top + TITLE_FONT + 46 + VALUE_FONT + 30
    self._slider.render(rl.Rectangle(left, slider_y, right - left, SLIDER_H))

    labels_y = slider_y + SLIDER_H - 6
    rl.draw_text_ex(medium, tr("Auto"), rl.Vector2(left, labels_y), LABEL_FONT, 0, QUIET_TEXT)
    full = "100%"
    size = measure_text_cached(medium, full, LABEL_FONT)
    rl.draw_text_ex(medium, full, rl.Vector2(right - size.x, labels_y), LABEL_FONT, 0, QUIET_TEXT)

    for i, line in enumerate(self._hint_lines()):
      rl.draw_text_ex(medium, line, rl.Vector2(left, labels_y + LABEL_FONT + 34 + i * LABEL_FONT * LINE), LABEL_FONT, 0, QUIET_TEXT)

    self._done.render(rl.Rectangle(left, card.y + card.height - PAD - BUTTON_H, right - left, BUTTON_H))

    if rl.is_key_pressed(rl.KeyboardKey.KEY_ESCAPE) or rl.is_key_pressed(rl.KeyboardKey.KEY_ENTER):
      self._close()


_dialog: FanControlDialogTici | None = None


def open_fan_control() -> None:
  global _dialog
  if _dialog is None:
    _dialog = FanControlDialogTici()
  if not gui_app.widget_in_stack(_dialog):
    gui_app.push_widget(_dialog)
