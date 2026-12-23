"""BluePilot: draw on a fixed design size (for example 2160x1080 or 536x240), scaled and centered into a rect.

Coordinates and sizes are in design pixels. Text sizes are the drawn sizes: the app draws text at size x FONT_SCALE
(application._patch_text_functions), so this divides it out, and width() measures what text() draws."""
import raylib_nb as rl

from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached


class ScaledCanvas:
  def __init__(self, rect: rl.Rectangle, design_w: float, design_h: float):
    self.s = min(rect.width / design_w, rect.height / design_h)
    self.ox = rect.x + (rect.width - design_w * self.s) / 2
    self.oy = rect.y + (rect.height - design_h * self.s) / 2
    self.fr, self.fb = gui_app.font(FontWeight.MEDIUM), gui_app.font(FontWeight.BOLD)

  def v(self, x: float, y: float) -> rl.Vector2:
    return rl.Vector2(self.ox + x * self.s, self.oy + y * self.s)

  def r(self, x: float, y: float, w: float, h: float) -> rl.Rectangle:
    return rl.Rectangle(self.ox + x * self.s, self.oy + y * self.s, w * self.s, h * self.s)

  def _size(self, size: float) -> int:
    return max(1, round(size * self.s / FONT_SCALE))

  def width(self, text: str, size: float, bold: bool = False) -> float:
    return measure_text_cached(self.fb if bold else self.fr, text, self._size(size)).x / self.s

  def text(self, text: str, x: float, y: float, size: float, color: rl.Color, bold: bool = False) -> float:
    """Draws text with its top left at (x, y); returns its width."""
    if text:
      rl.draw_text_ex(self.fb if bold else self.fr, text, self.v(x, y), self._size(size), 0, color)
    return self.width(text, size, bold)

  def value(self, x: float, y: float, val: str, unit: str, size: float, color: rl.Color, unit_color: rl.Color,
            unit_size: float) -> None:
    """A bold value and a smaller unit on its baseline."""
    w = self.text(val, x, y, size, color, bold=True)
    self.text(" " + unit, x + w, y + size - unit_size - size * 0.12, unit_size, unit_color)

  def line(self, x0: float, y0: float, x1: float, y1: float, thick: float, color: rl.Color) -> None:
    rl.draw_line_ex(self.v(x0, y0), self.v(x1, y1), thick * self.s, color)

  def rect(self, x: float, y: float, w: float, h: float, color: rl.Color) -> None:
    rl.draw_rectangle_rec(self.r(x, y, w, h), color)
