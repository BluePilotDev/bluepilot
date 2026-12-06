"""Status and event badges shared by the BluePilot Software views."""
import raylib_nb as rl

from bluepilot.ui.lib.colors import BPColors
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

TONES = {
  hc.GOOD: rl.Color(80, 211, 50, 255),
  hc.INFO: BPColors.ACCENT,
  hc.WORK: rl.Color(255, 176, 32, 255),
  hc.BAD: rl.Color(234, 70, 70, 255),
  hc.IDLE: rl.Color(190, 190, 190, 255),
}


def draw_badge(label: str, tone: str, bounds: rl.Rectangle, size: int, *, align_right: bool = False) -> None:
  font = gui_app.font(FontWeight.SEMI_BOLD)
  pad = size / 2
  label = fit(font, label, size, bounds.width - 2 * pad)
  text_size = measure_text_cached(font, label, size)
  width = text_size.x + 2 * pad
  x = bounds.x + bounds.width - width if align_right else bounds.x
  badge = rl.Rectangle(x, bounds.y, width, bounds.height)
  color = TONES[tone]
  rl.draw_rectangle_rounded(badge, 1.0, 12, tint(color, 45))
  rl.draw_text_ex(font, label, rl.Vector2(x + pad, bounds.y + (bounds.height - text_size.y) / 2), size, 0, color)
