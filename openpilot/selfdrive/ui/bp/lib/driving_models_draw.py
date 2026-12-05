"""
BluePilot: drawing shared by the two Driving Models surfaces, TICI's home card (bluepilot/ui/widgets/model_info.py)
and MICI's page (selfdrive/ui/bp/mici/layouts/driving_models_page.py): the tones' colors, text cut to fit, a tile's
frame and the build's progress bar. Sizes and the frame's and track's colors stay with each screen.
"""
import raylib_nb as rl

from bluepilot.ui.lib.colors import BPColors
from openpilot.selfdrive.ui.bp.lib import driving_models as dm
from openpilot.system.ui.lib.text_measure import measure_text_cached

TONE_COLORS = {
  dm.DRIVE: rl.Color(80, 211, 50, 255),
  dm.READY: BPColors.ACCENT,
  dm.WORK: rl.Color(255, 176, 32, 255),
  dm.ERROR: rl.Color(234, 70, 70, 255),
  dm.IDLE: rl.Color(170, 170, 170, 255),
  dm.PLAIN: rl.WHITE,
}

ELLIPSIS = "..."  # the UI fonts have no U+2026


def fit(font, text: str, size: int, width: float) -> str:
  """`text`, cut with an ellipsis to fit `width`."""
  if measure_text_cached(font, text, size).x <= width:
    return text
  while text and measure_text_cached(font, text + ELLIPSIS, size).x > width:
    text = text[:-1]
  return text.rstrip() + ELLIPSIS


def tint(color: rl.Color, alpha: int) -> rl.Color:
  return rl.Color(color.r, color.g, color.b, alpha)


def draw_tile_frame(tile: dm.Tile, rect: rl.Rectangle, roundness: float, bg: rl.Color, border: rl.Color,
                    fill_alpha: int, border_alpha: int) -> None:
  """The tile of the model that drives is tinted and outlined in its tone; else plain, the big model's border in its
  tone while it has a state."""
  tone = TONE_COLORS[tile.tone]
  if tile.driving:
    rl.draw_rectangle_rounded(rect, roundness, 10, tint(tone, fill_alpha))
    rl.draw_rectangle_rounded_lines_ex(rect, roundness, 10, 3, tone)
  else:
    rl.draw_rectangle_rounded(rect, roundness, 10, bg)
    rl.draw_rectangle_rounded_lines_ex(rect, roundness, 10, 2,
                                       tint(tone, border_alpha) if tile.role == dm.BIG and tile.tag else border)


def draw_progress(rect: rl.Rectangle, progress: float, color: rl.Color, track: rl.Color) -> None:
  """The build's progress, 0..1, as a bar filling `rect` from the left."""
  rl.draw_rectangle_rounded(rect, 1.0, 8, track)
  fill = rl.Rectangle(rect.x, rect.y, max(rect.height, rect.width * min(max(progress, 0.0), 1.0)), rect.height)
  rl.draw_rectangle_rounded(fill, 1.0, 8, color)
