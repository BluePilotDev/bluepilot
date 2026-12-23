"""BluePilot: gradients for polygon's draw_polygon, placed where they are meant to be on screen."""
import raylib_nb as rl

from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.polygon import Gradient


def vertical_gradient(rect: rl.Rectangle, top: float, bottom: float, colors: list, stops: list[float]) -> Gradient:
  """A gradient from top (stop 0) down to bottom (stop 1), both as fractions of rect's height.

  draw_polygon measures a gradient up from the bottom of the screen (gui_app.height - y), as the GL shader it
  replaced did with gl_FragCoord, while Gradient's start and end are placed down from the top of rect: given as they
  are, a gradient comes out mirrored about the middle of the screen, which put the fog, and the fade at the end of a
  shortened road, well above where they belong. So each end is given where its mirror image falls."""
  screen_h = float(gui_app.height)

  def mirrored(f: float) -> float:
    y = rect.y + f * rect.height
    return (screen_h - y - rect.y) / max(rect.height, 1.0)

  return Gradient(start=(0.0, mirrored(bottom)), end=(0.0, mirrored(top)), colors=colors, stops=stops)
