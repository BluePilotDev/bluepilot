"""
BluePilot: rainbow path and gradient circle, drawn on the CPU with upstream's polygon fill.

These were GL shaders until upstream moved the UI to raylib_nb and removed shaders. Both now build a linear
Gradient for openpilot.system.ui.lib.polygon.draw_polygon and keep the shaders' colors, alpha and animation.
"""

import colorsys

import numpy as np
import raylib_nb as rl

from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.polygon import Gradient, draw_polygon

# ── Rainbow path ─────────────────────────────────────────────────────────────

_rainbow_offset = 0.0
_rainbow_last_time: float | None = None


def _rainbow_gradient(phase: float, alpha: int) -> Gradient:
  """Hue = fract(t + phase) at full saturation and value along t in [0, 1]. HSV at S = V = 1 is linear in RGB
  between the six primaries, so a stop at each primary plus both ends reproduces the shader's colors exactly."""
  ts = sorted({0.0, 1.0, *((k / 6 - phase) % 1.0 for k in range(6))})
  colors = [rl.Color(*(round(c * 255) for c in colorsys.hsv_to_rgb((t + phase) % 1.0, 1.0, 1.0)), alpha) for t in ts]
  return Gradient(start=(0.0, 1.0), end=(0.0, 0.0), colors=colors, stops=ts)


def draw_rainbow_polygon(origin_rect: rl.Rectangle, points: np.ndarray, rainbow_v: float = 1.0, alpha: float = 0.6) -> None:
  """Draw a ribbon polygon with animated rainbow HSV colors."""
  global _rainbow_offset, _rainbow_last_time
  if len(points) < 3:
    return

  now = rl.get_time()
  if _rainbow_last_time is not None:
    _rainbow_offset += (now - _rainbow_last_time) * rainbow_v
  _rainbow_last_time = now

  # the shader's t ran over a square the rect's width tall, from the rect's top up in GL's bottom-up y
  square = rl.Rectangle(origin_rect.x, origin_rect.y, origin_rect.width, origin_rect.width)
  a = round(float(np.clip(alpha, 0.0, 1.0)) * 255)
  draw_polygon(square, points, gradient=_rainbow_gradient((_rainbow_offset * 0.2) % 1.0, a))


# ── Gradient circle ──────────────────────────────────────────────────────────

_CIRCLE_PTS = np.stack([np.cos(t := np.linspace(0, 2 * np.pi, 64, endpoint=False)), np.sin(t)], axis=1)


def draw_shader_circle_gradient(center_x: float, center_y: float, radius: float,
                                top_color: rl.Color, bottom_color: rl.Color) -> None:
  """Draw a circle with a vertical gradient from bottom_color at its bottom to top_color at its top."""
  screen = rl.Rectangle(0, 0, gui_app.width, gui_app.height)
  # gradient y is measured from the bottom of the screen
  gradient = Gradient(start=(0, 1 - (center_y - radius) / gui_app.height), end=(0, 1 - (center_y + radius) / gui_app.height),
                      colors=[bottom_color, top_color], stops=[0.0, 1.0])
  draw_polygon(screen, _CIRCLE_PTS * radius + (center_x, center_y), gradient=gradient)
