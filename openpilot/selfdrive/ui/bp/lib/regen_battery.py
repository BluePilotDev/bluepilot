"""A charging battery shown while regen braking: on the comma four wheel, or cabled to the 3X speed."""
from itertools import pairwise

import raylib_nb as rl

GREEN = (70, 225, 110)
CABLE = (205, 210, 215)
# in units of the icon size
CABLE_LENGTH, BODY_W, BODY_H, NUB_W = 1.0, 1.7, 1.0, 0.18
SEGMENTS = 24


def draw_regen_battery(start_x: float, start_y: float, unit: float, side: int, alpha: float, t: float) -> None:
  """A cable from (start_x, start_y) toward the right (side 1) or left (side -1), ending in the battery."""
  if alpha <= 0.01:
    return

  color = _faded(alpha)
  end_x = start_x + side * CABLE_LENGTH * unit

  def cable_point(f: float) -> rl.Vector2:
    # a slack cable: cubic Bezier that sags, then comes level into the battery
    g = 1 - f
    x = start_x + (end_x - start_x) * (3 * g * g * f * 0.45 + 3 * g * f * f * 0.55 + f ** 3)
    y = start_y + unit * 0.55 * (3 * g * g * f + 3 * g * f * f)
    return rl.Vector2(x, y)

  points = [cable_point(i / SEGMENTS) for i in range(SEGMENTS + 1)]
  for width, rgb in ((0.20, (20, 22, 26)), (0.11, CABLE)):
    for a, b in pairwise(points):
      rl.draw_line_ex(a, b, width * unit, color(rgb))
      rl.draw_circle_v(b, width * unit / 2, color(rgb))
  # charge moving along the cable into the battery
  for i in range(3):
    p = cable_point((t * 0.9 + i / 3) % 1.0)
    rl.draw_circle_v(p, 0.17 * unit, color(GREEN, 90))
    rl.draw_circle_v(p, 0.09 * unit, color(GREEN))

  body_w, nub = BODY_W * unit, NUB_W * unit
  _draw_battery(end_x + side * (nub + body_w / 2), start_y, unit, -side, alpha, t)


def draw_battery_badge(center_x: float, center_y: float, unit: float, alpha: float, t: float) -> None:
  """The charging battery alone, for laying over the wheel."""
  if alpha > 0.01:
    _draw_battery(center_x, center_y, unit, 1, alpha, t)


def _faded(alpha: float):
  return lambda rgb, a=255: rl.Color(*rgb, int(a * min(alpha, 1.0)))


def _draw_battery(cx: float, cy: float, unit: float, nub_side: int, alpha: float, t: float) -> None:
  color = _faded(alpha)
  w, h, nub = BODY_W * unit, BODY_H * unit, NUB_W * unit
  body = rl.Rectangle(cx - w / 2, cy - h / 2, w, h)
  rl.draw_rectangle_rec(rl.Rectangle(cx + w / 2 if nub_side > 0 else cx - w / 2 - nub, cy - h * 0.2, nub, h * 0.4), color(GREEN))
  rl.draw_rectangle_rounded(body, 0.3, 8, color((15, 25, 18)))
  border = max(2.0, 0.1 * unit)
  inner = rl.Rectangle(body.x + border / 2, body.y + border / 2, body.width - border, body.height - border)
  # the fill climbs over and over: charging, not an amount
  fill = (inner.width - border) * ((t * 0.8) % 1.0)
  rl.draw_rectangle_rec(rl.Rectangle(inner.x + border / 2, inner.y + border / 2, fill, inner.height - border), color(GREEN, 120))
  rl.draw_rectangle_rounded_lines_ex(inner, 0.3, 8, border, color(GREEN))

  bolt = [rl.Vector2(cx + dx * unit, cy + dy * unit) for dx, dy in ((0.12, -0.32), (-0.16, 0.05), (0.16, -0.05), (-0.12, 0.32))]
  for a, b in pairwise(bolt):
    rl.draw_line_ex(a, b, 0.13 * unit, color((235, 255, 240)))
    rl.draw_circle_v(b, 0.065 * unit, color((235, 255, 240)))
