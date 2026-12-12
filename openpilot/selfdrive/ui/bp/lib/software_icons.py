"""BluePilot: line icons for the comma 3X Software panel and its Repair & Utilities page, drawn with raylib shapes.

The device ships no icons for these, and the pages draw them small (about 40 px) in one color, so each is a few lines,
rings and triangles in a unit square scaled to the rect.
"""
import math
from itertools import pairwise

import raylib_nb as rl

BRANCH, NOTES, HISTORY, SUBMODULES, REPAIR = "branch", "notes", "history", "submodules", "repair"
RESTART, OWNERSHIP, DISCARD, REBUILD, RESET = "restart", "ownership", "discard", "rebuild", "reset"
KEY, TERMINAL, CHEVRON = "key", "terminal", "chevron"


class _Pen:
  def __init__(self, rect: rl.Rectangle, color: rl.Color):
    self.s = min(rect.width, rect.height)
    self.x = rect.x + (rect.width - self.s) / 2
    self.y = rect.y + (rect.height - self.s) / 2
    self.t = max(2.0, self.s * 0.085)
    self.color = color

  def p(self, u: float, v: float) -> rl.Vector2:
    return rl.Vector2(self.x + u * self.s, self.y + v * self.s)

  def line(self, *points: tuple[float, float]) -> None:
    for a, b in pairwise(points):
      rl.draw_line_ex(self.p(*a), self.p(*b), self.t, self.color)
    for point in points:  # round the joins and ends
      rl.draw_circle_v(self.p(*point), self.t / 2, self.color)

  def ring(self, u: float, v: float, r: float, start: float = 0, end: float = 360) -> None:
    rad = r * self.s
    rl.draw_ring(self.p(u, v), rad - self.t / 2, rad + self.t / 2, start, end, 36, self.color)

  def dot(self, u: float, v: float, r: float) -> None:
    rl.draw_circle_v(self.p(u, v), r * self.s, self.color)

  def triangle(self, a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> None:
    pa, pb, pc = self.p(*a), self.p(*b), self.p(*c)
    rl.draw_triangle_fan([pa, pb, pc], 3, self.color)
    rl.draw_triangle_fan([pa, pc, pb], 3, self.color)  # one of the two windings is culled

  def arrow_on_arc(self, u: float, v: float, r: float, angle: float, clockwise: bool) -> None:
    """An arrowhead at `angle` (degrees) on a ring of radius r, pointing along it."""
    a = math.radians(angle)
    tip_dir = 1 if clockwise else -1
    cx, cy = u + r * math.cos(a), v + r * math.sin(a)
    tx, ty = -math.sin(a) * tip_dir, math.cos(a) * tip_dir  # the tangent, the way the arc runs
    nx, ny = math.cos(a), math.sin(a)
    size = 0.16
    self.triangle((cx + tx * size, cy + ty * size), (cx + nx * size * 0.75, cy + ny * size * 0.75),
                  (cx - nx * size * 0.75, cy - ny * size * 0.75))


def draw_icon(name: str, rect: rl.Rectangle, color: rl.Color) -> None:
  d = _Pen(rect, color)
  if name == BRANCH:
    d.line((0.3, 0.3), (0.3, 0.7))
    d.line((0.7, 0.38), (0.7, 0.46), (0.3, 0.62))
    for u, v in ((0.3, 0.2), (0.3, 0.8), (0.7, 0.28)):
      d.ring(u, v, 0.1)
  elif name == NOTES:
    d.line((0.22, 0.12), (0.78, 0.12), (0.78, 0.88), (0.22, 0.88), (0.22, 0.12))
    for v in (0.36, 0.52):
      d.line((0.36, v), (0.64, v))
    d.line((0.36, 0.68), (0.54, 0.68))
  elif name == HISTORY:
    d.ring(0.5, 0.5, 0.38)
    d.line((0.5, 0.28), (0.5, 0.5), (0.65, 0.6))
  elif name == SUBMODULES:
    d.line((0.5, 0.14), (0.86, 0.32), (0.5, 0.5), (0.14, 0.32), (0.5, 0.14))
    d.line((0.14, 0.5), (0.5, 0.68), (0.86, 0.5))
    d.line((0.14, 0.68), (0.5, 0.86), (0.86, 0.68))
  elif name == REPAIR:
    d.ring(0.64, 0.36, 0.18, 120, 400)
    d.line((0.52, 0.48), (0.18, 0.82))
  elif name == RESTART:
    d.ring(0.5, 0.5, 0.34, -60, 220)
    d.arrow_on_arc(0.5, 0.5, 0.34, -60, False)
  elif name == RESET:
    d.ring(0.5, 0.5, 0.34, -40, 240)
    d.arrow_on_arc(0.5, 0.5, 0.34, 240, True)
  elif name == OWNERSHIP:
    d.ring(0.5, 0.32, 0.15)
    d.ring(0.5, 0.86, 0.3, 200, 340)
  elif name == DISCARD:
    d.line((0.16, 0.26), (0.84, 0.26))
    d.line((0.38, 0.26), (0.4, 0.14), (0.6, 0.14), (0.62, 0.26))
    d.line((0.24, 0.26), (0.3, 0.88), (0.7, 0.88), (0.76, 0.26))
    d.line((0.44, 0.42), (0.44, 0.72))
    d.line((0.56, 0.42), (0.56, 0.72))
  elif name == REBUILD:
    for (u, v) in ((0.16, 0.54), (0.52, 0.54), (0.34, 0.18)):
      d.line((u, v), (u + 0.32, v), (u + 0.32, v + 0.3), (u, v + 0.3), (u, v))
  elif name == KEY:
    d.ring(0.3, 0.5, 0.16)
    d.line((0.46, 0.5), (0.86, 0.5))
    d.line((0.72, 0.5), (0.72, 0.64))
    d.line((0.84, 0.5), (0.84, 0.62))
  elif name == TERMINAL:
    d.line((0.12, 0.18), (0.88, 0.18), (0.88, 0.82), (0.12, 0.82), (0.12, 0.18))
    d.line((0.26, 0.38), (0.4, 0.5), (0.26, 0.62))
    d.line((0.48, 0.64), (0.7, 0.64))
  elif name == CHEVRON:
    d.line((0.38, 0.2), (0.66, 0.5), (0.38, 0.8))
