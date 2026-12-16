import raylib_nb as rl

# BluePilot: the steering module (a chip), drawn on the wheel icon's circle while firmware control ("Database Tuning") steers.
# Sizes are in hundredths of the circle's diameter, so the chip scales with the wheel icon.
BODY = 22
PIN_PITCH = 13
PIN_HALF_WIDTH = 2.5
PIN_LENGTH = 10
CORE = 10
CORE_LINE = 3.5
PINS_PER_SIDE = 3


OUTLINE = 1.5
OUTLINE_COLOR = rl.Color(10, 18, 14, 255)


def _chip_rects(center_x: float, center_y: float, u: float, grow: float) -> list[rl.Rectangle]:
  """The body and pins, each grown by `grow` on every side (the outline pass)."""
  body, half, length = BODY * u, PIN_HALF_WIDTH * u, PIN_LENGTH * u
  rects = [(center_x - body, center_y - body, 2 * body, 2 * body)]
  for i in range(PINS_PER_SIDE):
    off = (i - (PINS_PER_SIDE - 1) / 2) * PIN_PITCH * u
    rects += [(center_x + off - half, center_y - body - length, 2 * half, length),
              (center_x + off - half, center_y + body, 2 * half, length),
              (center_x - body - length, center_y + off - half, length, 2 * half),
              (center_x + body, center_y + off - half, length, 2 * half)]
  return [rl.Rectangle(x - grow, y - grow, w + 2 * grow, h + 2 * grow) for x, y, w, h in rects]


def draw_chip_icon(center_x: float, center_y: float, diameter: float, color: rl.Color) -> None:
  u = diameter / 100
  for rect in _chip_rects(center_x, center_y, u, OUTLINE * u):
    rl.draw_rectangle_rec(rect, OUTLINE_COLOR)
  for rect in _chip_rects(center_x, center_y, u, 0):
    rl.draw_rectangle_rec(rect, color)
  core = CORE * u
  rl.draw_rectangle_lines_ex(rl.Rectangle(center_x - core, center_y - core, 2 * core, 2 * core), CORE_LINE * u, rl.WHITE)
