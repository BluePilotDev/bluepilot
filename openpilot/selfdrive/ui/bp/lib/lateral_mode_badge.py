"""BluePilot: the lateral control mode as a badge at the steering wheel's lower right (3X and C4).

The wheel icon turns with the steering angle, so the mode sits beside it in a pill of its own, drawn level, rather
than over the wheel's center. The pill is sized from the measured label: a single letter makes a circle, "OP" a pill.

BluePilot's controller always steers by curvature ("C"). Where the steering module's table row has path angle on, path
angle adds what the module's curvature rate limit holds back, so the badge reads "C+A", and turns blue while path angle
is adding steering (held PATH_ANGLE_HOLD, as it comes and goes frame to frame).
"""
from dataclasses import dataclass

import raylib_nb as rl

from openpilot.cereal import custom
from openpilot.selfdrive.ui.bp.lib.chip_icon import draw_chip_icon
from openpilot.system.ui.lib.text_measure import measure_text_cached

LateralMode = custom.ControllerStateBP.LateralMode

# label, fill, text
_CURVATURE = ("C", rl.Color(255, 165, 0, 255), rl.Color(45, 26, 0, 255))  # BluePilot's controller steers
_ANGLE = ("A", rl.Color(50, 100, 255, 255), rl.Color(255, 255, 255, 255))
_PATH_ANGLE = ("C+A",) + _CURVATURE[1:]   # curvature, path angle on and idle
_PATH_ANGLE_ACTIVE = ("C+A",) + _ANGLE[1:]  # path angle adding steering
_DATABASE = (None, rl.Color(245, 245, 245, 255), rl.Color(10, 100, 45, 255))  # firmware steers: the chip icon, no label
_STOCK = ("OP", rl.Color(95, 95, 95, 255), rl.Color(255, 255, 255, 255))  # comma's stock command steers
_OUTLINE = rl.Color(0, 0, 0, 220)  # separates the badge from the wheel and the road


PATH_ANGLE_MIN = 0.003  # rad: path angle this large is adding steering
PATH_ANGLE_HOLD = 1.0   # s the badge stays blue after it last did


@dataclass
class LateralBadge:
  """What the badge shows, from controllerStateBP: the mode the controller ran, and its path angle."""
  mode: object = None              # ControllerStateBP.LateralMode; None: no controllerStateBP, no badge
  path_angle_on: bool = False      # BluePilot steers and path angle is switched on for this module
  path_angle_active: bool = False  # ...and it added steering within the last PATH_ANGLE_HOLD
  _last_active: float = -1e9

  def update(self, sm, now: float) -> None:
    if not sm.alive['controllerStateBP']:
      self.mode, self.path_angle_on, self.path_angle_active = None, False, False
      return
    cs = sm['controllerStateBP']
    self.mode = cs.activeLateralMode
    self.path_angle_on = self.mode == LateralMode.curvature and cs.lateral.pathAngleEnabled
    if self.path_angle_on and abs(cs.lateral.pathAngle) >= PATH_ANGLE_MIN:
      self._last_active = now
    self.path_angle_active = self.path_angle_on and now - self._last_active <= PATH_ANGLE_HOLD


def _faded(color: rl.Color, alpha: float) -> rl.Color:
  return rl.Color(color.r, color.g, color.b, int(color.a * alpha / 255))


def _badge(badge: LateralBadge) -> tuple[str | None, rl.Color, rl.Color]:
  # == rather than a dict: the mode read from the message is a capnp enum, which compares equal but hashes differently
  mode = badge.mode
  if badge.path_angle_on:
    return _PATH_ANGLE_ACTIVE if badge.path_angle_active else _PATH_ANGLE
  if mode == LateralMode.curvature:
    return _CURVATURE
  if mode == LateralMode.angle:
    return _ANGLE
  if mode == LateralMode.database:
    return _DATABASE
  return _STOCK


def draw_lateral_mode_badge(font: rl.Font, badge: LateralBadge, right: float, bottom: float, text_size: int,
                            alpha: float = 255) -> None:
  """Draw the badge with its outer right and bottom edges at (right, bottom). alpha: 0-255, the wheel's."""
  if alpha <= 0 or badge.mode is None:
    return
  label, fill, text = _badge(badge)
  dims = measure_text_cached(font, label or "C", text_size)
  outline = max(2.0, round(text_size * 0.08))
  height = dims.y + text_size * 0.2
  width = max(dims.x + text_size * 0.6, height)
  x = right - outline - width
  y = bottom - outline - height

  rl.draw_rectangle_rounded(rl.Rectangle(x - outline, y - outline, width + 2 * outline, height + 2 * outline),
                            1.0, 16, _faded(_OUTLINE, alpha))
  rl.draw_rectangle_rounded(rl.Rectangle(x, y, width, height), 1.0, 16, _faded(fill, alpha))
  if label is None:
    draw_chip_icon(x + width / 2, y + height / 2, height * 1.2, _faded(text, alpha))
    return
  rl.draw_text_ex(font, label, rl.Vector2(x + (width - dims.x) / 2, y + (height - dims.y) / 2), text_size, 0,
                  _faded(text, alpha))
