"""
BluePilot: the onroad external GPU badge (chestnut or JetLink), drawn from its bottom-right corner on both screens:
the comma 3X's road view (scale 1) and the comma four's (MICI_SCALE). What it shows is decided in lib/egpu_badge.py.

update() once a frame, before anything that gives way to the badge (the comma four's model-source icon); then
draw(right, bottom) at the corner the view picks (the comma four's sits above its torque bar).
"""
import raylib_nb as rl

from openpilot.bluepilot.system.bluetooth import egpu_share
from openpilot.selfdrive.ui.bp.lib.egpu_badge import Badge, BadgeReader, BadgeStyle, Level
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

MICI_SCALE = 0.45

# the comma 3X's sizes; the comma four's are these times MICI_SCALE
WIDTH = 220
HEIGHT = 112
PAD = 20
TEXT_SIZE = 64
LABEL_SIZE = 44
LABEL_GAP = 6
BAR_HEIGHT = 12
BAR_INSET = 14
OUTLINE = 5
SHADOW = 3
ROUNDNESS = 0.3

# (badge, text in it, label under it), by level
COLORS = {
  Level.GOOD: (rl.Color(29, 158, 117, 235), rl.Color(4, 52, 44, 255), rl.Color(235, 235, 235, 255)),
  Level.WARN: (rl.Color(239, 159, 39, 240), rl.Color(65, 36, 2, 255), rl.Color(250, 199, 117, 255)),
  Level.FAULT: (rl.Color(226, 75, 74, 240), rl.Color(255, 255, 255, 255), rl.Color(247, 193, 193, 255)),
  Level.READY: (rl.Color(55, 138, 221, 240), rl.Color(255, 255, 255, 255), rl.Color(181, 212, 244, 255)),
  Level.IDLE: (rl.Color(95, 94, 90, 230), rl.Color(211, 209, 199, 255), rl.Color(211, 209, 199, 255)),
}
OUTLINE_BACKING = rl.Color(0, 0, 0, 110)
SHADOW_COLOR = rl.Color(0, 0, 0, 170)


class EgpuBadgeBP:
  def __init__(self, scale: float = 1.0, reader: BadgeReader | None = None):
    self._s = scale
    self._reader = reader if reader is not None else BadgeReader()
    self._font = gui_app.font(FontWeight.BOLD)
    self._share = egpu_share.Share()
    self.badge: Badge | None = None

  def update(self) -> Badge | None:
    """The badge to draw now: none in the icon style (BPEgpuBadgeStyle), where egpu_watts_icon.py draws it. BP view gets
    the badge in either style: it draws only the badge."""
    badge = self._reader.update()
    style = "icon" if self._reader.style == BadgeStyle.icon else "badge"
    self._share.update(badge, style=style)  # to BP view on the phone, while it streams
    self.badge = badge if self._reader.style == BadgeStyle.badge else None
    return self.badge

  def size(self) -> tuple[float, float]:
    """The badge's width and height with its label, (0, 0) when there is nothing to draw."""
    badge = self.badge
    if badge is None:
      return 0.0, 0.0
    box_w, label_w = self._widths(badge)
    s = self._s
    return max(box_w, label_w), HEIGHT * s + ((LABEL_SIZE + LABEL_GAP) * s if badge.label else 0.0)

  def _widths(self, badge: Badge) -> tuple[float, float]:
    """The box's width and its label's (0 without one)."""
    s = self._s
    box_w = max(WIDTH * s, measure_text_cached(self._font, badge.text, int(TEXT_SIZE * s)).x + 2 * PAD * s)
    label_w = measure_text_cached(self._font, badge.label, int(LABEL_SIZE * s)).x if badge.label else 0.0
    return box_w, label_w

  def draw(self, right: float, bottom: float) -> None:
    badge = self.badge
    if badge is None:
      return
    s = self._s
    fill_color, text_color, label_color = COLORS[badge.level]
    width, total = self.size()
    box_w, _ = self._widths(badge)
    center_x = right - width / 2   # the box and its label share a center; the wider of them meets the corner
    rect = rl.Rectangle(center_x - box_w / 2, bottom - total, box_w, HEIGHT * s)

    if badge.outline:
      rl.draw_rectangle_rounded(rect, ROUNDNESS, 10, OUTLINE_BACKING)
      rl.draw_rectangle_rounded_lines_ex(rect, ROUNDNESS, 10, OUTLINE * s, fill_color)
      text_color = label_color  # bright on the dark backing: it names what JetLink is connecting to
    else:
      rl.draw_rectangle_rounded(rect, ROUNDNESS, 10, fill_color)

    bar_room = 0.0
    if badge.fill is not None:
      bar_room = (BAR_HEIGHT + BAR_INSET / 2) * s
      track = rl.Rectangle(rect.x + BAR_INSET * s, rect.y + rect.height - (BAR_HEIGHT + BAR_INSET) * s,
                           rect.width - 2 * BAR_INSET * s, BAR_HEIGHT * s)
      rl.draw_rectangle_rounded(track, 1.0, 6, rl.Color(text_color.r, text_color.g, text_color.b, 60))
      if badge.fill > 0:
        rl.draw_rectangle_rounded(rl.Rectangle(track.x, track.y, track.width * badge.fill, track.height), 1.0, 6,
                                  rl.Color(text_color.r, text_color.g, text_color.b, 220))

    text_size = int(TEXT_SIZE * s)
    tw = measure_text_cached(self._font, badge.text, text_size)
    rl.draw_text_ex(self._font, badge.text,
                    rl.Vector2(rect.x + (rect.width - tw.x) / 2, rect.y + (rect.height - bar_room - tw.y) / 2),
                    text_size, 0, text_color)

    if badge.label:
      label_size = int(LABEL_SIZE * s)
      lw = measure_text_cached(self._font, badge.label, label_size)
      x = center_x - lw.x / 2   # centered under the box
      y = rect.y + rect.height + LABEL_GAP * s
      rl.draw_text_ex(self._font, badge.label, rl.Vector2(x + SHADOW * s, y + SHADOW * s), label_size, 0, SHADOW_COLOR)
      rl.draw_text_ex(self._font, badge.label, rl.Vector2(x, y), label_size, 0, label_color)
