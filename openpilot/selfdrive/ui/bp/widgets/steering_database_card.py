"""
BluePilot TICI: the Steering Database card, at the bottom of the BluePilot panel while "Database Tuning" is on. Not a
section: always open, under the last one (SectionScroller lays it out outside them, as OUTSIDE_SECTIONS says).

Top to bottom: the title with the module's place in the database, the vehicle and part number, the three checks of
the last start and who steered, four tiles of the module's numbers, and its turning limit by speed against the
planner's limit for a module without a row. For software the database has no row for, a table of what the module
answered takes the chart's place. What it shows is steering_database.view (pure); the panel sets it on show, on a
toggle and on the offroad transition, never per frame.

Laid out for the comma 3X: the list is 1560 x 1030 (2160 x 1080 screen, less the 500 sidebar and the panel's
margins), the card 1540 wide inside the section cards' margin and at most CARD_H_MAX tall, so the whole card fits on
one screen. Text is 40 or larger.
"""
import math

import raylib_nb as rl

from openpilot.selfdrive.ui.bp.lib import steering_database as sdb
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.widgets.section_header import COLLAPSIBLE_CARD_MARGIN_X, COLLAPSIBLE_CARD_MARGIN_Y, ACCENT
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

CARD_BG = rl.Color(28, 30, 33, 255)       # the open sections' body (section_header.SECTION_BODY_BG)
TILE_BG = rl.Color(40, 42, 46, 255)
GRID = rl.Color(255, 255, 255, 22)
AXIS_TEXT = rl.Color(140, 146, 156, 255)
LABEL = rl.Color(160, 164, 172, 255)
WHITE = rl.Color(255, 255, 255, 255)
NO_ROW_LINE = rl.Color(150, 150, 150, 255)
TONES = {
  sdb.GOOD: rl.Color(80, 211, 50, 255),
  sdb.INFO: ACCENT,
  sdb.WARN: rl.Color(255, 176, 32, 255),
  sdb.BAD: rl.Color(234, 70, 70, 255),
  sdb.IDLE: rl.Color(150, 154, 162, 255),
}

PAD = 40
GAP = 28
TITLE_SIZE = 56
PILL_SIZE = 42
TEXT_SIZE = 40
VALUE_SIZE = 50
TITLE_H = 72
SUBLINE_H = 52
STEPS_H = 84
STEP_R = 24
TILES_H = 146
TILE_GAP = 20
CHART_H = 360
LEGEND_H = 52
X_LABELS_H = 52
Y_LABELS_W = 150
LINE_W = 6
CARD_H_MAX = PAD + TITLE_H + 8 + SUBLINE_H + GAP + STEPS_H + GAP + TILES_H + GAP + CHART_H + PAD
KPH_PER_MPH = 1.609344
# the detected module's table, in the chart's place (a module with a row has no table): its title, a header and four
# reads fit CHART_H
TABLE_ROW_H = 52
TABLE_COLUMNS = (("Read", 0.), ("Part number", 0.32), ("Database", 0.70))  # header, left edge as a share of the width
TABLE_COL_GAP = 24


def card_height(v: sdb.View) -> int:
  return CARD_H_MAX if v.module_limit is not None or v.detected else CARD_H_MAX - CHART_H - GAP


class SteeringDatabaseCard(Widget):
  # SectionScroller: not part of the section above it, drawn full width under it
  OUTSIDE_SECTIONS = True

  def __init__(self):
    super().__init__()
    self._view = sdb.view(None, True)
    self._metric = False
    self._bold = gui_app.font(FontWeight.BOLD)
    self._medium = gui_app.font(FontWeight.MEDIUM)
    self._resize()

  def set_view(self, view: sdb.View, metric: bool) -> None:
    self._view, self._metric = view, metric
    self._resize()

  def _resize(self) -> None:
    self._rect.height = card_height(self._view) + 2 * COLLAPSIBLE_CARD_MARGIN_Y

  def set_parent_rect(self, parent_rect: rl.Rectangle) -> None:
    super().set_parent_rect(parent_rect)
    self._rect.width = parent_rect.width

  def _text(self, text: str, x: float, y: float, size: int, color: rl.Color, bold: bool = False) -> float:
    font = self._bold if bold else self._medium
    rl.draw_text_ex(font, text, rl.Vector2(x, y), size, 0, color)
    return measure_text_cached(font, text, size).x

  def _pill(self, text: str, right: float, cy: float, tone: str) -> None:
    w = measure_text_cached(self._bold, text, PILL_SIZE).x + 48
    h = PILL_SIZE + 26
    r = rl.Rectangle(right - w, cy - h / 2, w, h)
    rl.draw_rectangle_rounded(r, 1.0, 16, tint(TONES[tone], 50))
    self._text(text, r.x + 24, cy - PILL_SIZE / 2 - 2, PILL_SIZE, TONES[tone], bold=True)

  def _render(self, rect: rl.Rectangle) -> None:
    if self._parent_rect is not None and (rect.y + rect.height <= self._parent_rect.y or
                                          rect.y >= self._parent_rect.y + self._parent_rect.height):
      return
    v = self._view
    card = rl.Rectangle(rect.x + COLLAPSIBLE_CARD_MARGIN_X, rect.y + COLLAPSIBLE_CARD_MARGIN_Y,
                        rect.width - 2 * COLLAPSIBLE_CARD_MARGIN_X, card_height(v))
    rl.draw_rectangle_rounded(card, min(1.0, 60 / max(card.height, 1)), 12, CARD_BG)
    x, w = card.x + PAD, card.width - 2 * PAD
    y = card.y + PAD

    # title and the module's place in the database
    self._text("Steering Database", x, y + (TITLE_H - TITLE_SIZE) / 2, TITLE_SIZE, WHITE, bold=True)
    self._pill(v.level, x + w, y + TITLE_H / 2, v.level_tone)
    y += TITLE_H + 8
    self._text(fit(self._medium, v.subline, TEXT_SIZE, w), x, y + (SUBLINE_H - TEXT_SIZE) / 2, TEXT_SIZE,
               LABEL if v.subline_tone == sdb.IDLE else TONES[v.subline_tone])
    y += SUBLINE_H + GAP

    self._draw_steps(v, rl.Rectangle(x, y, w, STEPS_H))
    y += STEPS_H + GAP
    self._draw_tiles(v, rl.Rectangle(x, y, w, TILES_H))
    y += TILES_H + GAP
    if v.module_limit is not None:
      self._draw_chart(v, rl.Rectangle(x, y, w, CHART_H))
    elif v.detected:
      self._draw_detected(v, rl.Rectangle(x, y, w, CHART_H))

  def _draw_steps(self, v: sdb.View, r: rl.Rectangle) -> None:
    """The three checks, joined by a line in the earlier step's tone, then who steered as a pill."""
    cy = r.y + r.height / 2
    steers_w = measure_text_cached(self._bold, v.steers, PILL_SIZE).x + 48
    slot = (r.width - steers_w) / len(v.steps)
    for i, step in enumerate(v.steps):
      color = TONES[sdb.STEP_TONES[step.state]]
      cx = r.x + i * slot + STEP_R
      label_x = cx + STEP_R + 16
      label = fit(self._medium, step.label, TEXT_SIZE, slot - 2 * STEP_R - 48)
      label_w = measure_text_cached(self._medium, label, TEXT_SIZE).x
      line_x0, line_x1 = label_x + label_w + 20, r.x + (i + 1) * slot - 20
      if line_x1 > line_x0:
        rl.draw_line_ex(rl.Vector2(line_x0, cy), rl.Vector2(line_x1, cy), 4, tint(color, 160 if step.state == sdb.DONE else 70))
      self._draw_mark(step.state, cx, cy, color)
      self._text(label, label_x, cy - TEXT_SIZE / 2 - 2, TEXT_SIZE, WHITE if step.state != sdb.TODO else LABEL)
    self._pill(v.steers, r.x + r.width, cy, v.steers_tone)

  @staticmethod
  def _draw_mark(state: str, cx: float, cy: float, color: rl.Color) -> None:
    if state == sdb.TODO:
      rl.draw_ring(rl.Vector2(cx, cy), STEP_R - 4, STEP_R, 0, 360, 36, color)
      return
    rl.draw_circle_v(rl.Vector2(cx, cy), STEP_R, color)
    ink = rl.Color(20, 20, 20, 255)
    if state == sdb.DONE:
      pts = [rl.Vector2(cx - 11, cy + 1), rl.Vector2(cx - 3, cy + 9), rl.Vector2(cx + 12, cy - 8)]
      rl.draw_line_ex(pts[0], pts[1], 5, ink)
      rl.draw_line_ex(pts[1], pts[2], 5, ink)
    elif state == sdb.FAIL:
      rl.draw_line_ex(rl.Vector2(cx - 9, cy - 9), rl.Vector2(cx + 9, cy + 9), 5, ink)
      rl.draw_line_ex(rl.Vector2(cx - 9, cy + 9), rl.Vector2(cx + 9, cy - 9), 5, ink)
    else:  # waiting: a clock's hands
      rl.draw_line_ex(rl.Vector2(cx, cy - 12), rl.Vector2(cx, cy), 5, ink)
      rl.draw_line_ex(rl.Vector2(cx, cy), rl.Vector2(cx + 9, cy + 5), 5, ink)

  def _draw_tiles(self, v: sdb.View, r: rl.Rectangle) -> None:
    n = len(v.tiles)
    tw = (r.width - (n - 1) * TILE_GAP) / n
    for i, tile in enumerate(v.tiles):
      t = rl.Rectangle(r.x + i * (tw + TILE_GAP), r.y, tw, r.height)
      rl.draw_rectangle_rounded(t, 0.22, 12, TILE_BG)
      self._text(fit(self._medium, tile.label, TEXT_SIZE, tw - 56), t.x + 28, t.y + 22, TEXT_SIZE, LABEL)
      color = WHITE if tile.tone == sdb.IDLE else TONES[tile.tone]
      self._text(fit(self._bold, tile.value, VALUE_SIZE, tw - 56), t.x + 28, t.y + 22 + TEXT_SIZE + 14, VALUE_SIZE, color,
                 bold=True)

  def _draw_detected(self, v: sdb.View, r: rl.Rectangle) -> None:
    """What the steering module answered, read by read, for software the database has no row for: the car's fingerprint
    on the title line, then the reads with their part numbers and what the database knows of each."""
    rl.draw_rectangle_rounded(r, 0.12, 12, TILE_BG)
    inner = rl.Rectangle(r.x + 28, r.y + 16, r.width - 56, r.height - 32)
    title_y = inner.y + (LEGEND_H - TEXT_SIZE) / 2
    title_w = self._text("Detected steering module", inner.x, title_y, TEXT_SIZE, LABEL)
    if v.detected_car:
      car = fit(self._medium, v.detected_car, TEXT_SIZE, inner.width - title_w - 60)
      self._text(car, inner.x + inner.width - measure_text_cached(self._medium, car, TEXT_SIZE).x, title_y, TEXT_SIZE, LABEL)

    lefts = [inner.x + inner.width * share for _, share in TABLE_COLUMNS]
    widths = [right - left - TABLE_COL_GAP for left, right in zip(lefts, lefts[1:] + [inner.x + inner.width + TABLE_COL_GAP], strict=True)]
    y = inner.y + LEGEND_H + 12
    for (header, _), left in zip(TABLE_COLUMNS, lefts, strict=True):
      self._text(header, left, y + (TABLE_ROW_H - TEXT_SIZE) / 2, TEXT_SIZE, AXIS_TEXT)
    y += TABLE_ROW_H
    for part in v.detected:
      rl.draw_line_ex(rl.Vector2(inner.x, y), rl.Vector2(inner.x + inner.width, y), 2, GRID)
      text_y = y + (TABLE_ROW_H - TEXT_SIZE) / 2
      answered = part.value != sdb.NOT_ANSWERED
      self._text(fit(self._medium, part.read, TEXT_SIZE, widths[0]), lefts[0], text_y, TEXT_SIZE, WHITE)
      self._text(fit(self._bold if answered else self._medium, part.value, TEXT_SIZE, widths[1]), lefts[1], text_y, TEXT_SIZE,
                 WHITE if answered else LABEL, bold=answered)
      self._text(fit(self._bold, part.database, TEXT_SIZE, widths[2]), lefts[2], text_y, TEXT_SIZE,
                 LABEL if part.tone == sdb.IDLE else TONES[part.tone], bold=True)
      y += TABLE_ROW_H

  def _draw_chart(self, v: sdb.View, r: rl.Rectangle) -> None:
    """The module's limit (solid) against the planner's limit for a module the database lacks (dashed), in g, over speed in the driver's units."""
    module = v.module_limit
    assert module is not None
    rl.draw_rectangle_rounded(r, 0.12, 12, TILE_BG)
    inner = rl.Rectangle(r.x + 28, r.y + 16, r.width - 56, r.height - 32)

    # title left, legend right
    self._text("Turning limit by speed", inner.x, inner.y + (LEGEND_H - TEXT_SIZE) / 2, TEXT_SIZE, LABEL)
    legend = (("Your module", ACCENT, False), ("Unknown module", NO_ROW_LINE, True))
    lx = inner.x + inner.width
    for name, color, dashed in reversed(legend):
      tw = measure_text_cached(self._medium, name, TEXT_SIZE).x
      lx -= tw
      self._text(name, lx, inner.y + (LEGEND_H - TEXT_SIZE) / 2, TEXT_SIZE, LABEL)
      lx -= 70
      ly = inner.y + LEGEND_H / 2
      self._polyline([(lx, ly), (lx + 56, ly)], color, dashed)
      lx -= 40

    plot = rl.Rectangle(inner.x + Y_LABELS_W, inner.y + LEGEND_H + 32, inner.width - Y_LABELS_W - 20,
                        inner.height - LEGEND_H - 32 - X_LABELS_H)
    top_g = math.ceil(max(max(module.lat_accel), max(v.no_row_limit.lat_accel)) / sdb.GRAVITY * 10 + 0.5) / 10

    def px(kph: float) -> float:
      return plot.x + plot.width * min(kph, sdb.CHART_MAX_KPH) / sdb.CHART_MAX_KPH

    def py(accel: float) -> float:
      return plot.y + plot.height * (1 - accel / sdb.GRAVITY / top_g)

    for i in range(round(top_g * 10) + 1):
      g = i / 10
      gy = plot.y + plot.height * (1 - g / top_g)
      rl.draw_line_ex(rl.Vector2(plot.x, gy), rl.Vector2(plot.x + plot.width, gy), 2, GRID)
      if i % 2:
        continue  # a line every 0.1 g, a label every 0.2 g: 40 px text needs the room
      label = f"{g:.1f} g"
      lw = measure_text_cached(self._medium, label, TEXT_SIZE).x
      self._text(label, plot.x - 24 - lw, gy - TEXT_SIZE / 2 - 2, TEXT_SIZE, AXIS_TEXT)

    unit, step = ("km/h", 40) if self._metric else ("mph", 25)
    per_unit = 1. if self._metric else KPH_PER_MPH
    top_unit = sdb.CHART_MAX_KPH / per_unit
    ticks = [t for t in range(0, int(top_unit) + step, step) if t <= top_unit + 1]  # 100 mph is 160.9 km/h
    for i, value in enumerate(ticks):
      label = f"{value} {unit}" if i == len(ticks) - 1 else str(value)
      lw = measure_text_cached(self._medium, label, TEXT_SIZE).x
      tx = px(value * per_unit)
      tx = min(tx - (0 if i == 0 else lw / 2), plot.x + plot.width - lw)
      self._text(label, tx, plot.y + plot.height + 8, TEXT_SIZE, AXIS_TEXT)

    samples = [sdb.CHART_MAX_KPH * i / 64 for i in range(65)]
    self._polyline([(px(k), py(sdb.at(v.no_row_limit, k))) for k in samples], NO_ROW_LINE, dashed=True)
    self._polyline([(px(k), py(sdb.at(module, k))) for k in samples], ACCENT, dashed=False)

  @staticmethod
  def _polyline(points: list[tuple[float, float]], color: rl.Color, dashed: bool) -> None:
    dash, gap, carry, drawing = 18., 12., 0., True
    for (x0, y0), (x1, y1) in zip(points, points[1:], strict=False):
      length = math.hypot(x1 - x0, y1 - y0)
      if not dashed:
        rl.draw_line_ex(rl.Vector2(x0, y0), rl.Vector2(x1, y1), LINE_W, color)
        rl.draw_circle_v(rl.Vector2(x1, y1), LINE_W / 2, color)
        continue
      pos = 0.
      while pos < length:
        run = min((dash if drawing else gap) - carry, length - pos)
        if drawing and length > 0:
          a, b = pos / length, (pos + run) / length
          rl.draw_line_ex(rl.Vector2(x0 + (x1 - x0) * a, y0 + (y1 - y0) * a), rl.Vector2(x0 + (x1 - x0) * b, y0 + (y1 - y0) * b),
                          LINE_W - 2, color)
        pos += run
        carry += run
        if carry >= (dash if drawing else gap) - 1e-6:
          carry, drawing = 0., not drawing
