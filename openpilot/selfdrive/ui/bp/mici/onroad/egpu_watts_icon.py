"""BluePilot: eGPU (Chestnut) badge for the MICI onroad view, upper right above the complication.

The eGPU logo with the GPU's current power draw printed where the "GPU" lettering normally is.
Drawn in the icon style only (BPEgpuBadgeStyle; egpu_badge_bp.py draws the badge style).
Shown while the big model is running on the eGPU (ChestnutState.ACTIVE), while External GPU Badge (BPEgpuBadge) is not off.
While it loads (ChestnutState.LOADING) the plain white GPU logo pulses instead, the same way the
home screen's GPU icon does; while JetLink connects, the logo says what it is set to connect to (USB or iOS).
When the big model tried to load and failed (ChestnutState.FAILED, so the small model
is driving) the orange GPU logo from the home screen shows, whatever the wattage toggle says.

Power comes from chestnutState.powerDrawW (hardwared, 10 Hz), which carries the SMU's
AverageSocketPower that modeld samples. modeld only re-reads the SMU every 100 sends (~10 s),
so the number steps rather than tracks.

Under the wattage a rounded bar shows GPU utilization (chestnutState.gpuUsagePercent, the SMU's AverageGfxActivity), and
beside the logo's connector tab the GPU hotspot temperature (chestnutState.tempC), green to 60 C, then yellow and
orange to red at 90 C. Both come from the same ~10 s SMU
sample, so the bar's fill is smoothed to glide between steps.
"""
import math

import raylib_nb as rl

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.bluepilot.system.bluetooth import egpu_share
from openpilot.common.params import Params
from openpilot.selfdrive.ui.bp.lib.egpu_badge import Badge, BadgeMode, BadgeReader, BadgeStyle, read_mode
from openpilot.selfdrive.ui.bp.lib.egpu_watts import (LINK_COLORS, badge_mode, failure_reason, icon_view, jetlink_mode, loading_text,
                                                      temp_color, temp_text, usage_fraction, watts_text)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# Source art is 144x107 (icons_mici/chestnut_green.png with the letters filled in).
ICON_W = 80
ICON_H = round(ICON_W * 107 / 144)
FAILED_H = round(ICON_W * 40 / 68)           # icons_mici/chestnut_orange.png is 68x40 (the home screen's failed icon)
FAILED_OPACITY = 0.95
REASON_FONT_SIZE = 20
REASON_COLOR = rl.Color(255, 176, 60, 255)
LOADING_COLOR = rl.Color(235, 235, 235, 255)
REASON_GAP = 2
# Screen-body area of the logo (where "GPU" sits), as fractions of the icon.
BODY_CENTER_Y = 0.33
TARGET_CENTER_Y = 0.39   # with no bar under it, where the loading art's own lettering sits
TEXT_MAX_W = 0.80
TEXT_MAX_H = 0.44

# Utilization bar inside the screen body, under the wattage (fractions of the icon).
BAR_CENTER_Y = 0.64
BAR_W = 0.70
BAR_H = 6
BAR_TRACK_COLOR = rl.Color(12, 20, 16, 70)
BAR_FILL_COLOR = rl.Color(12, 20, 16, 235)
# Temperature beside the connector tab (the tab ends at 0.54 of the width; its middle is 0.935 of the height).
TEMP_FONT_SIZE = 19
TEMP_OVERHANG = 3        # how far the temperature may run past the icon's right edge (into the backdrop padding)
TEMP_LEFT_X = 0.58
TAB_END_X = 0.54         # right end of the connector tab
TAB_GAP = 3              # px kept between the tab and the temperature
TEMP_CENTER_Y = 0.935
MAX_FONT_SIZE = 40

# Lines up with MiciComplication's column (WIDTH 80, 5 px from the right edge).
COMPLICATION_W = 80
RIGHT_MARGIN = 5
TOP_MARGIN = 14
TEXT_CLEARANCE = 10  # gap kept between alert text and the badge

# Subtle dark rounded backdrop behind the running badge so the temperature (on the road) always reads.
BACKDROP_PAD = 4
BACKDROP_RADIUS = 10
BACKDROP_COLOR = rl.Color(0, 0, 0, 90)

TEXT_COLOR = rl.Color(12, 20, 16, 235)
# Partly see-through so the road shows behind it; the text keeps a little more weight than the logo.
ICON_OPACITY = 0.6
TEXT_OPACITY = 0.85
PARAM_REFRESH_FRAMES = 60

# Loading pulse, same as the home screen (mici/layouts/home.py): 0.35..1.0 at 6 rad/s.
PULSE_MIN = 0.35
PULSE_RATE = 6.0


class EgpuWattsIcon(Widget):
  def __init__(self, scale: float = 1.0):
    super().__init__()
    self._s = scale
    self._icon_opacity = ICON_OPACITY  # see-through over the road; a panel with no road behind it draws it opaque
    self._icon_w, self._icon_h = round(ICON_W * scale), round(ICON_H * scale)
    self._failed_h = round(FAILED_H * scale)
    self._params = Params()
    self._enabled = read_mode(self._params) != BadgeMode.off
    self._param_counter = 0
    self._texture: rl.Texture = gui_app.texture("../../../bluepilot/assets/icons_mici/bp_egpu_blank.png", self._icon_w, self._icon_h)
    self._loading_texture: rl.Texture = gui_app.texture("icons_mici/chestnut.png", self._icon_w, self._icon_h)
    self._failed_texture: rl.Texture = gui_app.texture("icons_mici/chestnut_orange.png", self._icon_w, self._failed_h)
    # the same art with LINK where GPU is, for a JetLink host
    self._link_loading_texture: rl.Texture = gui_app.texture("../../../bluepilot/assets/icons_mici/bp_egpu_link_loading.png", self._icon_w, self._icon_h)
    # the loading art with no lettering, for what JetLink is set to connect to
    self._link_connecting_texture: rl.Texture = gui_app.texture("../../../bluepilot/assets/icons_mici/bp_egpu_blank_loading.png", self._icon_w, self._icon_h)
    self._link_failed_texture: rl.Texture = gui_app.texture("../../../bluepilot/assets/icons_mici/bp_egpu_link_failed.png", self._icon_w, self._failed_h)
    self._font: rl.Font = gui_app.font(FontWeight.BOLD)
    self._alpha_filter = FirstOrderFilter(0.0, 0.15, 1 / gui_app.target_fps)
    self._watts: float | None = None
    self._usage: float | None = None
    self._temp_c: float | None = None
    self._usage_filter = FirstOrderFilter(0.0, 0.5, 1 / gui_app.target_fps)
    self._reason = "FAILED"
    self._reader = BadgeReader(self._params)
    self._link: Badge | None = None   # JetLink's badge while a JetLink host is on the port, else None
    self._share = egpu_share.IconShare()  # to BP view on the phone, while it streams

  def _update_state(self) -> None:
    self._param_counter += 1
    if self._param_counter >= PARAM_REFRESH_FRAMES:
      self._param_counter = 0
      self._enabled = read_mode(self._params) != BadgeMode.off

    badge = self._reader.update()
    self._link = badge if self._reader.jetlink else None

    sm = ui_state.sm
    if sm.alive["chestnutState"] and sm.valid["chestnutState"] and sm["chestnutState"].powerDrawW > 0:
      self._watts = sm["chestnutState"].powerDrawW
    elif not sm.alive["chestnutState"]:
      self._watts = None
    if sm.alive["chestnutState"] and sm.valid["chestnutState"]:
      cs_now = sm["chestnutState"]
      self._usage = float(cs_now.gpuUsagePercent)
      self._temp_c = float(cs_now.tempC) if cs_now.tempC > 0 else self._temp_c
    elif not sm.alive["chestnutState"]:
      self._usage = None
      self._temp_c = None

    # why the big model failed, from what the eGPU board reports (shown under the failure icon)
    alive = bool(sm.alive["chestnutState"] and sm.valid["chestnutState"])
    cs = sm["chestnutState"]
    self._reason = failure_reason(present=bool(sm["deviceState"].chestnutPresent), supply_mv=int(cs.supplyVoltage) if alive else 0,
                                  supply_fault=bool(cs.supplyFault) if alive else False, ltssm=int(cs.pcieLtssm) if alive else 0,
                                  state_alive=alive)
    mode, link = self._mode()
    self._share.update(icon_view(mode, link, self._watts, self._temp_c, self._usage, self._reason))

  def update_share(self) -> None:
    """Brings the state BP view shows up to date without drawing: a road view's BP view screen draws no icon."""
    self._update_state()

  @property
  def shown(self) -> bool:
    return self._alpha_filter.x >= 1e-2

  def reserved_right(self) -> float:
    """Width from the content rect's right edge that other top-of-screen text should avoid while the badge shows."""
    if self._alpha_filter.x < 1e-2:
      return 0.0
    return RIGHT_MARGIN + COMPLICATION_W / 2 + ICON_W / 2 + TEXT_CLEARANCE

  def _anchor(self, rect: rl.Rectangle) -> tuple[float, float]:
    """(column center x, icon top y)."""
    return rect.x + rect.width - RIGHT_MARGIN - COMPLICATION_W / 2, rect.y + TOP_MARGIN

  def watts_text(self) -> str:
    return watts_text(self._watts)

  def _draw_caption(self, text: str, color: rl.Color, center_x: float, top: float, alpha: float, right: float) -> None:
    """A word under the icon (why it failed, or that it is loading), with a shadow, kept left of `right`."""
    s = self._s
    size = round(REASON_FONT_SIZE * s)
    width = measure_text_cached(self._font, text, size).x
    pos = rl.Vector2(min(center_x - width / 2, right - width), top + REASON_GAP * s)
    rl.draw_text_ex(self._font, text, rl.Vector2(pos.x + s, pos.y + s), size, 0, rl.Color(0, 0, 0, int(160 * alpha)))
    rl.draw_text_ex(self._font, text, pos, size, 0, rl.Color(color.r, color.g, color.b, int(255 * alpha)))

  def _draw_screen_text(self, text: str, center_x: float, y: float, alpha: float, center_y: float = BODY_CENTER_Y) -> None:
    """Text in the logo's screen, where the "GPU" lettering goes, shrunk to fit."""
    font_size = round(MAX_FONT_SIZE * self._s)
    size = measure_text_cached(self._font, text, font_size)
    scale = min(1.0, self._icon_w * TEXT_MAX_W / max(size.x, 1), self._icon_h * TEXT_MAX_H / max(size.y, 1))
    if scale < 1.0:
      font_size = int(font_size * scale)
      size = measure_text_cached(self._font, text, font_size)
    pos = rl.Vector2(center_x - size.x / 2, y + self._icon_h * center_y - size.y / 2)
    rl.draw_text_ex(self._font, text, pos, font_size, 0,
                    rl.Color(TEXT_COLOR.r, TEXT_COLOR.g, TEXT_COLOR.b, int(TEXT_COLOR.a * TEXT_OPACITY * alpha)))

  def _mode(self) -> tuple[str | None, Badge | None]:
    """What to draw (None for nothing), and JetLink's badge when it is JetLink's; nothing in the badge style."""
    if self._reader.style != BadgeStyle.icon:
      return None, None
    mode = badge_mode(ui_state.chestnut_state.value, bool(self._enabled))
    if mode is None and self._link is not None:   # JetLink's: the same icon with LINK where the wattage goes
      return jetlink_mode(self._link), self._link
    return mode, None

  def _render(self, rect: rl.Rectangle) -> None:
    mode, link = self._mode()
    loading = mode == "loading"
    alpha = self._alpha_filter.update(1.0 if mode is not None else 0.0)
    if alpha < 1e-2:
      return

    s = self._s
    column_center_x, y = self._anchor(rect)
    x = column_center_x - self._icon_w / 2

    if mode == "failed":
      rl.draw_texture_ex(self._link_failed_texture if link is not None else self._failed_texture, rl.Vector2(x, y), 0.0, 1.0,
                         rl.Color(255, 255, 255, int(255 * FAILED_OPACITY * alpha)))
      self._draw_caption(link.label if link is not None else self._reason, REASON_COLOR, column_center_x, y + self._failed_h, alpha, rect.x + rect.width)
      return

    if loading:
      pulse = PULSE_MIN + (1.0 - PULSE_MIN) * (0.5 - 0.5 * math.cos(rl.get_time() * PULSE_RATE))
      target = loading_text(link)
      link_texture = self._link_connecting_texture if target else self._link_loading_texture
      rl.draw_texture_ex(link_texture if link is not None else self._loading_texture, rl.Vector2(x, y), 0.0, 1.0,
                         rl.Color(255, 255, 255, int(255 * self._icon_opacity * pulse * alpha)))
      if target:
        self._draw_screen_text(target, column_center_x, y, pulse * alpha, TARGET_CENTER_Y)
      self._draw_caption(link.label if link is not None else "LOADING", LOADING_COLOR, column_center_x, y + self._icon_h, alpha, rect.x + rect.width)
      return

    # temperature placement first: the backdrop has to cover it
    t = link.label if link is not None else temp_text(self._temp_c)
    icon_w, icon_h, pad = self._icon_w, self._icon_h, BACKDROP_PAD * s
    temp_font = round(TEMP_FONT_SIZE * s)
    tsize = measure_text_cached(self._font, t, temp_font)
    room = icon_w + TEMP_OVERHANG * s - icon_w * TAB_END_X - TAB_GAP * s
    if tsize.x > room:  # "100°" and up: shrink to stay clear of the tab
      temp_font = int(temp_font * room / tsize.x)
      tsize = measure_text_cached(self._font, t, temp_font)
    tx = min(x + icon_w * TEMP_LEFT_X, x + icon_w + TEMP_OVERHANG * s - tsize.x)
    tpos = rl.Vector2(tx, y + icon_h * TEMP_CENTER_Y - tsize.y / 2)

    left, top = x - pad, y - pad
    right = max(x + icon_w, tpos.x + tsize.x) + pad
    bottom = max(y + icon_h, tpos.y + tsize.y) + pad / 2
    backdrop = rl.Rectangle(left, top, right - left, bottom - top)
    roundness = min(1.0, 2 * BACKDROP_RADIUS * s / min(backdrop.width, backdrop.height))
    rl.draw_rectangle_rounded(backdrop, roundness, 12, rl.Color(BACKDROP_COLOR.r, BACKDROP_COLOR.g, BACKDROP_COLOR.b, int(BACKDROP_COLOR.a * alpha)))

    rl.draw_texture_ex(self._texture, rl.Vector2(x, y), 0.0, 1.0, rl.Color(255, 255, 255, int(255 * self._icon_opacity * alpha)))

    self._draw_screen_text("LINK" if link is not None else self.watts_text(), column_center_x, y, alpha)

    # utilization bar: a rounded track with the fill drawn over it
    fill = self._usage_filter.update(usage_fraction(None if link is not None else self._usage))
    bar_w, bar_h = icon_w * BAR_W, BAR_H * s
    bar = rl.Rectangle(column_center_x - bar_w / 2, y + icon_h * BAR_CENTER_Y - bar_h / 2, bar_w, bar_h)
    rl.draw_rectangle_rounded(bar, 1.0, 8, rl.Color(BAR_TRACK_COLOR.r, BAR_TRACK_COLOR.g, BAR_TRACK_COLOR.b, int(BAR_TRACK_COLOR.a * alpha)))
    if fill * bar_w >= 1.0:
      fill_w = max(fill * bar_w, bar_h)  # never narrower than the rounded ends
      rl.draw_rectangle_rounded(rl.Rectangle(bar.x, bar.y, fill_w, bar_h), 1.0, 8,
                                rl.Color(BAR_FILL_COLOR.r, BAR_FILL_COLOR.g, BAR_FILL_COLOR.b, int(BAR_FILL_COLOR.a * TEXT_OPACITY * alpha)))

    # temperature beside the connector tab, colored by heat, with a shadow
    rl.draw_text_ex(self._font, t, rl.Vector2(tpos.x + s, tpos.y + s), temp_font, 0, rl.Color(0, 0, 0, int(160 * alpha)))
    t_color = LINK_COLORS[link.level] if link is not None else temp_color(self._temp_c)
    rl.draw_text_ex(self._font, t, tpos, temp_font, 0, rl.Color(*t_color, int(255 * alpha)))
