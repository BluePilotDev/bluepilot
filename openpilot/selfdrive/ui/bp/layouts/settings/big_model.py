"""
BluePilot TICI: the Big Model settings panel, above BluePilot in the settings sidebar. One place for a big driving model
on the USB-C port, JetLink's host or a chestnut.

Left, top to bottom: the header (what the hardware is, how it is linked), a card for each model (what it does now,
which is where the state shows), and one main card: the readings as gauges with the last minute's trend under each,
the build's progress, or why there is no reading, with Wake when the Jetson sleeps. Right, the full height: a shortcut
card for each setting that applies to what is there, its value on it (Charge Phone with the iOS link, Heat Bar with a
chestnut). The Onroad Badge's card previews the badge as it would show now, the Heat Bar's the heat it would fill.

A tap on a card opens its choices (Link, Onroad Badge), the Models panel's big-model picker (Big Model), a confirm that
says what it does (Charge Phone), or turns it over (Heat Bar). The "i" on a card explains it. The link, the pick and
Charge Phone change parked only: driving their cards show a lock, and a tap explains them.

What it shows is big_model_panel.view (pure), from big_model_panel_reader.PanelReader (every read on a timer, and the
trends). The settings are read on a 1 s timer and on show, and written on a tap.

Laid out for the 1560x1030 panel area of the comma 3X's 2160x1080 screen; text is 40 or larger, but for the badge's
preview, which is the onroad badge drawn small.
"""
import math
import time
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
import raylib_nb as rl

from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.bp.lib import big_model_panel as bmp
from openpilot.selfdrive.ui.bp.lib import driving_models as dm
from openpilot.selfdrive.ui.bp.lib import egpu_badge, jetlink_settings
from openpilot.selfdrive.ui.bp.lib.big_model_panel_reader import TREND_LEN, PanelReader
from openpilot.selfdrive.ui.bp.layouts.settings.big_model_log import BigModelLogLayout
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import TONE_COLORS, fit, tint
from openpilot.selfdrive.ui.bp.onroad.egpu_badge_bp import EgpuBadgeBP
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.selfdrive.ui.bp.widgets.confirm_dialog_bp import ConfirmDialogBP, alert_dialog_bp
from openpilot.system.ui.widgets.option_dialog import MultiOptionDialog
import itertools

CARD = rl.Color(21, 21, 21, 255)
SUB = rl.Color(31, 31, 31, 255)
WELL = rl.Color(22, 22, 22, 255)
TRACK = rl.Color(44, 44, 44, 255)
GRID = rl.Color(40, 40, 40, 255)
DIM = rl.Color(150, 150, 150, 255)
MUTED = rl.Color(200, 200, 200, 255)
SELECTED = rl.Color(70, 91, 234, 255)
DARK_TEXT = rl.Color(17, 17, 17, 255)
RADIUS = 28

GAP = 24
PAD = 28
COLUMN_W = 404
TILE_GAP = 16
HERO_H = 150
MODELS_H = 206
BADGE_H = 56
ICON = 110
MODEL_PAD = 22
RING_R = 82
RING_W = 15
METRICS_H = 110
ACTION_W, ACTION_H = 280, 92

# a shortcut card: its icon and name, its value, then a line or a preview, from its top (a short card's rows are
# closer: COMPACT_SHIFT higher from the value down)
TILE_PAD = 22
TILE_ICON = 34
TILE_LABEL_Y = 20
TILE_VALUE_Y = 76
TILE_BOTTOM_Y = 146
COMPACT_TILE_H = 220
COMPACT_SHIFT = 8
HELP_R = 14
HELP_HIT = 84
PREVIEW_SCALE = 0.5

HEADER_SIZE = 48
TEXT_SIZE = 40
NAME_SIZE = 44
TITLE_SIZE = 56
MODEL_NAME_SIZE = 48
VALUE_SIZE = 52
BIG_SIZE = 120
LINE_H = 48

# a trend's height spans at least this share of its newest reading (and 1 unit), so a steady reading's noise stays flat
TREND_SPAN = 0.1

ICON_PATH = "../../../bluepilot/assets/offroad/icon_big_model.png"
SETTINGS_PERIOD_S = 1.0

LINK, PICK, CHARGE, BADGE, STYLE, BAR, JETSON = 'link', 'pick', 'charge', 'badge', 'style', 'bar', 'jetson'
TITLES = {LINK: "Link", PICK: "Big Model", CHARGE: "Charge Phone", BADGE: "Onroad Badge", STYLE: "Badge Style", BAR: "Heat Bar",
          JETSON: "Jetson"}
HELP = {
  LINK: (jetlink_settings.TITLE, jetlink_settings.DESCRIPTION),
  PICK: ("Big Model", "The big model JetLink's host or the chestnut runs, from the Models panel's big-model list. "
                      + "Change parked only."),
  CHARGE: (jetlink_settings.CHARGE_PHONE_TITLE, jetlink_settings.CHARGE_PHONE_DESCRIPTION),
  BADGE: ("Onroad Badge", "Show the chestnut's or JetLink's state in the lower right while driving: green while the "
                          + "big model drives, orange when it runs hot or slow, red when it is lost and the small "
                          + "model drives. Warnings shows it only when orange or red."),
  STYLE: ("Badge Style", "Badge: the colored badge in the lower right, with the power draw and one word under it. "
                        + "Icon: the eGPU logo under the steering wheel, with the power draw, the GPU's load and its "
                        + "temperature, or LINK for JetLink. It needs the Onroad Badge on."),
  BAR: ("Heat Bar", "Fill a bar in the badge as the chestnut's GPU nears its temperature limit, in place of the "
                    + "temperature under it. It needs the Onroad Badge on, in the Badge style."),
  JETSON: ("Jetson", "The Jetson sleeps after a minute with nothing to do, and wakes for a drive. Wake it to read it "
                     + "parked: it stays awake while this panel is open."),
}
# under a card's value, one line on its card (360 wide): what each link is for, where the big model runs, ...
LINK_CAPTIONS = {0: "Port free for ADB", 1: "Jetson, Mac or PC", 2: "iPhone or iPad"}
JETSON_CAPTIONS = {bmp.AWAKE: "Kept awake here", bmp.ASLEEP: "Tap to wake it", bmp.WAKING: "About 10 seconds"}
PARKED_ONLY = "Parked only"
ACTION_LABELS = {bmp.WAKE: "Wake", bmp.LOG: "View log"}
# a notice's button on a strip under a reading: the strip keeps its text beside it
STRIP_ACTION_W, STRIP_ACTION_H = 260, 72
IOS_LINK = next(i for i, label in jetlink_settings.LINK_LABELS.items() if label == "iOS")
NOTICE_MARKS = {dm.ERROR: "!", dm.WORK: "!"}
# a model with no engine line under its name says where it runs, and so does the Big Model card
RUNS_ON = {bmp.JETLINK: "Runs on the host", bmp.CHESTNUT: "Runs on the chestnut"}
PICK_CAPTIONS = {bmp.JETLINK: "Built on the host", bmp.CHESTNUT: "On the chestnut"}
# a model card's label when its state's pill needs the room
SHORT_LABELS = {"Big model": "Big"}


def _font(weight: FontWeight = FontWeight.MEDIUM) -> rl.Font:
  return gui_app.font(weight)


def _text(text: str, x: float, y: float, size: int, color: rl.Color, weight: FontWeight = FontWeight.MEDIUM) -> None:
  rl.draw_text_ex(_font(weight), text, rl.Vector2(x, y), size, 0, color)


def _width(text: str, size: int, weight: FontWeight = FontWeight.MEDIUM) -> float:
  return measure_text_cached(_font(weight), text, size).x


def _centered(text: str, cx: float, y: float, size: int, color: rl.Color, weight: FontWeight = FontWeight.MEDIUM) -> None:
  _text(text, cx - _width(text, size, weight) / 2, y, size, color, weight)


# a pill: its dot's center and its text from its left edge, and the room after the text
PILL_DOT_X, PILL_TEXT_X, PILL_END = 26, 42, 16


def _badge_width(text: str) -> float:
  return _width(text, TEXT_SIZE, FontWeight.SEMI_BOLD) + PILL_TEXT_X + PILL_END


def _hit(rect: rl.Rectangle | None, pos: MousePos) -> bool:
  return rect is not None and rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), rect)


def _lines(text: str, size: int, width: float, most: int, weight: FontWeight = FontWeight.MEDIUM) -> list[str]:
  """`text` wrapped to `width`, at most `most` lines, the last cut to fit."""
  font = _font(weight)
  lines = wrap_text(font, text, size, width)
  if len(lines) > most:
    lines = lines[:most - 1] + [fit(font, " ".join(lines[most - 1:]), size, width)]
  return lines


def _roundness(rect: rl.Rectangle, radius: float) -> float:
  return min(1.0, 2 * radius / max(min(rect.width, rect.height), 1))


def _card(rect: rl.Rectangle, color: rl.Color = CARD, radius: float = RADIUS) -> None:
  rl.draw_rectangle_rounded(rect, _roundness(rect, radius), 12, color)


def _outline(rect: rl.Rectangle, color: rl.Color, radius: float = RADIUS, thick: float = 3) -> None:
  rl.draw_rectangle_rounded_lines_ex(rect, _roundness(rect, radius), 12, thick, color)


def _sweep(rect: rl.Rectangle, color: rl.Color) -> None:
  """A bar with no measure: a segment sweeps the track."""
  rl.draw_rectangle_rounded(rect, 1.0, 10, TRACK)
  seg = rect.width * 0.25
  x = rect.x + (rect.width - seg) * (0.5 + 0.5 * math.sin(time.monotonic() * 2.0))
  rl.draw_rectangle_rounded(rl.Rectangle(x, rect.y, seg, rect.height), 1.0, 10, color)


def _lock(cx: float, cy: float, color: rl.Color) -> None:
  """A padlock: the shackle over the body."""
  rl.draw_ring(rl.Vector2(cx, cy - 6), 8, 13, 180, 360, 24, color)
  rl.draw_rectangle_rec(rl.Rectangle(cx - 13, cy - 7, 5, 8), color)
  rl.draw_rectangle_rec(rl.Rectangle(cx + 8, cy - 7, 5, 8), color)
  rl.draw_rectangle_rounded(rl.Rectangle(cx - 17, cy, 34, 24), 0.3, 8, color)


def _bolt(cx: float, cy: float, color: rl.Color) -> None:
  points = ((6, -22), (-14, 3), (-1, 3), (-6, 22), (14, -4), (2, -4), (6, -22))
  for (x1, y1), (x2, y2) in itertools.pairwise(points):
    rl.draw_line_ex(rl.Vector2(cx + x1, cy + y1), rl.Vector2(cx + x2, cy + y2), 4, color)


def _power(cx: float, cy: float, color: rl.Color) -> None:
  """A power mark: a ring open at the top, a bar through the gap."""
  rl.draw_ring(rl.Vector2(cx, cy + 2), 11, 15, -50, 230, 32, color)
  rl.draw_rectangle_rounded(rl.Rectangle(cx - 2.5, cy - 17, 5, 18), 1.0, 6, color)


def _packed(color: rl.Color) -> int:
  return color.r | color.g << 8 | color.b << 16 | color.a << 24


def _sparkline(values: tuple[float, ...], tone: str, rect: rl.Rectangle) -> None:
  """The last readings as a line over a fading area, the newest at the right edge; a reading every slot of TREND_LEN.
  Its height fits the readings' range, at least TREND_SPAN of the newest. The area is a strip of triangles colored at
  their corners, which fades the same on any screen (polygon.Gradient is laid out on the screen's height)."""
  _card(rect, WELL, 16)
  inner = rl.Rectangle(rect.x + 14, rect.y + 12, rect.width - 28, rect.height - 24)
  mid = inner.y + inner.height / 2
  rl.draw_line_ex(rl.Vector2(inner.x, mid), rl.Vector2(inner.x + inner.width, mid), 2, GRID)
  if len(values) < 2:
    return
  color = TONE_COLORS[tone]
  lo, hi = min(values), max(values)
  span = max(hi - lo, abs(values[-1]) * TREND_SPAN, 1.0)
  base = (hi + lo - span) / 2
  step = inner.width / (TREND_LEN - 1)
  n = len(values)
  points = [(inner.x + inner.width - (n - 1 - i) * step, inner.y + inner.height * (1.0 - (v - base) / span))
            for i, v in enumerate(values)]
  bottom = inner.y + inner.height
  strip = np.empty((2 * n, 2), dtype=np.float32)
  strip[0::2] = points
  strip[1::2, 0] = [x for x, _ in points]
  strip[1::2, 1] = bottom
  colors = np.empty(2 * n, dtype=np.uint32)
  colors[0::2] = _packed(tint(color, 110))
  colors[1::2] = _packed(tint(color, 0))
  rl.cpu.target_raylib()
  rl.cpu.triangles(strip, colors, rl.cpu.TRIANGLE_STRIP)
  for a, b in itertools.pairwise(points):
    rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), 4, color)
  rl.draw_circle_v(rl.Vector2(*points[-1]), 8, color)
  rl.draw_circle_v(rl.Vector2(*points[-1]), 4, WELL)


@dataclass
class Shortcut:
  """A setting's card in the right column."""
  key: str
  value: str
  caption: str
  on: bool                               # the value is on (white), else off (dimmed)
  locked: bool                           # parked only, and driving: a lock, and a tap explains it
  enabled: bool                          # it does something now (the Heat Bar needs the badge)
  action: Callable[[], None]


class BigModelLayout(Widget):
  """The Big Model settings panel for TICI."""

  def __init__(self):
    super().__init__()
    self._params = Params()
    self._reader = PanelReader(self._params)
    self._view = self._reader.view
    self._icon = gui_app.texture(ICON_PATH, 100, 100)
    self._icons = {
      LINK: gui_app.texture("icons/link.png", TILE_ICON, TILE_ICON),
      PICK: gui_app.texture(ICON_PATH, TILE_ICON, TILE_ICON),
      BADGE: gui_app.texture("icons_mici/alerts_bell.png", TILE_ICON, TILE_ICON),
      STYLE: gui_app.texture("icons_mici/chestnut.png", TILE_ICON, TILE_ICON),
      BAR: gui_app.texture("icons/fire.png", TILE_ICON, TILE_ICON),
    }
    # the onroad badge's own drawing, small; it is given a badge to draw, never asked to read one
    self._preview = EgpuBadgeBP(PREVIEW_SCALE, reader=egpu_badge.BadgeReader(self._params))
    self._pick_model: Callable[[], None] | None = None
    self._settings_at = -float('inf')
    self._link = jetlink_settings.selected_index(self._params)
    self._charge = False
    self._badge = egpu_badge.BadgeMode.always
    self._style = egpu_badge.BadgeStyle.badge
    self._bar = False
    self._pick_name = ""
    # what a tap can hit, as drawn last frame: (name, rect, action); the names are for the tests
    self._targets: list[tuple[str, rl.Rectangle, Callable[[], None]]] = []

  def set_pick_model_callback(self, callback: Callable[[], None]) -> None:
    """What the Big Model card does: the settings layout opens the Models panel's big-model picker."""
    self._pick_model = callback

  # -- state --------------------------------------------------------------------------------------------------------

  def show_event(self):
    super().show_event()
    self._settings_at = -float('inf')

  def _update_state(self):
    self._view = self._reader.update()
    now = time.monotonic()
    if now - self._settings_at >= SETTINGS_PERIOD_S:
      self._settings_at = now
      self._read_settings()

  def _read_settings(self) -> None:
    self._link = jetlink_settings.selected_index(self._params)
    self._charge = self._get_bool(jetlink_settings.CHARGE_PHONE_PARAM)
    self._badge = egpu_badge.read_mode(self._params)
    self._style = egpu_badge.read_style(self._params)
    self._bar = self._get_bool(egpu_badge.BAR_PARAM)
    self._pick_name = self._read_pick_name()

  def _get_bool(self, key: str) -> bool:
    try:
      return self._params.get_bool(key)
    except UnknownKeyName:
      return False

  def _read_pick_name(self) -> str:
    try:
      from openpilot.sunnypilot.models.helpers import get_selected_bundle
      bundle = get_selected_bundle(self._params, "chestnut")
      if bundle is not None and bundle.displayName:
        return dm.short_name(bundle.displayName)
    except Exception:
      pass
    return tr("Default")

  @staticmethod
  def _parked() -> bool:
    return ui_state.is_offroad()

  def _shortcuts(self) -> list[Shortcut]:
    """The settings that apply: Charge Phone only with the iOS link (it charges the phone), Heat Bar only with a
    chestnut (it is the chestnut's GPU temperature)."""
    view, parked = self._view, self._parked()
    badge_on = self._badge != egpu_badge.BadgeMode.off
    link = jetlink_settings.LINK_LABELS.get(self._link, "Custom")
    cards = [Shortcut(LINK, tr(link), tr(LINK_CAPTIONS.get(self._link, "Not offered here")), self._link > 0, not parked,
                      True, self._open_link)]
    if view.jetson is not None:
      # parked on the USB link with a host: asleep a tap wakes it, else it explains the sleeping
      state, _ = view.jetson
      cards.append(Shortcut(JETSON, tr(state), tr(JETSON_CAPTIONS.get(state, "")), state == bmp.AWAKE, False, True,
                            (lambda: self._act(bmp.WAKE)) if state == bmp.ASLEEP else (lambda: self._help(JETSON))))
    cards += [
      Shortcut(PICK, self._pick_name, tr(PICK_CAPTIONS.get(view.hardware or "", "Not in use now")), True, not parked,
               True, self._select_model),
      Shortcut(BADGE, tr(egpu_badge.MODE_LABELS[self._badge]), "", self._badge != egpu_badge.BadgeMode.off, False, True,
               self._open_badge),
      Shortcut(STYLE, tr(egpu_badge.STYLE_LABELS[self._style]), "" if badge_on else tr("Needs the badge"), badge_on, False,
               badge_on, self._open_style),
    ]
    if self._link == IOS_LINK:
      cards.append(Shortcut(CHARGE, tr("On" if self._charge else "Off"), tr("Phone charges" if self._charge else "Not charging it"),
                            self._charge, not parked, True, self._confirm_charge))
    if view.hardware == bmp.CHESTNUT:
      # the heat bar is the badge style's: the icon shows the temperature itself
      bar_on = badge_on and self._style == egpu_badge.BadgeStyle.badge
      caption = "" if bar_on else tr("Needs the badge") if not badge_on else tr("Badge style only")
      cards.append(Shortcut(BAR, tr("On" if self._bar else "Off"), caption, self._bar and bar_on, False, bar_on, self._toggle_bar))
    return cards

  # -- taps ---------------------------------------------------------------------------------------------------------

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    for _, rect, action in reversed(self._targets):
      if _hit(rect, mouse_pos):
        action()
        return

  def _set_link(self, index: int, adb_off: bool = False) -> None:
    if index == self._link:
      return
    if not adb_off and jetlink_settings.asks_adb_off(self._params, index):
      def on_result(result: DialogResult) -> None:
        if result == DialogResult.CONFIRM:
          self._set_link(index, adb_off=True)

      gui_app.push_widget(ConfirmDialogBP(tr(jetlink_settings.ADB_PROMPT), tr("Turn off ADB"), callback=on_result))
    elif jetlink_settings.write_link(self._params, index, self._parked(), adb_off):
      self._link = index

  def _set_charge(self, on: bool) -> None:
    if self._parked() and self._link == IOS_LINK:
      self._put_bool(jetlink_settings.CHARGE_PHONE_PARAM, on)
      self._charge = on

  def _set_badge(self, index: int) -> None:
    try:
      self._params.put(egpu_badge.MODE_PARAM, int(egpu_badge.BadgeMode(index)))
      self._badge = egpu_badge.BadgeMode(index)
    except (UnknownKeyName, ValueError):
      pass

  def _set_style(self, index: int) -> None:
    try:
      self._params.put(egpu_badge.STYLE_PARAM, int(egpu_badge.BadgeStyle(index)))
      self._style = egpu_badge.BadgeStyle(index)
    except (UnknownKeyName, ValueError):
      pass

  def _toggle_bar(self) -> None:
    if self._badge != egpu_badge.BadgeMode.off and self._style == egpu_badge.BadgeStyle.badge:
      self._put_bool(egpu_badge.BAR_PARAM, not self._bar)
      self._bar = not self._bar

  def _put_bool(self, key: str, value: bool) -> None:
    try:
      self._params.put_bool(key, value)
    except UnknownKeyName:
      pass

  def _select_model(self) -> None:
    if not self._parked():
      return
    if self._pick_model is None:
      gui_app.push_widget(alert_dialog_bp(tr("Pick the big model in the Models panel.")))
      return
    try:
      self._pick_model()
    except Exception:
      cloudlog.exception("big model panel: the Models panel's picker failed to open")

  def _options(self, key: str, labels: dict[int, str], current: int, apply: Callable[[int], None]) -> None:
    """The setting's choices in a dialog; Select applies the one picked."""
    values = {tr(label): value for value, label in labels.items()}

    def on_result(result: DialogResult) -> None:
      if result == DialogResult.CONFIRM and dialog.selection in values:
        apply(values[dialog.selection])

    dialog = MultiOptionDialog(tr(HELP[key][0]), list(values), tr(labels[current]) if current in labels else "",
                               callback=on_result)
    gui_app.push_widget(dialog)

  def _open_link(self) -> None:
    if self._parked():
      self._options(LINK, jetlink_settings.LINK_LABELS, self._link, self._set_link)

  def _open_badge(self) -> None:
    self._options(BADGE, {int(m): label for m, label in egpu_badge.MODE_LABELS.items()}, int(self._badge), self._set_badge)

  def _open_style(self) -> None:
    if self._badge != egpu_badge.BadgeMode.off:
      self._options(STYLE, {int(s): label for s, label in egpu_badge.STYLE_LABELS.items()}, int(self._style), self._set_style)

  def _confirm_charge(self) -> None:
    if not self._parked():
      return
    on = self._charge

    def on_result(result: DialogResult) -> None:
      if result == DialogResult.CONFIRM:
        self._set_charge(not on)

    gui_app.push_widget(ConfirmDialogBP(self._help_text(CHARGE), tr("Turn off" if on else "Turn on"), rich=True,
                                      callback=on_result))

  def _act(self, action: str) -> None:
    if action == bmp.WAKE and self._parked():
      self._reader.wake()
      self._view = self._reader.update()
    elif action == bmp.LOG:
      gui_app.push_widget(BigModelLogLayout())

  @staticmethod
  def _help_text(key: str) -> str:
    title, text = HELP[key]
    return f"<h1>{tr(title)}</h1><br><p>{tr(text)}</p>"

  def _help(self, key: str) -> None:
    gui_app.push_widget(ConfirmDialogBP(self._help_text(key), tr("OK"), cancel_text="", rich=True))

  # -- drawing ------------------------------------------------------------------------------------------------------

  def _render(self, rect: rl.Rectangle):
    self._targets = []
    view = self._view
    left_w = rect.width - COLUMN_W - GAP
    self._draw_hero(view, rl.Rectangle(rect.x, rect.y, left_w, HERO_H))
    self._draw_models(view, rl.Rectangle(rect.x, rect.y + HERO_H + GAP, left_w, MODELS_H))
    main_y = rect.y + HERO_H + GAP + MODELS_H + GAP
    main = rl.Rectangle(rect.x, main_y, left_w, rect.y + rect.height - main_y)
    if view.work is not None:
      self._draw_work(view.work, main)
    elif view.stats is not None:
      self._draw_stats(view.stats, view.notice, main)
    elif view.setup:
      self._draw_setup(main)
    elif view.notice is not None:
      self._draw_state(view.notice, main)
    self._draw_shortcuts(rl.Rectangle(rect.x + left_w + GAP, rect.y, COLUMN_W, rect.height))

  def _draw_hero(self, view: bmp.View, rect: rl.Rectangle) -> None:
    """What the hardware is and how it is linked. The state is the models'."""
    _card(rect)
    tone = TONE_COLORS[view.tone]
    icon = rl.Rectangle(rect.x + PAD, rect.y + (rect.height - ICON) / 2, ICON, ICON)
    rl.draw_rectangle_rounded(icon, 0.3, 10, tint(tone, 70) if view.hardware else TRACK)
    rl.draw_texture_ex(self._icon, rl.Vector2(icon.x + (ICON - self._icon.width) / 2, icon.y + (ICON - self._icon.height) / 2),
                       0.0, 1.0, rl.WHITE)

    x = icon.x + ICON + 32
    w = rect.x + rect.width - PAD - x
    kicker = tr(view.kicker) if view.kicker.lower() != view.title.lower() else ""
    kicker_w = _width(kicker, TEXT_SIZE, FontWeight.SEMI_BOLD) + 24 if kicker else 0
    # under the title: the badges (the connection, the latency, the runtime), else the facts, which may take two lines
    if view.badges:
      lines = []
      second_h = BADGE_H
    else:
      lines = _lines(tr(view.facts), TEXT_SIZE, w, 2)
      second_h = LINE_H * len(lines)
    y = rect.y + (rect.height - (70 + second_h)) / 2
    if kicker:
      _text(kicker, rect.x + rect.width - PAD - kicker_w + 24, y + 10, TEXT_SIZE, DIM, FontWeight.SEMI_BOLD)
    _text(fit(_font(FontWeight.BOLD), tr(view.title), TITLE_SIZE, w - kicker_w), x, y - 4, TITLE_SIZE, rl.WHITE,
          FontWeight.BOLD)
    if view.badges:
      bx = x
      for text, badge_tone in view.badges:
        if bx + _badge_width(tr(text)) > x + w:
          break  # the last ones (the runtime) only where they fit
        bx += self._draw_badge(tr(text), badge_tone, bx, y + 70) + 14
      return
    for i, line in enumerate(lines):
      _text(line, x, y + 70 + i * LINE_H, TEXT_SIZE, MUTED)

  @staticmethod
  def _draw_badge(text: str, tone: str, x: float, y: float) -> float:
    """A pill: the tone's dot and the text, on a tint of the tone. Returns its width."""
    color = TONE_COLORS[tone]
    w = _badge_width(text)
    _card(rl.Rectangle(x, y, w, BADGE_H), tint(color, 45), BADGE_H / 2)
    rl.draw_circle(int(x + PILL_DOT_X), int(y + BADGE_H / 2), 8, color)
    _text(text, x + PILL_TEXT_X, y + (BADGE_H - TEXT_SIZE) / 2 - 2, TEXT_SIZE, rl.WHITE, FontWeight.SEMI_BOLD)
    return w

  def _draw_models(self, view: bmp.View, rect: rl.Rectangle) -> None:
    """A card a model: which it is and what it does now (a pill), its name, what its engine does or where it runs. The
    card of the model that drives, or would, is outlined in its tone."""
    w = (rect.width - GAP) / 2
    for i, model in enumerate(view.models):
      card = rl.Rectangle(rect.x + i * (w + GAP), rect.y, w, rect.height)
      tone = TONE_COLORS[model.tone]
      _card(card, tint(tone, 18) if model.tone == dm.DRIVE else CARD)
      if model.tone == dm.DRIVE:
        _outline(card, tint(tone, 200))
      x, width = card.x + MODEL_PAD, w - 2 * MODEL_PAD
      # the pill whole: a long state ("Reconnecting") takes the label's room, and the label shortens ("Big")
      label, role = tr(model.label), tr(model.role)
      if _width(label, TEXT_SIZE) + 10 + _badge_width(role) > width:
        label = tr(SHORT_LABELS.get(model.label, model.label))
      room = width - _width(label, TEXT_SIZE) - 10 - PILL_TEXT_X - PILL_END
      role = fit(_font(FontWeight.SEMI_BOLD), role, TEXT_SIZE, room)
      role_w = _badge_width(role)
      self._draw_badge(role, model.tone, card.x + w - MODEL_PAD - role_w, card.y + 20)
      _text(fit(_font(), label, TEXT_SIZE, width - role_w - 10), x, card.y + 28, TEXT_SIZE, DIM)
      _text(fit(_font(FontWeight.BOLD), model.name, MODEL_NAME_SIZE, width), x, card.y + 88, MODEL_NAME_SIZE, rl.WHITE,
            FontWeight.BOLD)
      # the engine's line, else where it runs
      detail = model.detail or (RUNS_ON.get(view.hardware or "", "") if i == 0 else "Runs on the comma")
      if detail and model.name != "None":
        _text(fit(_font(), tr(detail), TEXT_SIZE, width), x, card.y + 148, TEXT_SIZE, MUTED if model.detail else DIM)

  @staticmethod
  def _card_header(title: str, right: str, rect: rl.Rectangle, live: bool = False) -> float:
    """The card's title and the note at its right (after a green dot while it is a live reading); returns the y under
    them."""
    _text(tr(title), rect.x + PAD, rect.y + 22, HEADER_SIZE, rl.WHITE, FontWeight.BOLD)
    if right:
      note = fit(_font(), tr(right), TEXT_SIZE, rect.width / 2)
      note_x = rect.x + rect.width - PAD - _width(note, TEXT_SIZE)
      _text(note, note_x, rect.y + 28, TEXT_SIZE, DIM)
      if live:
        rl.draw_circle(int(note_x - 22), int(rect.y + 50), 9, TONE_COLORS[dm.DRIVE])
    return rect.y + 22 + 58

  def _draw_stats(self, stats: bmp.Stats, notice: bmp.Notice | None, rect: rl.Rectangle) -> None:
    """A gauge a reading, with its trend under it, then the metrics, or the notice in their place."""
    _card(rect)
    top = self._card_header(stats.title, stats.source, rect, live=True) + 10
    x, w = rect.x + PAD, rect.width - 2 * PAD
    if notice is not None:
      low_h = self._notice_height(notice, w)
    else:
      low_h = METRICS_H
    low = rl.Rectangle(x, rect.y + rect.height - PAD - low_h, w, low_h)
    col_w = (w - (len(stats.rings) - 1) * TILE_GAP) / max(len(stats.rings), 1)
    for i, ring in enumerate(stats.rings):
      self._draw_gauge(ring, rl.Rectangle(x + i * (col_w + TILE_GAP), top, col_w, low.y - TILE_GAP - top))
    if notice is not None:
      self._draw_notice_strip(notice, low)
      return
    n = max(len(stats.metrics), 1)
    cell_w = (low.width - (n - 1) * TILE_GAP) / n
    for i, (label, value, tone) in enumerate(stats.metrics):
      cell = rl.Rectangle(low.x + i * (cell_w + TILE_GAP), low.y, cell_w, low.height)
      _card(cell, SUB, 20)
      _text(fit(_font(), tr(label), TEXT_SIZE, cell_w - 40), cell.x + 22, cell.y + 10, TEXT_SIZE, DIM)
      color = DIM if value == bmp.NO_VALUE else TONE_COLORS[tone] if tone != dm.IDLE else rl.WHITE
      _text(fit(_font(FontWeight.SEMI_BOLD), value, NAME_SIZE, cell_w - 40), cell.x + 22, cell.y + 56, NAME_SIZE, color,
            FontWeight.SEMI_BOLD)

  def _draw_gauge(self, ring: bmp.Ring, tile: rl.Rectangle) -> None:
    """The ring with the reading in it, its name and sub-line, then the reading's trend where there is room."""
    _card(tile, SUB, 22)
    cx = tile.x + tile.width / 2
    cy = tile.y + 18 + RING_R
    center = rl.Vector2(cx, cy)
    rl.draw_ring(center, RING_R - RING_W, RING_R, 0, 360, 72, TRACK)
    if ring.frac > 0:
      rl.draw_ring(center, RING_R - RING_W, RING_R, -90, -90 + 360 * ring.frac, 72, TONE_COLORS[ring.tone])
    _centered(ring.value, cx, cy - 44, VALUE_SIZE, rl.WHITE, FontWeight.BOLD)
    _centered(ring.unit, cx, cy + 10, TEXT_SIZE, DIM)
    y = cy + RING_R + 8
    _centered(fit(_font(FontWeight.SEMI_BOLD), tr(ring.label), NAME_SIZE, tile.width - 24), cx, y, NAME_SIZE, rl.WHITE,
              FontWeight.SEMI_BOLD)
    y += 50
    if ring.sub:
      _centered(fit(_font(), ring.sub, TEXT_SIZE, tile.width - 24), cx, y, TEXT_SIZE, DIM)
    y += LINE_H + 8
    spark = rl.Rectangle(tile.x + 18, y, tile.width - 36, tile.y + tile.height - 18 - y)
    if spark.height >= 48:
      _sparkline(ring.trend, ring.tone, spark)

  def _mark(self, tone: str, cx: float, cy: float, r: float) -> None:
    color = TONE_COLORS[tone]
    rl.draw_circle(int(cx), int(cy), r, color)
    _centered(NOTICE_MARKS.get(tone, "i"), cx, cy - 30, VALUE_SIZE, DARK_TEXT, FontWeight.BOLD)

  @staticmethod
  def _notice_height(notice: bmp.Notice, width: float) -> float:
    button = STRIP_ACTION_W + 24 if notice.action is not None else 0
    lines = _lines(tr(notice.text), TEXT_SIZE, width - 24 - 68 - 24 - 24 - button, 2)
    return 12 + 52 + 44 * len(lines) + 14

  def _draw_notice_strip(self, notice: bmp.Notice, rect: rl.Rectangle) -> None:
    """A notice under a reading: a tinted strip, its mark, title and a line or two, and its button at the right."""
    tone = notice.tone
    _card(rect, tint(TONE_COLORS[tone], 40) if tone != dm.IDLE else SUB, 20)
    self._mark(tone, rect.x + 24 + 34, rect.y + rect.height / 2, 34)
    x = rect.x + 24 + 68 + 24
    button = None
    if notice.action is not None:
      button = rl.Rectangle(rect.x + rect.width - 24 - STRIP_ACTION_W, rect.y + (rect.height - STRIP_ACTION_H) / 2,
                            STRIP_ACTION_W, STRIP_ACTION_H)
    w = rect.x + rect.width - 24 - x - (STRIP_ACTION_W + 24 if button is not None else 0)
    _text(fit(_font(FontWeight.BOLD), tr(notice.title), NAME_SIZE, w), x, rect.y + 12, NAME_SIZE, rl.WHITE, FontWeight.BOLD)
    for i, line in enumerate(_lines(tr(notice.text), TEXT_SIZE, w, 2)):
      _text(line, x, rect.y + 64 + i * 44, TEXT_SIZE, MUTED)
    action = notice.action
    if action is not None and button is not None:
      rl.draw_rectangle_rounded(button, 0.45, 10, SELECTED)
      _centered(tr(ACTION_LABELS[action]), button.x + STRIP_ACTION_W / 2, button.y + (STRIP_ACTION_H - 44) / 2,
                NAME_SIZE, rl.WHITE, FontWeight.BOLD)
      self._targets.append((action, button, lambda target=action: self._act(target)))

  def _draw_state(self, notice: bmp.Notice, rect: rl.Rectangle) -> None:
    """No reading: why, in the whole main card, with its button or a sweeping bar."""
    tone = notice.tone
    _card(rect, tint(TONE_COLORS[tone], 34) if tone not in (dm.IDLE, dm.READY) else CARD)
    x = rect.x + PAD + 88 + 28
    w = rect.x + rect.width - PAD - 20 - x
    lines = _lines(tr(notice.text), TEXT_SIZE, w, 4)
    below = ACTION_H + 36 if notice.action is not None else 60 if notice.busy else 0
    top = rect.y + (rect.height - (86 + 52 * len(lines) + below)) / 2
    self._mark(tone, rect.x + PAD + 44, top + 36, 44)
    _text(fit(_font(FontWeight.BOLD), tr(notice.title), HEADER_SIZE, w), x, top + 6, HEADER_SIZE, rl.WHITE, FontWeight.BOLD)
    y = top + 86
    for line in lines:
      _text(line, x, y, TEXT_SIZE, MUTED)
      y += 52
    if notice.action is not None:
      button = rl.Rectangle(x, y + 36, ACTION_W, ACTION_H)
      rl.draw_rectangle_rounded(button, 0.45, 10, SELECTED)
      _centered(tr(ACTION_LABELS[notice.action]), button.x + ACTION_W / 2, button.y + (ACTION_H - 52) / 2, NAME_SIZE,
                rl.WHITE, FontWeight.BOLD)
      self._targets.append((notice.action, button, lambda action=notice.action: self._act(action)))
    elif notice.busy:
      _sweep(rl.Rectangle(x, y + 36, w, 24), TONE_COLORS[dm.READY])

  def _draw_work(self, work: bmp.Work, rect: rl.Rectangle) -> None:
    _card(rect)
    y = self._card_header(work.title, "", rect) + 6
    x, w = rect.x + PAD, rect.width - 2 * PAD
    if work.frac is not None:
      # a measure: the percentage, large. Without one the title and the steps say it, and the bar sweeps
      _text(work.big, x, y, BIG_SIZE, TONE_COLORS[dm.WORK], FontWeight.BOLD)
      y += BIG_SIZE + 14
    else:
      y += 30
    bar = rl.Rectangle(x, y, w, 24)
    if work.frac is not None:
      rl.draw_rectangle_rounded(bar, 1.0, 10, TRACK)
      rl.draw_rectangle_rounded(rl.Rectangle(x, y, max(24.0, w * work.frac), 24), 1.0, 10, TONE_COLORS[dm.WORK])
    else:
      _sweep(bar, TONE_COLORS[dm.WORK])
    for i, line in enumerate(_lines(tr(work.msg), TEXT_SIZE, w, 2)):
      _text(line, x, y + 42 + i * (TEXT_SIZE + 8), TEXT_SIZE, MUTED)

    # the steps, joined: a joint is green once the step before it is done
    col_w = w / max(len(work.steps), 1)
    sy = rect.y + rect.height - PAD - 120
    for i, (_, state) in enumerate(work.steps[:-1]):
      start = rl.Vector2(x + col_w * (i + 0.5) + 42, sy + 32)
      rl.draw_line_ex(start, rl.Vector2(start.x + col_w - 84, start.y), 4,
                      tint(TONE_COLORS[dm.DRIVE], 160) if state == bmp.DONE else TRACK)
    for i, (label, state) in enumerate(work.steps):
      cx = x + col_w * (i + 0.5)
      center = rl.Vector2(cx, sy + 32)
      if state == bmp.DONE:
        rl.draw_circle_v(center, 32, TONE_COLORS[dm.DRIVE])
        _centered("✓", cx, sy + 10, TEXT_SIZE, DARK_TEXT, FontWeight.BOLD)
      elif state == bmp.NOW:
        rl.draw_circle_v(center, 32, tint(TONE_COLORS[dm.WORK], 60))
        rl.draw_ring(center, 26, 32, 0, 360, 48, TONE_COLORS[dm.WORK])
      else:
        rl.draw_ring(center, 26, 32, 0, 360, 48, TRACK)
      name = fit(_font(FontWeight.SEMI_BOLD), tr(label), TEXT_SIZE, col_w - 12)
      _centered(name, cx, sy + 74, TEXT_SIZE, DIM if state == bmp.TODO else rl.WHITE, FontWeight.SEMI_BOLD)

  def _draw_setup(self, rect: rl.Rectangle) -> None:
    # the header already says there is none: the card is how to add one, a way a box
    _card(rect)
    y = self._card_header("Add a big model", "", rect) + 6
    x, w = rect.x + PAD, rect.width - 2 * PAD
    box_w = (w - TILE_GAP) / 2
    box_h = rect.y + rect.height - PAD - y
    for i, (name, text) in enumerate((("JetLink", bmp.SETUP_JETLINK), ("Chestnut", bmp.SETUP_CHESTNUT))):
      box = rl.Rectangle(x + i * (box_w + TILE_GAP), y, box_w, box_h)
      _card(box, SUB, 22)
      _text(name, box.x + 26, box.y + 22, NAME_SIZE, rl.WHITE, FontWeight.BOLD)
      most = max(1, int((box.height - 84 - 16) // LINE_H))
      for j, line in enumerate(_lines(tr(text), TEXT_SIZE, box.width - 52, most)):
        _text(line, box.x + 26, box.y + 84 + j * LINE_H, TEXT_SIZE, MUTED)

  # -- the shortcut column ------------------------------------------------------------------------------------------

  def _draw_shortcuts(self, rect: rl.Rectangle) -> None:
    """A card a setting, sharing the column's height."""
    cards = self._shortcuts()
    h = (rect.height - (len(cards) - 1) * TILE_GAP) / len(cards)
    for i, shortcut in enumerate(cards):
      self._draw_shortcut(shortcut, rl.Rectangle(rect.x, rect.y + i * (h + TILE_GAP), rect.width, h))

  def _draw_shortcut(self, s: Shortcut, rect: rl.Rectangle) -> None:
    """Its icon and name, and the "i" that explains it; its value (a lock at its right while it cannot change); then a
    line, or a preview of what it does now."""
    usable = s.enabled and not s.locked
    _card(rect, CARD)
    _outline(rect, GRID, thick=2)
    x, right = rect.x + TILE_PAD, rect.x + rect.width - TILE_PAD
    shift = COMPACT_SHIFT if rect.height < COMPACT_TILE_H else 0

    icon_c = rl.Vector2(x + TILE_ICON / 2, rect.y + TILE_LABEL_Y + 24)
    ink = MUTED if usable else DIM
    if s.key == CHARGE:
      _bolt(icon_c.x, icon_c.y, ink)
    elif s.key == JETSON:
      _power(icon_c.x, icon_c.y, TONE_COLORS[self._view.jetson[1]] if self._view.jetson else ink)
    else:
      icon = self._icons[s.key]
      rl.draw_texture_ex(icon, rl.Vector2(icon_c.x - icon.width / 2, icon_c.y - icon.height / 2), 0.0, 1.0, ink)
    help_c = rl.Vector2(right - HELP_R, icon_c.y)
    label_x = x + TILE_ICON + 8
    _text(fit(_font(), tr(TITLES[s.key]), TEXT_SIZE, help_c.x - HELP_R - 6 - label_x), label_x, rect.y + TILE_LABEL_Y,
          TEXT_SIZE, MUTED if usable else DIM)
    rl.draw_ring(help_c, HELP_R - 3, HELP_R, 0, 360, 36, DIM)
    _centered("i", help_c.x, help_c.y - 16, 30, DIM, FontWeight.BOLD)

    value_y = rect.y + TILE_VALUE_Y - shift
    value_w = right - x - (44 if s.locked else 0)
    # a model's name a little smaller, on two lines where the card has room
    size = VALUE_SIZE if _width(s.value, VALUE_SIZE, FontWeight.BOLD) <= value_w else MODEL_NAME_SIZE
    most = 2 if s.key == PICK and rect.height >= 300 else 1
    lines = _lines(s.value, size, value_w, most, FontWeight.BOLD)
    color = (rl.WHITE if s.on else MUTED) if usable else DIM
    for i, line in enumerate(lines):
      _text(line, x, value_y + (VALUE_SIZE - size) / 2 + i * 58, size, color, FontWeight.BOLD)
    if s.locked:
      _lock(right - 17, value_y + 26, DIM)

    top = rect.y + TILE_BOTTOM_Y - 2 * shift + (len(lines) - 1) * 58
    bottom = rl.Rectangle(x, top, right - x, rect.y + rect.height - 12 - top)
    if s.locked:
      self._caption(tr(PARKED_ONLY), bottom, TONE_COLORS[dm.WORK])
    elif s.key == BADGE:
      self._draw_badge_preview(bottom)
    elif s.key == BAR and s.enabled:
      self._draw_heat(bottom)
    else:
      self._caption(s.caption, bottom, DIM)

    self._targets.append((s.key, rect, s.action if usable else lambda key=s.key: self._help(key)))
    self._targets.append((f"help:{s.key}", rl.Rectangle(rect.x + rect.width - HELP_HIT, rect.y, HELP_HIT, HELP_HIT),
                          lambda key=s.key: self._help(key)))

  @staticmethod
  def _caption(text: str, rect: rl.Rectangle, color: rl.Color) -> None:
    """Under a card's value: as many lines as there is room for, one at the least when it nearly fits."""
    most = max(int(rect.height // LINE_H), 1 if rect.height >= TEXT_SIZE else 0)
    if not text or most < 1:
      return
    for i, line in enumerate(_lines(text, TEXT_SIZE, rect.width, most)):
      _text(line, rect.x, rect.y + i * LINE_H, TEXT_SIZE, color)

  def _onroad(self) -> egpu_badge.Badge | None:
    return self._view.onroad_bar if self._bar else self._view.onroad

  def _draw_badge_preview(self, rect: rl.Rectangle) -> None:
    """The badge as the driver would see it now, small, or why there is none."""
    badge = self._onroad()
    if self._badge == egpu_badge.BadgeMode.off:
      self._caption(tr("Not shown driving"), rect, DIM)
      return
    if badge is None:
      self._caption(tr("Nothing to show"), rect, DIM)
      return
    shown = egpu_badge.visible(badge, self._badge)
    self._preview.badge = badge
    w, h = self._preview.size()
    if h > rect.height + 8:
      self._caption(tr("Shown now" if shown else "Hidden now"), rect, MUTED if shown else DIM)
      return
    # the badge's label is centered under it and may be the wider: the preview starts at the card's edge either way
    label_w = measure_text_cached(_font(FontWeight.BOLD), badge.label, int(44 * PREVIEW_SCALE)).x if badge.label else 0.0
    right = rect.x + max(w, label_w)
    self._preview.draw(right - (max(w, label_w) - w) / 2, rect.y + h)
    room = rect.x + rect.width - right - 20
    words = tr("Shown now" if shown else "Hidden now")
    if _width(words, TEXT_SIZE) > room:
      words = tr("Shown" if shown else "Hidden")
    self._caption(words, rl.Rectangle(right + 20, rect.y + 4, room, rect.height), MUTED if shown else DIM)

  def _draw_heat(self, rect: rl.Rectangle) -> None:
    """How full the badge's bar would be now: the hotter of the GPU and its memory between 60 °C and its limit."""
    fill = self._view.heat
    if fill is None:
      self._caption(tr("No reading yet"), rect, DIM)
      return
    tone = dm.ERROR if fill >= 0.75 else dm.WORK if fill >= 0.5 else dm.DRIVE
    label = f"{fill:.0%}"
    label_w = _width(label, NAME_SIZE, FontWeight.SEMI_BOLD)
    bar = rl.Rectangle(rect.x, rect.y + 14, rect.width - label_w - 20, 18)
    rl.draw_rectangle_rounded(bar, 1.0, 10, TRACK)
    if fill > 0:
      rl.draw_rectangle_rounded(rl.Rectangle(bar.x, bar.y, max(bar.height, bar.width * fill), bar.height), 1.0, 10,
                                TONE_COLORS[tone])
    _text(label, rect.x + rect.width - label_w, rect.y, NAME_SIZE, TONE_COLORS[tone], FontWeight.SEMI_BOLD)
