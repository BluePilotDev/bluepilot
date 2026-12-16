"""BluePilot: the F-150 Lightning DC charge screen on both comma displays, from bp_dc_charge's dcChargeBP.

While a DC charge session runs the device is offroad (bluepilot/selfdrive/dc_charge), and this screen covers the home
screen: the power into the pack, the SOC, what limits the power, the power since plug-in, the charge-port pins and the
pack temperatures. A tap hides it until the next session. It goes away by itself when the session ends.

The comma 3X draws it on a 2160x1080 design, the comma four on 536x240. Text is ASCII only: the fonts have no middle dot.
"""
import itertools
import math
import time

import raylib_nb as rl

import openpilot.cereal.messaging as messaging
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

BG = rl.Color(0, 0, 0, 255)
WHITE = rl.Color(255, 255, 255, 255)
LABEL = rl.Color(138, 138, 138, 255)
MUTED = rl.Color(111, 111, 111, 255)
UNIT = rl.Color(154, 154, 154, 255)
TEAL = rl.Color(93, 202, 165, 255)
AMBER = rl.Color(239, 159, 39, 255)
RED = rl.Color(226, 75, 74, 255)
BLUE = rl.Color(88, 166, 255, 255)
GRAY = rl.Color(150, 150, 150, 255)
GRID = rl.Color(51, 51, 51, 255)

PIN_LIMIT_C = 79.0        # the truck reduces the current at about this pin temperature (session.PIN_C)
STALE_S = 15.0            # no poll for this long: "waiting for data"
GONE_S = 5.0              # no dcChargeBP for this long: the session is over
LIMIT_TEXT = {"full": ("Full power", TEAL), "station": ("Charger limited", AMBER), "pins": ("Truck: pins hot", RED),
              "packHot": ("Truck: pack hot", RED), "packCold": ("Truck: pack cold", BLUE), "socCurve": ("Truck: SOC curve", GRAY)}


def fin(v) -> float | None:
  return v if v is not None and math.isfinite(v) else None


def fmt(v, nd: int = 0) -> str:
  v = fin(v)
  return "-" if v is None else f"{v:.{nd}f}"


class Charge:
  """A plain copy of one dcChargeBP, so drawing does not hold a capnp reader."""

  def __init__(self, m):
    self.elapsedS = float(m.elapsedS)
    self.pollAgeS = float(m.pollAgeS)
    self.powerKw = float(m.powerKw)
    self.socDisplayed = float(m.socDisplayed)
    self.energyKwh = float(m.energyKwh)
    self.packCurrent = float(m.packCurrent)
    self.currentRequested = float(m.currentRequested)
    self.truckMaxCurrent = float(m.truckMaxCurrent)
    self.powerLimitKw = float(m.powerLimitKw)
    self.stationMaxCurrent = float(m.stationMaxCurrent)
    self.stationMaxVoltage = float(m.stationMaxVoltage)
    self.chargerOutputPercent = float(m.chargerOutputPercent)
    self.pinTemp1 = float(m.pinTemp1)
    self.pinTemp3 = float(m.pinTemp3)
    self.packTempMin = float(m.packTempMin)
    self.packTempAvg = float(m.packTempAvg)
    self.packTempMax = float(m.packTempMax)
    self.coolantInletTemp = float(m.coolantInletTemp)
    self.heaterKw = float(m.heaterKw)
    self.powerKwMax = float(m.powerKwMax)
    self.powerKwAvg = float(m.powerKwAvg)
    self.socStart = float(m.socStart)
    self.packTempMaxSession = float(m.packTempMaxSession)
    self.energyAddedKwh = float(m.energyAddedKwh)
    self.etaTargetPercent = float(m.etaTargetPercent)
    self.etaMinutes = float(m.etaMinutes)
    if not math.isfinite(self.pollAgeS):
      self.pollAgeS = 0.0     # nothing read yet: the session is starting, not stale
    self.dcStatus = str(m.dcStatus)
    self.obd = bool(m.obd)
    self.cellMvMin, self.cellMvMax, self.coolantTemp = float(m.cellMvMin), float(m.cellMvMax), float(m.coolantTemp)
    self.limit = str(m.limit)
    self.history = list(zip(m.historyS, m.historyKw, [str(x) for x in m.historyLimit], strict=False))

  def header(self) -> str:
    mins = max(0, int(self.elapsedS / 60))
    if self.dcStatus == "CHARGING":
      return f"DC charging  -  {mins} min"
    return f"DC session  -  {self.dcStatus.lower().replace('_', ' ') or 'starting'}"

  def pins_text(self) -> str:
    pins = [x for x in (fin(self.pinTemp1), fin(self.pinTemp3)) if x is not None]
    if not pins:
      return ""
    return "at the limit" if max(pins) >= PIN_LIMIT_C else f"{PIN_LIMIT_C - max(pins):.0f} C to limit"

  def cells_text(self) -> str:
    lo, hi = fin(self.cellMvMin), fin(self.cellMvMax)
    return "" if lo is None or hi is None else f"{lo:.0f}-{hi:.0f} mV"

  def spread_text(self) -> str:
    lo, hi = fin(self.cellMvMin), fin(self.cellMvMax)
    return "" if lo is None or hi is None else f"spread {hi - lo:.0f} mV"

  def eta_text(self) -> str:
    return "" if fin(self.etaMinutes) is None else f"{self.etaTargetPercent:.0f} % in ~{max(1, round(self.etaMinutes))} min"


class Painter:
  """Draws on a design-size canvas scaled into a rect. Sizes are the drawn pixel sizes (FONT_SCALE taken out)."""

  def __init__(self, rect: rl.Rectangle, design_w: float, design_h: float):
    self.s = min(rect.width / design_w, rect.height / design_h)
    self.ox = rect.x + (rect.width - design_w * self.s) / 2
    self.oy = rect.y + (rect.height - design_h * self.s) / 2
    self.fr, self.fb = gui_app.font(FontWeight.MEDIUM), gui_app.font(FontWeight.BOLD)

  def v(self, x: float, y: float) -> rl.Vector2:
    return rl.Vector2(self.ox + x * self.s, self.oy + y * self.s)

  def _size(self, size: float) -> int:
    return max(1, round(size * self.s / FONT_SCALE))

  def width(self, text: str, size: float, bold: bool = False) -> float:
    return measure_text_cached(self.fb if bold else self.fr, text, self._size(size)).x / self.s

  def text(self, text: str, x: float, y: float, size: float, color: rl.Color, bold: bool = False) -> float:
    """Draws text at design (x, y); returns its design width."""
    if text:
      rl.draw_text_ex(self.fb if bold else self.fr, text, self.v(x, y), self._size(size), 0, color)
    return self.width(text, size, bold)

  def value(self, x: float, y: float, val: str, unit: str, size: float, color: rl.Color = WHITE, usize: float = 48) -> None:
    w = self.text(val, x, y, size, color, bold=True)
    self.text(" " + unit, x + w, y + size - usize - size * 0.12, usize, UNIT)

  def line(self, x0: float, y0: float, x1: float, y1: float, thick: float, color: rl.Color) -> None:
    rl.draw_line_ex(self.v(x0, y0), self.v(x1, y1), thick * self.s, color)

  def rect(self, x: float, y: float, w: float, h: float, color: rl.Color) -> None:
    rl.draw_rectangle_rec(rl.Rectangle(self.ox + x * self.s, self.oy + y * self.s, w * self.s, h * self.s), color)

  def badge(self, x: float, y: float, limit: str, size: float, pad: float) -> None:
    if limit not in LIMIT_TEXT:
      return
    text, col = LIMIT_TEXT[limit]
    w = self.width(text, size, bold=True) + 2 * pad
    rl.draw_rectangle_rounded(rl.Rectangle(self.ox + x * self.s, self.oy + y * self.s, w * self.s, (size + pad) * self.s), 0.5, 8,
                              rl.Color(col.r, col.g, col.b, 60))
    self.text(text, x + pad, y + pad / 2, size, col, bold=True)

  def power_graph(self, c: Charge, x0: float, y0: float, x1: float, y1: float, line: float, strip: float, grid_size: float = 0) -> None:
    """The power since plug-in, the truck's power limit dashed red, the limit color of each poll as a strip under it."""
    pts = [(t, kw) for t, kw, _ in c.history if fin(kw) is not None]
    lim = fin(c.powerLimitKw)
    top = max([kw for _, kw in pts] + [lim or 0.0, 100.0]) * 1.08

    def y_of(kw):
      return y1 - max(0.0, kw) / top * (y1 - y0)

    if grid_size:
      for g in range(50, int(top) + 1, 50):
        self.line(x0, y_of(g), x1, y_of(g), 2, GRID)
        self.text(str(g), x0 + 6, y_of(g) + 6, grid_size, MUTED)
    self.line(x0, y1, x1, y1, 2, GRID)
    if lim:
      x = x0
      while x < x1:
        self.line(x, y_of(lim), min(x + 24 * line / 8, x1), y_of(lim), line / 2, RED)
        x += 44 * line / 8
    if len(pts) < 2:
      return
    t0, t1 = pts[0][0], max(pts[-1][0], pts[0][0] + 60)

    def x_of(t):
      return x0 + (t - t0) / (t1 - t0) * (x1 - x0)

    for (ta, ka), (tb, kb) in itertools.pairwise(pts):
      self.line(x_of(ta), y_of(ka), x_of(tb), y_of(kb), line, TEAL)
    rl.draw_circle_v(self.v(x_of(pts[-1][0]), y_of(pts[-1][1])), line * 1.4 * self.s, TEAL)
    hist = c.history
    for (ta, _, ka), (tb, _, _) in itertools.pairwise(hist):
      if ka in LIMIT_TEXT and tb > ta:
        self.rect(x_of(ta), y1 + strip * 0.7, max(1.0, x_of(tb) - x_of(ta) + 1), strip, LIMIT_TEXT[ka][1])


def draw_tici(rect: rl.Rectangle, c: Charge) -> None:
  """Layout B of the lightning-telemetry mockups: power, SOC and the limits left; the power curve and the temperatures right."""
  p = Painter(rect, 2160, 1080)
  rl.draw_rectangle_rec(rect, BG)
  p.text(c.header(), 70, 40, 64, TEAL)
  if c.pollAgeS > STALE_S:
    p.text(f"waiting for data ({c.pollAgeS:.0f} s)", 70, 120, 54, AMBER)

  p.text("Power into pack", 70, 195, 56, LABEL)
  p.badge(500, 182, c.limit, 44, 22)
  p.value(70, 250, fmt(c.powerKw, 1), "kW", 200, usize=62)
  p.text("  ".join(x for x in (f"max {fmt(c.powerKwMax, 1)}" if fin(c.powerKwMax) is not None else "",
                               f"avg {fmt(c.powerKwAvg, 1)}" if fin(c.powerKwAvg) is not None else "") if x), 70, 470, 54, MUTED)
  w = p.text("SOC", 70, 565, 56, LABEL)
  p.text("  " + c.eta_text(), 70 + w, 565, 56, TEAL)
  p.value(70, 625, fmt(c.socDisplayed, 1) + " %", f"{fmt(c.energyKwh, 1)} kWh", 104, usize=56)
  added = fin(c.energyAddedKwh)
  p.text(f"from {fmt(c.socStart, 1)} %" + (f"  +{added:.1f} kWh" if added else ""), 70, 740, 54, MUTED)
  if not c.obd:
    p.text("Pins, station and truck limits:", 70, 830, 52, LABEL)
    p.text("need the optional comma power", 70, 892, 52, MUTED)
    rows = []
  else:
    rows = [("Station max ", f"{fmt(c.stationMaxCurrent)} A / {fmt(c.stationMaxVoltage)} V"),
            ("Truck max ", f"{fmt(c.truckMaxCurrent)} A / {fmt(c.powerLimitKw)} kW"),
            ("Truck asks ", f"{fmt(c.currentRequested)} A  gets {fmt(abs(c.packCurrent) if fin(c.packCurrent) is not None else None)} A")]
  if c.obd and fin(c.chargerOutputPercent) is not None and c.chargerOutputPercent < 100:
    rows.append(("Charger output ", f"{fmt(c.chargerOutputPercent)} % (temperature)"))
  for i, (a, b) in enumerate(rows):
    w = p.text(a, 70, 830 + i * 62, 52, LABEL)
    p.text(b, 70 + w, 830 + i * 62, 52, WHITE, bold=True)

  gx0, gy0, gx1, gy1 = 990, 175, 2110, 720
  p.text("kW since plug-in  -  red = truck max" if c.obd else "kW since plug-in", gx0, 50, 52, LABEL)
  p.power_graph(c, gx0, gy0, gx1, gy1, 8, 12, grid_size=44)

  pack_sub = "  ".join(x for x in (f"max {fmt(c.packTempMaxSession)}" if fin(c.packTempMaxSession) is not None else "",
                                   c.spread_text()) if x)
  if c.obd:
    cells = [("Pins 1 / 3", f"{fmt(c.pinTemp1)} / {fmt(c.pinTemp3)}", "C", c.pins_text(), WHITE, 1.9),
             ("Pack min/avg/max", f"{fmt(c.packTempMin)} / {fmt(c.packTempAvg)} / {fmt(c.packTempMax)}", "C", pack_sub, WHITE, 2.8),
             ("Inlet", fmt(c.coolantInletTemp), "C", "", WHITE, 1.0)]
  else:
    spread = None if fin(c.cellMvMin) is None or fin(c.cellMvMax) is None else c.cellMvMax - c.cellMvMin
    cells = [("Modules min/max", f"{fmt(c.packTempMin)} / {fmt(c.packTempMax)}", "C",
              f"max {fmt(c.packTempMaxSession)}" if fin(c.packTempMaxSession) is not None else "", WHITE, 2.0),
             ("Cell spread", fmt(spread), "mV", c.cells_text(), WHITE, 1.8),
             ("Coolant", fmt(c.coolantTemp), "C", "", WHITE, 1.2)]
  if c.obd and fin(c.heaterKw) is not None and c.heaterKw >= 0.3:
    cells.append(("Heater", fmt(c.heaterKw, 1), "kW", "", AMBER, 1.0))
  total = sum(cell[5] for cell in cells)
  x = gx0
  for label, val, unit, sub, col, weight in cells:
    p.text(label, x, 765, 52, LABEL)
    p.value(x, 825, val, unit, 88, col, usize=48)
    p.text(sub, x, 935, 48, MUTED)
    x += (gx1 - gx0) * weight / total


def draw_mici(rect: rl.Rectangle, c: Charge) -> None:
  """The comma four's 536x240: power and the limit left, SOC and the power curve right, pins and pack below."""
  p = Painter(rect, 536, 240)
  rl.draw_rectangle_rec(rect, BG)
  p.text(c.header() if c.pollAgeS <= STALE_S else f"waiting for data ({c.pollAgeS:.0f} s)", 16, 8, 22,
         TEAL if c.pollAgeS <= STALE_S else AMBER)
  p.value(16, 34, fmt(c.powerKw, 0), "kW", 92, usize=26)
  p.badge(16, 134, c.limit, 18, 10)
  p.text(f"max {fmt(c.powerKwMax, 0)}  avg {fmt(c.powerKwAvg, 0)}", 16, 168, 18, MUTED)

  p.value(296, 34, fmt(c.socDisplayed, 1), "%", 44, usize=22)
  p.text(c.eta_text(), 296, 84, 18, TEAL)
  added = fin(c.energyAddedKwh)
  p.text(f"from {fmt(c.socStart, 0)} %" + (f"  +{added:.1f} kWh" if added else ""), 296, 106, 18, MUTED)
  p.power_graph(c, 296, 132, 520, 180, 3, 4)

  p.line(16, 200, 520, 200, 1, GRID)
  if c.obd:
    w = p.text(f"pins {fmt(c.pinTemp1)} / {fmt(c.pinTemp3)} C", 16, 208, 22, WHITE, bold=True)
    p.text("  " + c.pins_text(), 16 + w, 210, 18, MUTED)
  else:
    p.text(c.spread_text().replace("spread", "cell spread") or "cell spread -", 16, 208, 22, WHITE, bold=True)
  p.text(f"pack {fmt(c.packTempMin)}-{fmt(c.packTempMax)} C", 380, 208, 22, WHITE, bold=True)


class DcChargeScreen(Widget):
  def __init__(self, on_tap):
    super().__init__()
    self.charge: Charge | None = None
    self.set_click_callback(on_tap)

  @property
  def covers_screen(self) -> bool:
    return True

  def _render(self, rect: rl.Rectangle):
    if self.charge is None:
      rl.draw_rectangle_rec(rect, BG)
      return
    (draw_tici if gui_app.big_ui() else draw_mici)(rect, self.charge)


class _ScreenTick:
  """Shows the screen while dcChargeBP says a session runs; a tap hides it until the next session."""

  def __init__(self):
    self.sm = messaging.SubMaster(['dcChargeBP'])
    self.screen: DcChargeScreen | None = None
    self.hidden = False
    self.last = 0.0

  def hide(self):
    self.hidden = True
    if self.screen is not None and gui_app.get_active_widget() is self.screen:
      gui_app.pop_widget()

  def __call__(self):
    now = time.monotonic()
    if now - self.last < 0.25:
      return
    self.last = now
    self.sm.update(0)
    m = self.sm['dcChargeBP']
    active = self.sm.seen['dcChargeBP'] and m.active and now - self.sm.recv_time['dcChargeBP'] < GONE_S
    if not active:
      self.hidden = False
      if self.screen is not None and gui_app.get_active_widget() is self.screen:
        gui_app.pop_widget()
      return
    if self.screen is None:
      self.screen = DcChargeScreen(self.hide)
    if self.sm.updated['dcChargeBP'] or self.screen.charge is None:
      self.screen.charge = Charge(m)
    if not self.hidden and not gui_app.widget_in_stack(self.screen):
      gui_app.push_widget(self.screen)


def register_dc_charge_screen():
  """Show the screen while a DC charge session runs, on top of whatever the UI shows; called once by each main layout."""
  gui_app.add_nav_stack_tick(_ScreenTick())
