"""BluePilot: the comma four home's software update chip and the sheet it opens.

The chip sits at the right end of the home's second version line: the updater's state in its tone ("Update ready",
"Downloading 45%" with the pill filling as it goes, or pulsing for a step with no percent, "Check failed", "Up to date"), with a chevron that says it opens
upward. A tap on it,
or a swipe up anywhere on the home (bp/mici/layouts/home.py), opens the sheet.

The sheet slides up over the home and closes with a swipe down, as any page. It says what the updater is doing or found
(updater_view.panel_view, the same view the Software panel's status card and the comma 3X's panel draw), when it last
checked, the step's progress, and along the bottom, under the area a swipe down starts in, the buttons: the main action
(check, download, install, or the repairs while the updater is down), refresh beside a found update, the ready update's
release notes, and more, which opens the Software panel.

The chip and the sheet share one reader (UpdateState), read at most once a second, so a press in the sheet shows on the
chip at once. Install asks with a slider first, and backs the GitHub SSH key up when the update flashes AGNOS
(utilities_mici.install_guard), as the Software panel's install now does. Nothing runs while the car is on: the view
disables every action then.
"""
import math
import subprocess
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

import raylib_nb as rl

from openpilot.bluepilot.system.updated import status as st
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import updater_view as uv
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.lib.updater_draw import TONES, draw_badge
from openpilot.selfdrive.ui.bp.lib.updater_reader import UpdaterReader
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.nav_widget import NavWidget

UPDATED_TIMEOUT = 10.0  # as the Software panels: how long a press waits for updated to answer
STOCK_TITLE = "openpilot.system.updated.updated"
CHECK_SIGNAL = "SIGUSR1"     # look for an update
DOWNLOAD_SIGNAL = "SIGHUP"   # fetch the one it found
REBOOT_ICON = "icons_mici/settings/device/reboot.png"

# the sheet's buttons
REPAIR = "repair"  # the updater is down: the repairs page, where Restart Updater is
REFRESH = "refresh"
NOTES = "notes"
MORE = "more"

MUTED = rl.Color(255, 255, 255, 150)
TEXT = rl.Color(236, 236, 236, 255)


@dataclass(frozen=True)
class Chip:
  label: str
  tone: str
  fraction: float | None  # the running step's progress; None while it has no percent (the pill pulses then)
  working: bool           # a step is running: the pill fills with its progress


@dataclass(frozen=True)
class Button:
  name: str     # hc.CHECK, hc.DOWNLOAD, uv.INSTALL, REPAIR, REFRESH, NOTES or MORE
  text: str
  enabled: bool
  primary: bool = False


def chip(v: uv.PanelView) -> Chip:
  """The home chip for this view: the step with its percent while the updater works, otherwise the state's title."""
  if v.progress is not None:
    return Chip(v.action_text or v.title, v.tone, v.progress.fraction, True)
  return Chip(v.title, v.tone, None, False)


def fact(v: uv.PanelView) -> str:
  """The sheet's second line: the branch the next update moves to, how this build stands against origin, or the branch."""
  facts = {f.label: f for f in v.facts}
  for label in ("Next branch", "Origin", "Target commit", "Branch"):
    if (f := facts.get(label)) is not None and f.value:
      return f"{label}: {f.value}"
  return ""


def buttons(v: uv.PanelView, offroad: bool, has_panel: bool) -> tuple[Button, ...]:
  """The sheet's buttons, left to right. The main action comes first: the view's (check, download or install), or the
  repairs page while the updater is down. While a step runs there is none: the sheet shows the step and its progress."""
  row: list[Button] = []
  if v.action in (hc.CHECK, hc.DOWNLOAD, uv.INSTALL):
    row.append(Button(v.action, v.action_text, v.action_enabled and offroad, True))
  elif v.running is False:
    row.append(Button(REPAIR, "Repair", offroad, True))
  if v.check_text:
    row.append(Button(REFRESH, v.check_text, v.check_enabled and offroad))
  if v.action == uv.INSTALL and v.notes:
    row.append(Button(NOTES, "Notes", True))
  if has_panel:
    row.append(Button(MORE, "More", True))
  return tuple(row)


class UpdateState:
  """The updater as the chip and the sheet see it, read at most once a second, and the presses that signal updated."""

  def __init__(self, params):
    self._reader = UpdaterReader(params)
    self._waiting_since = 0.0
    self.view = uv.panel_view(hc.UpdaterParams(), None, [], None, False, st.wall_time(), "Never")
    self.checked = "Never"

  def force(self) -> None:
    self._reader.force()

  def waiting(self) -> bool:
    """A press that updated hasn't answered yet: it answers by leaving idle, or the wait gives up after a while."""
    s, p = self._reader.status, self._reader.params
    busy = p.updater_state != "idle" or (s is not None and s.phase in st.WORK_PHASES and s.phase != st.PREPARING)
    if self._waiting_since and (busy or time.monotonic() - self._waiting_since > UPDATED_TIMEOUT):
      self._waiting_since = 0.0
    return bool(self._waiting_since)

  def poll(self) -> None:
    if not self._reader.due():
      return
    self._reader.read(ui_state.sm)
    now = st.wall_time()
    self.checked = uv.last_check(self._reader.params.last_update, now)
    self.view = self._reader.view(self.waiting(), self.checked, onroad=ui_state.is_onroad(), now=now)

  def signal(self, sig: str) -> None:
    self._waiting_since = time.monotonic()
    self._reader.force()
    threading.Thread(target=lambda: subprocess.run(["pkill", f"-{sig}", "-f", STOCK_TITLE], check=False),
                     daemon=True).start()


_state: UpdateState | None = None


def update_state() -> UpdateState:
  global _state
  if _state is None:
    _state = UpdateState(ui_state.params)
  return _state


# -- the chip ---------------------------------------------------------------------------------------------------------

CHIP_H = 44
CHIP_FONT = 28
CHIP_PAD = 16
CHEVRON_W = 14
CHEVRON_GAP = 10
SWEEP_S = 1.6
PULSE_S = 1.4


def draw_chevron(x: float, cy: float, color: rl.Color) -> None:
  """An upward chevron, CHEVRON_W wide, centered on cy."""
  h = CHEVRON_W / 2
  rl.draw_line_ex(rl.Vector2(x, cy + h / 2), rl.Vector2(x + CHEVRON_W / 2, cy - h / 2), 3, color)
  rl.draw_line_ex(rl.Vector2(x + CHEVRON_W / 2, cy - h / 2), rl.Vector2(x + CHEVRON_W, cy + h / 2), 3, color)


def draw_bar(bar: rl.Rectangle, fraction: float | None, color: rl.Color, track: rl.Color | None) -> None:
  """A progress bar (or a pill's fill) over `track`; with no fraction a segment sweeps along it."""
  if track is not None:
    rl.draw_rectangle_rounded(bar, 1.0, 12, track)
  if fraction is None:
    seg = bar.width * 0.3
    x = bar.x + (bar.width - seg) * ((time.monotonic() % SWEEP_S) / SWEEP_S)
    rl.draw_rectangle_rounded(rl.Rectangle(x, bar.y, seg, bar.height), 1.0, 12, color)
  elif fraction > 0:
    rl.draw_rectangle_rounded(rl.Rectangle(bar.x, bar.y, max(bar.height, bar.width * fraction), bar.height), 1.0, 12,
                              color)


class UpdateChip(Widget):
  """The updater's state on the home, right-aligned at the point set_anchor gives; a tap opens the sheet."""

  def __init__(self):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, 0, CHIP_H))
    self._chip = Chip("", hc.IDLE, None, False)
    self._max_w = 360.0

  @property
  def chip(self) -> Chip:
    return self._chip

  def set_anchor(self, right: float, center_y: float, max_width: float) -> None:
    """Places the chip with its right edge at `right`, centered on `center_y`, no wider than max_width."""
    self._max_w = max_width
    width = self._width()
    self.set_rect(rl.Rectangle(right - width, center_y - CHIP_H / 2, width, CHIP_H))

  def _text_room(self) -> float:
    return self._max_w - 2 * CHIP_PAD - CHEVRON_W - CHEVRON_GAP

  def _width(self) -> float:
    font = gui_app.font(FontWeight.SEMI_BOLD)
    label = fit(font, tr(self._chip.label), CHIP_FONT, self._text_room())
    return measure_text_cached(font, label, CHIP_FONT).x + 2 * CHIP_PAD + CHEVRON_W + CHEVRON_GAP

  def _update_state(self) -> None:
    state = update_state()
    state.poll()
    self._chip = chip(state.view)

  def _render(self, rect: rl.Rectangle) -> None:
    c = self._chip
    color = MUTED if c.tone in (hc.IDLE, hc.GOOD) else TONES[c.tone]
    alpha = 70 if self.is_pressed else 40
    if c.working and c.fraction is None:
      alpha += int(30 * (0.5 - 0.5 * math.cos(time.monotonic() * 2 * math.pi / PULSE_S)))
    rl.draw_rectangle_rounded(rect, 1.0, 12, tint(TONES[c.tone], alpha))
    if c.working and c.fraction is not None:
      draw_bar(rect, c.fraction, tint(TONES[c.tone], 70), None)
    font = gui_app.font(FontWeight.SEMI_BOLD)
    label = fit(font, tr(c.label), CHIP_FONT, self._text_room())
    size = measure_text_cached(font, label, CHIP_FONT)
    x = rect.x + CHIP_PAD
    rl.draw_text_ex(font, label, rl.Vector2(x, rect.y + (rect.height - size.y) / 2), CHIP_FONT, 0, color)
    draw_chevron(rect.x + rect.width - CHIP_PAD - CHEVRON_W, rect.y + rect.height / 2, color)


# -- the sheet --------------------------------------------------------------------------------------------------------

SIDE = 20
TOP = 24
BADGE_FONT, BADGE_H = 30, 46
CHECKED_FONT = 26
CHECKED_GAP = 16
BADGE_SLACK = 6  # fit() shortens a label that measures exactly its room
DETAIL_FONT = 30
FACT_FONT = 26
BAR_H = 8
BUTTON_H = 60
BUTTON_GAP = 10
BUTTON_FONTS = (28, 26, 24)  # the row's label size: the largest at which every label fits whole
BUTTON_MIN_PAD = 14          # each side of a label
BOTTOM = 14
TRACK = rl.Color(255, 255, 255, 30)
BUTTON_BG = rl.Color(255, 255, 255, 28)
BUTTON_PRESSED = rl.Color(255, 255, 255, 56)
DISABLED = rl.Color(255, 255, 255, 90)


def button_widths(labels: list[str], width: float, font) -> tuple[int, list[float]]:
  """The label size and each button's width for a row `width` wide: each button as wide as its label with padding plus
  an equal share of what's left, at the largest size that fits every label whole; equal widths if none does (the labels
  are then shortened)."""
  room = width - BUTTON_GAP * (len(labels) - 1)
  for size in BUTTON_FONTS:
    natural = [measure_text_cached(font, label, size).x + 2 * BUTTON_MIN_PAD for label in labels]
    if sum(natural) <= room:
      spare = room - sum(natural)
      extra = [spare / len(labels)] * len(labels)
      return size, [w + e for w, e in zip(natural, extra, strict=True)]
  return BUTTON_FONTS[-1], [room / len(labels)] * len(labels)


class UpdateSheetMici(NavWidget):
  def __init__(self, software_panel: Widget | None = None):
    super().__init__()
    self._panel = software_panel
    self._targets: list[tuple[Button, rl.Rectangle]] = []
    self._pressed: MousePos | None = None
    self._actions: dict[str, Callable[[], None]] = {
      hc.CHECK: lambda: self._signal(CHECK_SIGNAL),
      hc.DOWNLOAD: lambda: self._signal(DOWNLOAD_SIGNAL),
      REFRESH: lambda: self._signal(CHECK_SIGNAL),
      uv.INSTALL: self._install,
      REPAIR: self._repair,
      NOTES: self._notes,
      MORE: self._more,
    }

  @property
  def view(self) -> uv.PanelView:
    return update_state().view

  def buttons(self) -> tuple[Button, ...]:
    return buttons(self.view, ui_state.is_offroad(), self._panel is not None)

  def show_event(self) -> None:
    super().show_event()
    update_state().force()

  def _update_state(self) -> None:
    super()._update_state()
    update_state().poll()

  # -- presses -----------------------------------------------------------------------------------------------------

  def _handle_mouse_press(self, mouse_pos: MousePos) -> None:
    self._pressed = mouse_pos

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    super()._handle_mouse_release(mouse_pos)
    pressed, self._pressed = self._pressed, None
    if self.is_dismissing:
      return
    button = self.button_at(mouse_pos)
    if button is not None and pressed is not None and self.button_at(pressed) == button:
      self.press(button.name)

  def button_at(self, pos: MousePos) -> Button | None:
    for button, box in self._targets:
      if box.x <= pos.x <= box.x + box.width and box.y <= pos.y <= box.y + box.height:
        return button if button.enabled else None
    return None

  def press(self, name: str) -> None:
    """Runs the button named `name` if the sheet shows it and it can be pressed now."""
    if any(b.name == name and b.enabled for b in self.buttons()) and (action := self._actions.get(name)) is not None:
      action()

  def _signal(self, sig: str) -> None:
    from openpilot.common.time_helpers import system_time_valid
    if not system_time_valid():
      from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog
      gui_app.push_widget(BigDialog("", tr("Please connect to Wi-Fi to update.")))
      return
    update_state().signal(sig)

  def _install(self) -> None:
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.utilities_mici import install_guard
    from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog

    def reboot():
      if ui_state.is_offroad():
        threading.Thread(target=lambda: ui_state.params.put_bool("DoReboot", True, block=True), daemon=True).start()

    if not install_guard(reboot):
      gui_app.push_widget(BigConfirmationDialog(tr("install & reboot"), gui_app.texture(REBOOT_ICON, 64, 70), reboot))

  def _repair(self) -> None:
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.utilities_mici import UtilitiesMici
    gui_app.push_widget(UtilitiesMici())

  def _notes(self) -> None:
    from openpilot.selfdrive.ui.mici.widgets.dialog import SettingDescriptionDialog
    gui_app.push_widget(SettingDescriptionDialog(tr("release notes"), self.view.notes))

  def _more(self) -> None:
    panel = self._panel
    if panel is not None:
      self.dismiss(lambda: gui_app.push_widget(panel))

  # -- drawing -----------------------------------------------------------------------------------------------------

  def _render(self, rect: rl.Rectangle) -> None:
    v = self.view
    left, width = rect.x + SIDE, rect.width - 2 * SIDE
    medium, semi = gui_app.font(FontWeight.MEDIUM), gui_app.font(FontWeight.SEMI_BOLD)

    top = rect.y + TOP
    # the title's badge first; when it last checked goes in what's left, if a short phrase fits
    title = tr(v.title)
    badge_w = min(width, measure_text_cached(semi, title, BADGE_FONT).x + BADGE_FONT + BADGE_SLACK)
    draw_badge(title, v.tone, rl.Rectangle(left, top, badge_w, BADGE_H), BADGE_FONT)
    checked = self._checked_text()
    checked_size = measure_text_cached(medium, checked, CHECKED_FONT)
    if checked_size.x <= width - badge_w - CHECKED_GAP:
      rl.draw_text_ex(medium, checked, rl.Vector2(left + width - checked_size.x, top + (BADGE_H - checked_size.y) / 2),
                      CHECKED_FONT, 0, MUTED)

    y = top + BADGE_H + 10
    detail = v.progress.text if v.progress is not None and v.progress.text else v.detail
    lines = []
    if detail:
      # a step's progress keeps to one line (the bar goes under it); a reason or warning wraps to two, in place of the fact
      wrapped = wrap_text(medium, tr(detail), DETAIL_FONT, int(width))
      lines = wrapped[:1 if v.progress is not None else 2]
      if len(wrapped) > len(lines):  # the rest on the last line, cut with an ellipsis
        lines[-1] = fit(medium, " ".join(wrapped[len(lines) - 1:]), DETAIL_FONT, width)
      for line in lines:
        rl.draw_text_ex(medium, line, rl.Vector2(left, y), DETAIL_FONT, 0, TONES[hc.BAD] if v.tone == hc.BAD else TEXT)
        y += DETAIL_FONT + 6
      y += 4
    if v.progress is not None:  # the bar in place of the fact: the step matters more than the branch while it runs
      draw_bar(rl.Rectangle(left, y + 4, width, BAR_H), v.progress.fraction, TONES[v.tone], TRACK)
    elif len(lines) < 2 and (line := fact(v)):
      rl.draw_text_ex(medium, fit(medium, tr(line), FACT_FONT, width), rl.Vector2(left, y), FACT_FONT, 0, MUTED)

    row_y = rect.y + rect.height - BOTTOM - BUTTON_H

    row = self.buttons()
    self._targets = []
    if not row:
      return
    size, widths = button_widths([tr(b.text) for b in row], width, semi)
    x = left
    for button, w in zip(row, widths, strict=True):
      box = rl.Rectangle(x, row_y, w, BUTTON_H)
      self._targets.append((button, box))
      self._draw_button(button, box, semi, size)
      x += w + BUTTON_GAP

  @staticmethod
  def _checked_text() -> str:
    checked = update_state().checked
    return tr("never checked") if checked == "Never" else tr("checked {}").format(checked)

  def _draw_button(self, button: Button, box: rl.Rectangle, font, size: int) -> None:
    pressed = (self.is_pressed and button.enabled and self._pressed is not None
               and self.button_at(gui_app.last_mouse_event.pos) == button and self.button_at(self._pressed) == button)
    if button.primary and button.enabled:
      tone = TONES[self.view.tone if self.view.tone in (hc.INFO, hc.BAD, hc.WORK) else hc.INFO]
      rl.draw_rectangle_rounded(box, 0.5, 12, tint(tone, 110 if pressed else 70))
      color = TEXT
    else:
      rl.draw_rectangle_rounded(box, 0.5, 12, BUTTON_PRESSED if pressed else BUTTON_BG)
      color = TEXT if button.enabled else DISABLED
    label = fit(font, tr(button.text), size, box.width - 2 * BUTTON_MIN_PAD)
    text = measure_text_cached(font, label, size)
    rl.draw_text_ex(font, label, rl.Vector2(box.x + (box.width - text.x) / 2, box.y + (box.height - text.y) / 2),
                    size, 0, color)


_sheet: UpdateSheetMici | None = None


def open_update_sheet(software_panel: Widget | None = None) -> None:
  """Pushes the sheet, one for the life of the UI, unless it is open already."""
  global _sheet
  if _sheet is None:
    _sheet = UpdateSheetMici(software_panel)
  if not gui_app.widget_in_stack(_sheet):
    gui_app.push_widget(_sheet)
