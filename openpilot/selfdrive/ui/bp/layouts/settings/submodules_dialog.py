"""Full-screen submodule list on the comma 3X: a card per submodule, two to a row, with its state, its pinned and
checked-out commits and where it comes from, and a sync to the pin on one that differs. Sync All is in the footer.

The list is read by a worker thread (git takes a moment per submodule) and refreshed every few seconds while open.
A sync runs as its own process (bluepilot.system.updated.submodules), so leaving the page doesn't stop it.
"""
import math
import threading
import time

import raylib_nb as rl

from openpilot.bluepilot.system.updated import status as st
from openpilot.bluepilot.system.updated import submodules
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.lib.updater_draw import TONES, draw_badge
from openpilot.selfdrive.ui.bp.widgets.fullscreen_page import FullscreenPage, HEADER_PAD
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.scroll_panel import GuiScrollPanel
from openpilot.system.ui.lib.text_measure import measure_text_cached

CARD = rl.Color(21, 21, 21, 255)
DIVIDER = rl.Color(56, 56, 56, 255)
DIM = rl.Color(150, 150, 150, 255)
MUTED = rl.Color(200, 200, 200, 255)
BUTTON = rl.Color(255, 255, 255, 18)
BUTTON_DOWN = rl.Color(255, 255, 255, 40)
BUTTON_LINE = rl.Color(255, 255, 255, 40)
PAD = 36
GAP = 28
COLUMNS = 2
CELL_GAP = 16
CELL_MIN_H = 170
NAME_SIZE = 44
DETAIL_SIZE = 34
BADGE_SIZE, BADGE_H = 34, 56
BUTTON_W, BUTTON_H = 200, 84
FOOTER_H = 120
REFRESH_S = 3.0
RUNNING_REFRESH_S = 1.0

STATES = {
  submodules.CURRENT: (tr("Current"), hc.GOOD),
  submodules.DIFFERS: (tr("Out of sync"), hc.WORK),
  submodules.MISSING: (tr("Not downloaded"), hc.IDLE),
}


def _text(text: str, x: float, y: float, size: int, color: rl.Color, weight: FontWeight = FontWeight.MEDIUM) -> None:
  rl.draw_text_ex(gui_app.font(weight), text, rl.Vector2(x, y), size, 0, color)


def _roundness(rect: rl.Rectangle, radius: float) -> float:
  return min(1.0, 2 * radius / max(min(rect.width, rect.height), 1))


def updater_busy() -> bool:
  p = ui_state.params
  s = st.read_status(p)
  return (s is not None and s.phase in st.WORK_PHASES) or p.get("UpdaterState") not in (None, "", "idle")


def job_line(job: dict | None, modules: list[dict]) -> tuple[str, str]:
  """(text, tone) for the footer: the running or last sync."""
  if not job:
    differs = sum(m["state"] != submodules.CURRENT for m in modules)
    return (tr("All submodules match this build.") if modules and not differs else
            tr("{} out of sync with this build.").format(differs) if differs else ""), hc.IDLE
  target = tr("all submodules") if job["target"] == "all" else job["target"]
  if job["state"] == submodules.RUNNING:
    return tr("Syncing {}...").format(target), hc.WORK
  if job["state"] == submodules.FAILED:
    return tr("Sync of {} failed: {}").format(target, job.get("error") or tr("unknown error")), hc.BAD
  return tr("Synced {}. Restart openpilot to use it.").format(target), hc.GOOD


class SubmodulesDialog(FullscreenPage):
  def __init__(self):
    super().__init__(tr("Submodules"))
    self._scroll = GuiScrollPanel()
    self._lock = threading.Lock()
    self._data: dict | None = None
    self._loading = False
    self._read_at = 0.0
    self._busy = False
    self._message = ""
    self._targets: list[tuple[rl.Rectangle, str]] = []

  def show_event(self):
    super().show_event()
    self._scroll.set_offset(0)
    self._message = ""
    self._read_at = 0.0

  def _read(self) -> None:
    try:
      data = submodules.listing()
      busy = updater_busy() or submodules.repairing()  # a Software repair holds the checkout too
    except Exception as error:  # a broken checkout still shows the page
      data, busy = {"submodules": [], "job": None, "error": str(error)}, False
    with self._lock:
      self._data, self._busy, self._loading = data, busy, False

  def _update_state(self):
    super()._update_state()
    if not self.is_visible:
      return
    with self._lock:
      running = bool(self._data and self._data.get("job") and self._data["job"]["state"] == submodules.RUNNING)
      due = not self._loading and time.monotonic() - self._read_at > (RUNNING_REFRESH_S if running else REFRESH_S)
      if due:
        self._loading, self._read_at = True, time.monotonic()
    if due:
      threading.Thread(target=self._read, daemon=True).start()

  def _can_sync(self) -> bool:
    job = (self._data or {}).get("job")
    return (ui_state.is_offroad() and not self._busy and not (job and job["state"] == submodules.RUNNING))

  def _sync(self, target: str) -> None:
    if not self._can_sync():
      return
    try:
      submodules.start(target)
      self._message = ""
    except (OSError, ValueError, PermissionError) as error:
      self._message = str(error)
    self._read_at = 0.0

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    if not self._scroll.is_touch_valid():
      return
    for rect, target in self._targets:
      if rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), rect):
        self._sync(target)
        return

  def _render_header_detail(self, rect: rl.Rectangle) -> None:
    modules = (self._data or {}).get("submodules", [])
    if not modules:
      return
    current = sum(m["state"] == submodules.CURRENT for m in modules)
    label = tr("{} of {} current").format(current, len(modules))
    size = measure_text_cached(gui_app.font(FontWeight.MEDIUM), label, 40)
    _text(label, rect.x + rect.width - HEADER_PAD - size.x, rect.y + (rect.height - size.y) / 2, 40, DIM)

  def _button(self, rect: rl.Rectangle, label: str, enabled: bool, target: str) -> None:
    pos = gui_app.last_mouse_event.pos
    pressed = enabled and self.is_pressed and rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), rect)
    rl.draw_rectangle_rounded(rect, _roundness(rect, 22), 12, BUTTON_DOWN if pressed else (BUTTON if enabled else tint(rl.WHITE, 8)))
    rl.draw_rectangle_rounded_lines_ex(rect, _roundness(rect, 22), 12, 2, BUTTON_LINE)
    font = gui_app.font(FontWeight.SEMI_BOLD)
    size = measure_text_cached(font, label, 38)
    _text(label, rect.x + (rect.width - size.x) / 2, rect.y + (rect.height - size.y) / 2, 38, rl.WHITE if enabled else DIM,
          FontWeight.SEMI_BOLD)
    if enabled:
      self._targets.append((rect, target))

  def _render_body(self, rect: rl.Rectangle) -> None:
    self._targets = []
    with self._lock:
      data = self._data
    grid = rl.Rectangle(rect.x, rect.y, rect.width, rect.height - FOOTER_H - GAP)
    if data is None or not data.get("submodules"):
      rl.draw_rectangle_rounded(grid, _roundness(grid, 28), 12, CARD)
      message = tr("Reading submodules...") if data is None else data.get("error") or tr("This build has no submodules.")
      _text(message, grid.x + PAD, grid.y + PAD, NAME_SIZE, DIM)
      self._render_footer(rl.Rectangle(rect.x, rect.y + rect.height - FOOTER_H, rect.width, FOOTER_H),
                          (data or {}).get("job"), [])
      return
    modules = data["submodules"]
    can_sync = self._can_sync()
    rows = math.ceil(len(modules) / COLUMNS)
    cell_h = max(CELL_MIN_H, (grid.height - (rows - 1) * CELL_GAP) / rows)
    cell_w = (grid.width - (COLUMNS - 1) * CELL_GAP) / COLUMNS
    offset = self._scroll.update(grid, rl.Rectangle(grid.x, grid.y, grid.width, rows * cell_h + (rows - 1) * CELL_GAP))
    rl.begin_scissor_mode(int(grid.x), int(grid.y), int(grid.width), int(grid.height))
    for i, module in enumerate(modules):
      cell = rl.Rectangle(grid.x + (i % COLUMNS) * (cell_w + CELL_GAP), grid.y + offset + (i // COLUMNS) * (cell_h + CELL_GAP),
                          cell_w, cell_h)
      if cell.y > grid.y + grid.height or cell.y + cell.height < grid.y:
        continue
      self._draw_module(cell, module, can_sync)
    rl.end_scissor_mode()
    self._render_footer(rl.Rectangle(rect.x, rect.y + rect.height - FOOTER_H, rect.width, FOOTER_H), data.get("job"), modules)

  def _draw_module(self, cell: rl.Rectangle, module: dict, can_sync: bool) -> None:
    """One submodule: its name and state, the pinned and checked-out commits, where it comes from, and Sync."""
    label, tone = STATES[module["state"]]
    current = module["state"] == submodules.CURRENT
    rl.draw_rectangle_rounded(cell, _roundness(cell, 28), 12, CARD)
    if not current:
      rl.draw_rectangle_rounded_lines_ex(cell, _roundness(cell, 28), 12, 3, tint(TONES[tone], 110))
    font, bold = gui_app.font(FontWeight.MEDIUM), gui_app.font(FontWeight.SEMI_BOLD)
    x = cell.x + PAD
    right = cell.x + cell.width - PAD
    if not current:
      button = rl.Rectangle(right - BUTTON_W, cell.y + (cell.height - BUTTON_H) / 2, BUTTON_W, BUTTON_H)
      self._button(button, tr("Sync"), can_sync, module["path"])
      right = button.x - GAP
    lines = 3
    block = NAME_SIZE * 1.2 + (lines - 1) * (DETAIL_SIZE * 1.2 + 6)
    y = cell.y + (cell.height - block) / 2
    badge_w = measure_text_cached(bold, label, BADGE_SIZE).x + BADGE_SIZE
    name = fit(bold, module["path"], NAME_SIZE, right - x - GAP - badge_w)
    _text(name, x, y, NAME_SIZE, rl.WHITE, FontWeight.SEMI_BOLD)
    name_w = measure_text_cached(bold, name, NAME_SIZE).x
    draw_badge(label, tone, rl.Rectangle(x + name_w + GAP, y + (NAME_SIZE * 1.2 - BADGE_H) / 2, badge_w, BADGE_H), BADGE_SIZE)
    y += NAME_SIZE * 1.2 + 6
    # The font has no middle dot or dash: plain separators only.
    pinned = module["pinned"][:7] or "-"
    checked = module["checkedOut"][:7] or tr("none")
    detail = tr("at {}").format(pinned) if current else tr("pin {}, here {}").format(pinned, checked)
    detail_x = x
    if module["dirty"]:
      dirty = tr("Local changes") + "   "
      _text(dirty, x, y, DETAIL_SIZE, TONES[hc.BAD])
      detail_x += measure_text_cached(font, dirty, DETAIL_SIZE).x
    _text(fit(font, detail, DETAIL_SIZE, right - detail_x), detail_x, y, DETAIL_SIZE, MUTED if not current else DIM)
    y += DETAIL_SIZE * 1.2 + 6
    _text(fit(font, module["url"], DETAIL_SIZE, right - x), x, y, DETAIL_SIZE, DIM)

  def _render_footer(self, rect: rl.Rectangle, job: dict | None, modules: list[dict]) -> None:
    rl.draw_rectangle_rounded(rect, _roundness(rect, 28), 12, CARD)
    button = rl.Rectangle(rect.x + rect.width - PAD - 300, rect.y + (rect.height - BUTTON_H) / 2, 300, BUTTON_H)
    any_out = any(m["state"] != submodules.CURRENT for m in modules)
    self._button(button, tr("Sync all"), self._can_sync() and any_out, "all")
    text, tone = job_line(job, modules)
    if self._message:
      text, tone = self._message, hc.BAD
    elif not ui_state.is_offroad():
      text, tone = tr("Park to sync submodules."), hc.IDLE
    elif self._busy:
      text, tone = tr("The updater or a repair is working; sync when it is done."), hc.IDLE
    font = gui_app.font(FontWeight.MEDIUM)
    text = fit(font, text, 38, button.x - GAP - rect.x - PAD)
    size = measure_text_cached(font, text, 38)
    _text(text, rect.x + PAD, rect.y + (rect.height - size.y) / 2, 38, MUTED if tone == hc.IDLE else TONES[tone])
