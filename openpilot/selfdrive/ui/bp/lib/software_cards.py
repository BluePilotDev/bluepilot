"""BluePilot: what the comma 3X Software panel and its Repair & Utilities page share: the card and row drawing, and a
reader for the submodules and the repair jobs (git takes a moment per submodule, so it reads on a thread).
"""
import threading
import time
from dataclasses import dataclass

import raylib_nb as rl

from openpilot.bluepilot.system import software_repair as sr
from openpilot.bluepilot.system.updated import submodules
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.lib.software_icons import CHEVRON, draw_icon
from openpilot.selfdrive.ui.bp.lib.updater_draw import TONES
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached

CARD = rl.Color(21, 21, 21, 255)
CARD_DOWN = rl.Color(38, 38, 38, 255)
DIVIDER = rl.Color(36, 36, 36, 255)
ICON_BG = rl.Color(255, 255, 255, 18)
BUTTON = rl.Color(255, 255, 255, 18)
BUTTON_DOWN = rl.Color(255, 255, 255, 40)
BUTTON_LINE = rl.Color(255, 255, 255, 46)
DIM = rl.Color(150, 150, 150, 255)
MUTED = rl.Color(200, 200, 200, 255)
DANGER = rl.Color(234, 70, 70, 255)
DANGER_TEXT = rl.Color(255, 110, 110, 255)
DANGER_BG = rl.Color(234, 70, 70, 16)
ACCENT_TEXT = rl.Color(95, 176, 255, 255)

RADIUS = 28
TITLE_SIZE = 44
VALUE_SIZE = 38
RECENT_S = 15 * 60          # how long a finished repair's outcome stays on its row


def roundness(rect: rl.Rectangle, radius: float) -> float:
  return min(1.0, 2 * radius / max(min(rect.width, rect.height), 1))


def card(rect: rl.Rectangle, color: rl.Color = CARD, radius: float = RADIUS) -> None:
  rl.draw_rectangle_rounded(rect, roundness(rect, radius), 12, color)


def text(value: str, x: float, y: float, size: int, color: rl.Color, weight: FontWeight = FontWeight.MEDIUM) -> None:
  rl.draw_text_ex(gui_app.font(weight), value, rl.Vector2(x, y), size, 0, color)


def tone_color(tone: str, idle: rl.Color = DIM) -> rl.Color:
  return idle if tone == hc.IDLE else TONES[tone]


def button(rect: rl.Rectangle, label: str, enabled: bool, pressed: bool, kind: str = "plain", size: int = 40) -> None:
  """kind: plain (outlined), primary (accent fill) or danger (red outline and text)."""
  r = roundness(rect, 24)
  if kind == "primary" and enabled:
    from bluepilot.ui.lib.colors import BPColors

    rl.draw_rectangle_rounded(rect, r, 12, BPColors.darker(BPColors.ACCENT) if pressed else BPColors.ACCENT)
  else:
    fill = BUTTON_DOWN if pressed else (BUTTON if enabled else tint(rl.WHITE, 8))
    if kind == "danger" and enabled:
      fill = tint(DANGER, 70 if pressed else 40)
    rl.draw_rectangle_rounded(rect, r, 12, fill)
    rl.draw_rectangle_rounded_lines_ex(rect, r, 12, 2, tint(DANGER, 130) if kind == "danger" and enabled else BUTTON_LINE)
  font = gui_app.font(FontWeight.SEMI_BOLD)
  label = fit(font, label, size, rect.width - 24)
  measured = measure_text_cached(font, label, size)
  color = (DANGER_TEXT if kind == "danger" else rl.WHITE) if enabled else DIM
  text(label, rect.x + (rect.width - measured.x) / 2, rect.y + (rect.height - measured.y) / 2, size, color, FontWeight.SEMI_BOLD)


def icon_box(rect: rl.Rectangle, icon: str, color: rl.Color, background: rl.Color = ICON_BG) -> None:
  card(rect, background, 22)
  inset = rect.width * 0.24
  draw_icon(icon, rl.Rectangle(rect.x + inset, rect.y + inset, rect.width - 2 * inset, rect.height - 2 * inset), color)


def row_text(x: float, w: float, rect: rl.Rectangle, title: str, value: str, title_color: rl.Color, value_color: rl.Color,
             title_size: int = TITLE_SIZE, value_size: int = VALUE_SIZE) -> None:
  """A title over a one-line value, centered in rect's height."""
  bold, medium = gui_app.font(FontWeight.SEMI_BOLD), gui_app.font(FontWeight.MEDIUM)
  gap = 4
  block = title_size * FONT_SCALE + (gap + value_size * FONT_SCALE if value else 0)
  y = rect.y + (rect.height - block) / 2
  text(fit(bold, title, title_size, w), x, y, title_size, title_color, FontWeight.SEMI_BOLD)
  if value:
    text(fit(medium, value, value_size, w), x, y + title_size * FONT_SCALE + gap, value_size, value_color)


def nav_row(rect: rl.Rectangle, icon: str, title: str, value: str, tone: str, enabled: bool, pressed: bool) -> None:
  """A row that opens something: icon, title, its state underneath, chevron."""
  card(rect, CARD_DOWN if pressed else CARD)
  pad = 28
  box = min(76, rect.height - 2 * 18)
  icon_color = (ACCENT_TEXT if tone == hc.IDLE else TONES[tone]) if enabled else DIM
  icon_box(rl.Rectangle(rect.x + pad, rect.y + (rect.height - box) / 2, box, box), icon, icon_color)
  chevron = 36
  draw_icon(CHEVRON, rl.Rectangle(rect.x + rect.width - pad - chevron, rect.y + (rect.height - chevron) / 2, chevron, chevron),
            rl.Color(110, 110, 110, 255))
  x = rect.x + pad + box + 26
  row_text(x, rect.x + rect.width - pad - chevron - 16 - x, rect, title, value, rl.WHITE if enabled else DIM,
           tone_color(tone) if enabled else DIM)


# -- what the rows say ---------------------------------------------------------------------------------------------

def submodule_summary(modules: list[dict] | None) -> tuple[str, str]:
  if modules is None:
    return tr("Reading..."), hc.IDLE
  if not modules:
    return tr("None in this build"), hc.IDLE
  differs = [m for m in modules if m["state"] != submodules.CURRENT]
  if len(differs) == 1:
    return tr("{} out of sync").format(differs[0]["path"].rsplit("/", 1)[-1]), hc.WORK
  if differs:
    return tr("{} out of sync").format(len(differs)), hc.WORK
  return tr("{} of {} current").format(len(modules), len(modules)), hc.GOOD


REPAIR_DONE = {
  sr.DISCARD: "Downloaded update removed",
  sr.REBUILD: "Rebooting to rebuild",
  sr.RESET: "Reset to origin, rebooting",
}


def repair_status(job: dict | None, now: float) -> tuple[str, str] | None:
  """(text, tone) for the last repair: running, or finished within RECENT_S. None otherwise, and for a preview's
  outcome (the reset page shows that)."""
  if not job:
    return None
  if job["state"] == sr.RUNNING:
    return tr(job.get("step") or "Starting") + "...", hc.WORK
  if job["action"] == sr.PREVIEW or now - (job.get("finished") or 0) > RECENT_S:
    return None
  if job["state"] == sr.FAILED:
    return tr("Failed: {}").format(tr(job.get("error") or "unknown error")), hc.BAD
  if job["action"] == sr.OWNERSHIP:
    paths = job.get("result", {}).get("paths", 0)
    return (tr("Repaired {} paths").format(paths) if paths else tr("Nothing to repair")), hc.GOOD
  return tr(REPAIR_DONE[job["action"]]), hc.GOOD


@dataclass(frozen=True)
class RepairData:
  modules: list[dict] | None = None
  sync_job: dict | None = None
  repair_job: dict | None = None
  prebuilt: bool = False
  busy: bool = False


class RepairReader:
  """Reads the jobs on a thread while a page is shown: every REFRESH_S, every RUNNING_S while a job runs, and nothing
  onroad (every repair refuses to run then). The submodule listing (a few git commands per submodule) is read only
  when a page opens (force()) and when a job ends."""
  REFRESH_S = 5.0
  RUNNING_S = 1.0

  def __init__(self):
    self._lock = threading.Lock()
    self._data = RepairData()
    self._loading = False
    self._read_at = 0.0
    self._list = True
    self._was_running = False

  @property
  def data(self) -> RepairData:
    with self._lock:
      return self._data

  def force(self) -> None:
    self._read_at, self._list = 0.0, True

  def _read(self, list_modules: bool) -> None:
    try:
      old = self.data
      if list_modules or old.modules is None:
        listing = submodules.listing()
        modules, sync_job = listing["submodules"], listing["job"]
      else:
        modules, sync_job = old.modules, submodules.job()
      data = RepairData(modules, sync_job, sr.job(), sr.prebuilt(), sr.busy())
    except Exception:  # a broken checkout still draws the pages
      data = RepairData(modules=[])
    with self._lock:
      self._data, self._loading = data, False

  def poll(self, offroad: bool = True) -> None:
    data = self.data
    running = data.busy or any(j and j["state"] == sr.RUNNING for j in (data.sync_job, data.repair_job))
    if self._was_running and not running:
      self._list = True  # a job ended: a sync or reset moved the submodules
    self._was_running = running
    with self._lock:
      interval = self.RUNNING_S if running else self.REFRESH_S
      due = not self._loading and (self._read_at == 0.0 or (offroad and time.monotonic() - self._read_at > interval))
      if due:
        self._loading, self._read_at = True, time.monotonic()
        list_modules, self._list = self._list, False
    if due:
      threading.Thread(target=self._read, args=(list_modules,), daemon=True).start()
