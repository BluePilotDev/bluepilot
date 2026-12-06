"""
BluePilot Software card, on the comma 3X offroad home under Drive Stats (on a paired device; an unpaired one gives that
room to the Driving Models card). It shows a status badge, the last check, and details relevant to the current update
state. The button checks, downloads, or opens the ready update for review. A tap elsewhere opens Software settings.

What it shows is openpilot/selfdrive/ui/bp/lib/updater_view.card_view, read once a second by UpdaterReader, not per
frame. The button does what upstream's Software panel does: SIGUSR1 to updated to check, SIGHUP to download. An update
that is ready opens the home's own update view (release notes and Reboot and Update), so installing still goes through
upstream's flow.
"""
import subprocess
import time
from collections.abc import Callable

import raylib_nb as rl

from openpilot.bluepilot.system.updated import status as st
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import updater_view as uv
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.lib.updater_draw import TONES, draw_badge
from openpilot.selfdrive.ui.bp.lib.updater_reader import UpdaterReader, read_updater_params  # noqa: F401  (frame tests)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget
from bluepilot.ui.lib.colors import BPColors

# the Driving Models card's look (bluepilot/ui/widgets/model_info.py). Text is 40 or larger: the 3X's 5" screen.
CARD_BG = rl.Color(38, 38, 38, 255)
CARD_BORDER = rl.Color(255, 255, 255, 26)
TILE_BG = rl.Color(255, 255, 255, 13)
TILE_BORDER = rl.Color(255, 255, 255, 40)
DIM_COLOR = rl.Color(150, 150, 150, 255)
DISABLED_BG = rl.Color(255, 255, 255, 20)
PAD = 32
TITLE_SIZE = 56
TITLE_GAP = 18
PILL_SIZE = 40
PILL_H = 60
LABEL_SIZE = 40
VALUE_SIZE = 44
ROW_H = 56
ROW_GAP = 8
BUTTON_H = 104
BUTTON_SIZE = 46
PROGRESS_SIZE = 36
BUTTON_GAP = 24
UPDATED_TIMEOUT = 10.0  # as upstream's Software panel: how long a press waits for updated to answer
TITLE = "Software"
SWEEP_S = 1.6  # a step with no percent: a band sweeps across the button this often


class SoftwareCard(Widget):
  def __init__(self):
    super().__init__()
    self._on_review: Callable[[], None] | None = None
    self._on_open: Callable[[], None] | None = None
    self._waiting_since = 0.0
    self._reader = UpdaterReader(ui_state.params)
    self._view = hc.software_view(hc.UpdaterParams(), "never", False)
    self._progress: uv.Progress | None = None
    self._button_rect = rl.Rectangle(0, 0, 0, 0)

  def set_review_callback(self, callback: Callable[[], None]):
    """What "Review and install" does: the home's update view."""
    self._on_review = callback

  def set_open_callback(self, callback: Callable[[], None]):
    """What a tap on the card (not its button) does: the Software panel."""
    self._on_open = callback

  @staticmethod
  def preferred_height() -> float:
    return PAD + TITLE_SIZE + TITLE_GAP + 3 * ROW_H + 2 * ROW_GAP + BUTTON_GAP + BUTTON_H + PAD

  def show_event(self):
    super().show_event()
    self._reader.force()

  def _waiting(self, p: hc.UpdaterParams) -> bool:
    s = self._reader.status
    busy = p.updater_state != "idle" or (s is not None and s.phase in st.WORK_PHASES and s.phase != st.PREPARING)
    if self._waiting_since and (busy or time.monotonic() - self._waiting_since > UPDATED_TIMEOUT):
      self._waiting_since = 0.0
    return bool(self._waiting_since)

  def _update_state(self):
    if not self._reader.due():
      return
    self._reader.read(ui_state.sm)
    p = self._reader.params
    now = st.wall_time()
    checked = uv.last_check(p.last_update, now)
    self._view, self._progress = uv.card_view(self._reader.view(self._waiting(p), checked, now=now), checked)

  def _handle_mouse_release(self, mouse_pos: MousePos):
    super()._handle_mouse_release(mouse_pos)
    v = self._view
    if not rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), self._button_rect):
      if self._on_open:
        self._on_open()
      return
    if not v.action_enabled:
      return
    if v.action == hc.REVIEW:
      if self._on_review:
        self._on_review()
      return
    signal = {hc.CHECK: "SIGUSR1", hc.DOWNLOAD: "SIGHUP"}.get(v.action)
    if signal:
      self._waiting_since = time.monotonic()
      self._reader.force()
      subprocess.run(["pkill", f"-{signal}", "-f", "openpilot.system.updated.updated"], check=False)

  def _render(self, rect: rl.Rectangle):
    v = self._view
    roundness = min(1.0, 48 / max(min(rect.width, rect.height), 1))
    rl.draw_rectangle_rounded(rect, roundness, 10, CARD_BG)
    rl.draw_rectangle_rounded_lines_ex(rect, roundness, 10, 1, CARD_BORDER)

    bold = gui_app.font(FontWeight.BOLD)
    semi = gui_app.font(FontWeight.SEMI_BOLD)
    medium = gui_app.font(FontWeight.MEDIUM)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD

    rl.draw_text_ex(bold, TITLE, rl.Vector2(x, y), TITLE_SIZE, 0, rl.WHITE)
    title_w = measure_text_cached(bold, TITLE, TITLE_SIZE).x + TITLE_GAP
    draw_badge(v.status, v.tone, rl.Rectangle(x + title_w, y + 4, w - title_w, PILL_H), PILL_SIZE, align_right=True)
    y += TITLE_SIZE + TITLE_GAP

    label_w = max((measure_text_cached(medium, f.label, LABEL_SIZE).x for f in v.facts), default=0) + 28
    for fact in v.facts:
      ty = y + (ROW_H - VALUE_SIZE) / 2
      rl.draw_text_ex(medium, fact.label, rl.Vector2(x, ty + (VALUE_SIZE - LABEL_SIZE) / 2), LABEL_SIZE, 0, DIM_COLOR)
      color = rl.WHITE if fact.tone == hc.IDLE else TONES[fact.tone]
      rl.draw_text_ex(semi, fit(semi, fact.value, VALUE_SIZE, w - label_w), rl.Vector2(x + label_w, ty), VALUE_SIZE, 0,
                      color)
      y += ROW_H + ROW_GAP

    # the button, at the card's foot
    self._button_rect = rl.Rectangle(0, 0, 0, 0)
    if v.action_text:  # a busy updater shows its state on a disabled button
      b = rl.Rectangle(x, rect.y + rect.height - PAD - BUTTON_H, w, BUTTON_H)
      primary = v.action in (hc.DOWNLOAD, hc.REVIEW)
      pressed = self.is_pressed
      if not v.action_enabled:
        rl.draw_rectangle_rounded(b, 0.4, 12, DISABLED_BG)
        if self._progress is not None:
          self._draw_progress(b, self._progress)
      elif primary:
        rl.draw_rectangle_rounded(b, 0.4, 12, BPColors.darker(BPColors.ACCENT) if pressed else BPColors.ACCENT)
      else:
        rl.draw_rectangle_rounded(b, 0.4, 12, tint(rl.WHITE, 40) if pressed else TILE_BG)
        rl.draw_rectangle_rounded_lines_ex(b, 0.4, 12, 2, TILE_BORDER)
      text_w = b.width - 40
      if self._progress is not None:
        text_size = PROGRESS_SIZE
        step, separator, metrics = v.action_text.partition(", ")
        if (separator and measure_text_cached(bold, v.action_text, text_size).x > text_w
            and measure_text_cached(bold, step, text_size).x <= text_w
            and measure_text_cached(bold, metrics, text_size).x <= text_w):
          lines = [step, metrics]
        else:
          lines = wrap_text(bold, v.action_text, text_size, text_w)
          if len(lines) > 2:
            lines = [lines[0], fit(bold, " ".join(lines[1:]), text_size, text_w)]
      else:
        text_size = BUTTON_SIZE
        lines = [fit(bold, v.action_text, text_size, text_w)]
      color = rl.WHITE if v.action_enabled or self._progress is not None else DIM_COLOR
      line_h = text_size * FONT_SCALE
      center_y = b.y + (b.height - (len(lines) - 1) * line_h) / 2
      for i, line in enumerate(lines):
        size = measure_text_cached(bold, line, text_size)
        rl.draw_text_ex(bold, line, rl.Vector2(b.x + (b.width - size.x) / 2, center_y + i * line_h - size.y / 2),
                        text_size, 0, color)
      self._button_rect = b

  @staticmethod
  def _draw_progress(b: rl.Rectangle, progress: uv.Progress) -> None:
    """The step's progress as the busy button's fill; a band that sweeps across it when the step has no percent."""
    tone = TONES[hc.WORK]
    if progress.fraction is not None:
      w = b.width * progress.fraction
      fill = rl.Rectangle(b.x, b.y, w, b.height)
    else:
      phase = (time.monotonic() % SWEEP_S) / SWEEP_S
      band = b.width * 0.3
      x0 = b.x - band + (b.width + band) * phase
      fill = rl.Rectangle(max(b.x, x0), b.y, min(b.x + b.width, x0 + band) - max(b.x, x0), b.height)
    if fill.width < 2:
      return
    # the button's corner radius, no larger than the fill allows (no scissor: the card may be drawn inside one)
    radius = min(0.2 * b.height, fill.width / 2)
    rl.draw_rectangle_rounded(fill, 2 * radius / min(fill.width, fill.height), 12, tint(tone, 70))
