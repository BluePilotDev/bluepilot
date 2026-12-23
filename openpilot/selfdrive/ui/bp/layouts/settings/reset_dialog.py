"""Full-screen Reset to origin page on the comma 3X, opened from Repair & Utilities.

Opening it asks origin for the branch's commit (a preview job, bluepilot/system/software_repair.py) and then says what a
reset removes (local commits origin doesn't have, changed and untracked files, a downloaded update) and what it keeps.
The reset starts only after Hold to Reset is held for HOLD_S, and goes to the commit the preview found, not whatever
origin has by then. It runs as its own process and reboots when it's done; the page shows its steps, or why it failed.
"""
import math
import time

import raylib_nb as rl

from openpilot.bluepilot.system import software_repair as sr
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import software_cards as sc
from openpilot.selfdrive.ui.bp.lib import software_icons as icons
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.lib.updater_draw import TONES
from openpilot.selfdrive.ui.bp.widgets.fullscreen_page import FullscreenPage
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, MouseEvent, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached

PAD = 48
GAP = 28
HEAD_SIZE = 56
SUB_SIZE = 40
LIST_TITLE_SIZE = 40
LIST_SIZE = 42
BUTTON_H = 124
CANCEL_W = 380
HOLD_S = 2.0
READ_S = 0.5
BAR_H = 16

ASKING, BUSY, PREVIEW_FAILED, READY, RESETTING, FAILED, REBOOTING = (
  "asking", "busy", "preview failed", "ready", "resetting", "failed", "rebooting")
CANCEL, HOLD, RETRY = "cancel", "hold", "retry"


def plural(n: int, one: str, many: str) -> str:
  return (tr(one) if n == 1 else tr(many)).format(n)


def removed_lines(preview: dict) -> list[str]:
  lines = []
  if preview.get("ahead"):
    lines.append(plural(preview["ahead"], "{} local commit origin doesn't have", "{} local commits origin doesn't have"))
  if preview.get("changed"):
    lines.append(plural(preview["changed"], "{} changed or untracked file", "{} changed or untracked files"))
  if preview.get("submodules"):
    lines.append(plural(preview["submodules"], "Work in {} submodule, saved on its own bp-backup branch",
                        "Work in {} submodules, each saved on its own bp-backup branch"))
  if preview.get("staged"):
    lines.append(tr("The downloaded update"))
  return lines or [tr("Nothing: this checkout matches origin")]


KEPT = ("Settings, drives and logs in /data", "The GitHub SSH key and the build", "What's removed, on a bp-backup branch")


def phase(job: dict | None, requested_at: float, resetting: bool) -> str:
  """Where the page is, from the last job and when this page asked for its own."""
  if job is None or (job.get("started") or 0) < requested_at - 1:
    return ASKING if not resetting else RESETTING
  if job["action"] == sr.PREVIEW:
    return {sr.RUNNING: ASKING, sr.DONE: READY, sr.FAILED: PREVIEW_FAILED}[job["state"]]
  if job["action"] == sr.RESET:
    return {sr.RUNNING: RESETTING, sr.DONE: REBOOTING, sr.FAILED: FAILED}[job["state"]]
  return BUSY if job["state"] == sr.RUNNING else ASKING


class ResetDialog(FullscreenPage):
  def __init__(self):
    super().__init__(tr("Reset to Origin"))
    self._job: dict | None = None
    self._requested_at = 0.0
    self._resetting = False
    self._read_at = 0.0
    self._hold_since: float | None = None
    self._error = ""
    self._touch = rl.Vector2(-1, -1)  # where the finger is while it's down
    self._targets: list[tuple[rl.Rectangle, str]] = []

  def show_event(self):
    super().show_event()
    self._resetting, self._hold_since, self._error = False, None, ""
    job = sr.job()
    if job and job["state"] == sr.RUNNING and job["action"] in (sr.PREVIEW, sr.RESET):
      # the page was left and opened again: follow the job that's running instead of asking again
      self._requested_at, self._job, self._read_at = job.get("started") or 0.0, job, 0.0
      self._resetting = job["action"] == sr.RESET
    else:
      self._ask()

  def _ask(self) -> None:
    from openpilot.bluepilot.system.updated.status import wall_time

    self._requested_at, self._job, self._error = wall_time(), None, ""
    try:
      sr.start(sr.PREVIEW)
    except (OSError, ValueError, PermissionError) as error:
      self._error = str(error)
    self._read_at = 0.0

  @property
  def phase(self) -> str:
    return phase(self._job, self._requested_at, self._resetting)

  def _hold_rect(self) -> rl.Rectangle | None:
    return next((rect for rect, name in self._targets if name == HOLD), None)

  def _update_state(self):
    super()._update_state()
    if not self.is_visible:
      return
    now = time.monotonic()
    if now - self._read_at > READ_S:
      self._read_at = now
      self._job = sr.job()
    rect = self._hold_rect()
    holding = (rect is not None and self.phase == READY and ui_state.is_offroad() and self.is_pressed
               and rl.check_collision_point_rec(self._touch, rect))
    if not holding:
      self._hold_since = None
    elif self._hold_since is None:
      self._hold_since = now
    elif now - self._hold_since >= HOLD_S:
      self._hold_since = None
      self._reset()

  def _reset(self) -> None:
    from openpilot.bluepilot.system.updated.status import wall_time

    target = (self._job or {}).get("result", {}).get("target", "")
    try:
      sr.start(sr.RESET, target)
      self._requested_at, self._resetting, self._error = wall_time(), True, ""
    except (OSError, ValueError, PermissionError) as error:
      self._error = str(error)

  def _handle_mouse_event(self, mouse_event: MouseEvent) -> None:
    self._touch = rl.Vector2(mouse_event.pos.x, mouse_event.pos.y)

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    for rect, name in self._targets:
      if rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), rect):
        if name == CANCEL:
          self._close_page()
        elif name == RETRY:
          self._ask()
        return

  # -- drawing ------------------------------------------------------------------------------------------------------

  def _down(self, rect: rl.Rectangle) -> bool:
    pos = gui_app.last_mouse_event.pos
    return self.is_pressed and rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), rect)

  def _render_body(self, rect: rl.Rectangle) -> None:
    self._targets = []
    sc.card(rect)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    box = 104
    sc.icon_box(rl.Rectangle(x, y, box, box), icons.RESET, sc.DANGER_TEXT, tint(sc.DANGER, 36))
    tx = x + box + GAP
    result = (self._job or {}).get("result", {})
    state = self.phase
    head, sub, sub_tone = self._heading(state, result)
    bold, medium = gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.MEDIUM)
    sc.text(fit(bold, head, HEAD_SIZE, x + w - tx), tx, y + 4, HEAD_SIZE, rl.WHITE, FontWeight.BOLD)
    sc.text(fit(medium, sub, SUB_SIZE, x + w - tx), tx, y + 4 + HEAD_SIZE * FONT_SCALE + 6, SUB_SIZE,
            sc.tone_color(sub_tone, sc.MUTED))
    y += box + 2 * GAP

    buttons_y = rect.y + rect.height - PAD - BUTTON_H
    middle = rl.Rectangle(x, y, w, buttons_y - GAP - y)
    if state in (READY, FAILED, REBOOTING) and result.get("target"):
      self._draw_lists(middle, result)
    elif state in (ASKING, RESETTING):
      bar = rl.Rectangle(x, middle.y + middle.height / 2 - BAR_H / 2, w, BAR_H)
      sc.card(bar, rl.Color(44, 44, 44, 255), BAR_H / 2)
      seg = w * 0.25
      sx = x + (w - seg) * (0.5 + 0.5 * math.sin(time.monotonic() * 2 * math.pi / 1.6))
      sc.card(rl.Rectangle(sx, bar.y, seg, BAR_H), TONES[hc.WORK], BAR_H / 2)

    self._draw_buttons(rl.Rectangle(x, buttons_y, w, BUTTON_H), state)

  def _heading(self, state: str, result: dict) -> tuple[str, str, str]:
    branch, target = result.get("branch", ""), result.get("target", "")[:7]
    if self._error:
      return tr("Reset to origin"), self._error, hc.BAD
    if state == ASKING:
      return tr("Asking origin..."), tr("Finding origin's commit for this branch"), hc.IDLE
    if state == BUSY:
      return tr("Another repair is running"), tr("Try again when it's done"), hc.WORK
    if state == PREVIEW_FAILED:
      return tr("Couldn't reach origin"), tr((self._job or {}).get("error") or "unknown error"), hc.BAD
    if state == RESETTING:
      job = self._job or {}
      step = job.get("step", "") if job.get("action") == sr.RESET else ""
      return tr("Resetting..."), tr("{}. Keep the comma on.").format(tr(step or "Starting")), hc.WORK
    if state == FAILED:
      error, backup = tr((self._job or {}).get("error") or "unknown error"), result.get("backup", "")
      return tr("The reset failed"), tr("{}. Your work is on {}").format(error, backup) if backup else error, hc.BAD
    if state == REBOOTING:
      return tr("Rebooting..."), tr("Reset to origin/{} at {}").format(branch, target), hc.GOOD
    behind = result.get("behind", 0)
    sub = f"{result.get('url', '')}" + (plural(behind, ", {} new commit", ", {} new commits") if behind else "")
    return tr("Match origin/{} at {}, then reboot?").format(branch, target), sub, hc.IDLE

  def _draw_lists(self, rect: rl.Rectangle, result: dict) -> None:
    col_w = (rect.width - GAP) / 2
    for i, (title, lines, tone) in enumerate(((tr("Removed"), removed_lines(result), hc.BAD),
                                              (tr("Kept"), [tr(k) for k in KEPT], hc.GOOD))):
      r = rl.Rectangle(rect.x + i * (col_w + GAP), rect.y, col_w, rect.height)
      sc.card(r, tint(TONES[tone], 18))
      x, y, w = r.x + 36, r.y + 32, r.width - 72
      sc.text(title, x, y, LIST_TITLE_SIZE, TONES[tone], FontWeight.BOLD)
      y += LIST_TITLE_SIZE * FONT_SCALE + 14
      font = gui_app.font(FontWeight.MEDIUM)
      for line in lines:
        if y + LIST_SIZE * FONT_SCALE > r.y + r.height - 20:
          break
        sc.text(fit(font, line, LIST_SIZE, w), x, y, LIST_SIZE, rl.WHITE)
        y += LIST_SIZE * FONT_SCALE + 14

  def _draw_buttons(self, rect: rl.Rectangle, state: str) -> None:
    if state == READY and not self._error:
      cancel = rl.Rectangle(rect.x, rect.y, CANCEL_W, rect.height)
      sc.button(cancel, tr("Cancel"), True, self._down(cancel), "plain", 46)
      self._targets.append((cancel, CANCEL))
      hold = rl.Rectangle(cancel.x + CANCEL_W + GAP, rect.y, rect.width - CANCEL_W - GAP, rect.height)
      self._draw_hold(hold)
      self._targets.append((hold, HOLD))
    elif state in (PREVIEW_FAILED, BUSY) or self._error:
      close = rl.Rectangle(rect.x, rect.y, CANCEL_W, rect.height)
      sc.button(close, tr("Close"), True, self._down(close), "plain", 46)
      self._targets.append((close, CANCEL))
      if state == PREVIEW_FAILED or (self._error and not self._resetting):
        retry = rl.Rectangle(close.x + CANCEL_W + GAP, rect.y, rect.width - CANCEL_W - GAP, rect.height)
        sc.button(retry, tr("Try Again"), True, self._down(retry), "primary", 46)
        self._targets.append((retry, RETRY))
    elif state == FAILED:
      close = rl.Rectangle(rect.x, rect.y, CANCEL_W, rect.height)
      sc.button(close, tr("Close"), True, self._down(close), "plain", 46)
      self._targets.append((close, CANCEL))

  def _draw_hold(self, rect: rl.Rectangle) -> None:
    enabled = ui_state.is_offroad()
    r = sc.roundness(rect, 30)
    rl.draw_rectangle_rounded(rect, r, 12, rl.Color(58, 23, 23, 255) if enabled else tint(rl.WHITE, 8))
    if self._hold_since is not None:
      fraction = min(1.0, (time.monotonic() - self._hold_since) / HOLD_S)
      rl.begin_scissor_mode(int(rect.x), int(rect.y), int(rect.width * fraction), int(rect.height))
      rl.draw_rectangle_rounded(rect, r, 12, sc.DANGER)
      rl.end_scissor_mode()
    font = gui_app.font(FontWeight.BOLD)
    label = tr("Hold to Reset") if enabled else tr("Park to reset")
    size = measure_text_cached(font, label, 46)
    sc.text(label, rect.x + (rect.width - size.x) / 2, rect.y + (rect.height - size.y) / 2, 46,
            rl.WHITE if enabled else sc.DIM, FontWeight.BOLD)
