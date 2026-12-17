"""Full-screen Software > History on the comma 3X: the branch's commits, newest first, grouped by day, with the running
commit, the commit History returns to, merges and the submodules each moves. A tap on a commit opens what checking it
out changes (HistoryPlanDialog), and Check out there starts the job, which restarts the comma. Check origin fetches the
branch; Return to latest goes back onto it. The job's phase shows on the status card.

The list and the plan are read on worker threads (lib/history_reader.py). The jobs are
bluepilot/system/software_history.py's, the same ones the Companion app starts.
"""
import raylib_nb as rl

from openpilot.bluepilot.system import software_history as sh
from openpilot.selfdrive.ui.bp.lib import history_reader as hr
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.lib.updater_draw import TONES, draw_badge
from openpilot.selfdrive.ui.bp.widgets.fullscreen_page import FullscreenPage, HEADER_PAD
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.scroll_panel import GuiScrollPanel
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text

CARD = rl.Color(21, 21, 21, 255)
CARD_DOWN = rl.Color(40, 40, 40, 255)
DIM = rl.Color(150, 150, 150, 255)
MUTED = rl.Color(200, 200, 200, 255)
BUTTON = rl.Color(255, 255, 255, 18)
BUTTON_DOWN = rl.Color(255, 255, 255, 40)
BUTTON_LINE = rl.Color(255, 255, 255, 40)
PAD = 36
GAP = 24
STATUS_H = 150
ROW_H = 132
DAY_H = 72
MORE_H = 110
BUTTON_H = 92
TITLE_SIZE = 42
DETAIL_SIZE = 34
DAY_SIZE = 36
BADGE_SIZE, BADGE_H = 30, 50
TONE = {"good": hc.GOOD, "work": hc.WORK, "bad": hc.BAD, "info": hc.INFO, "": hc.IDLE}
REFRESH, RETURN, MORE, OPEN = "refresh", "return", "more", "open"


def _text(text: str, x: float, y: float, size: int, color: rl.Color, weight: FontWeight = FontWeight.MEDIUM) -> None:
  rl.draw_text_ex(gui_app.font(weight), text, rl.Vector2(x, y), size, 0, color)


def _roundness(rect: rl.Rectangle, radius: float) -> float:
  return min(1.0, 2 * radius / max(min(rect.width, rect.height), 1))


def items(commits: list[dict]) -> list[tuple[str, object]]:
  """("day", label) before each day's first commit, then ("commit", commit)."""
  out: list[tuple[str, object]] = []
  last = ""
  for c in commits:
    d = hr.day(c["date"])
    if d != last:
      out.append(("day", d))
      last = d
    out.append(("commit", c))
  return out


class _Page(FullscreenPage):
  """What both pages share: pressable buttons drawn this frame and a tap's target."""

  def __init__(self, title: str):
    super().__init__(title)
    self._targets: list[tuple[rl.Rectangle, str, object]] = []

  def _down(self, rect: rl.Rectangle) -> bool:
    pos = gui_app.last_mouse_event.pos
    return self.is_pressed and rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), rect)

  def _button(self, rect: rl.Rectangle, label: str, enabled: bool, name: str, arg: object = None, red: bool = False) -> None:
    fill = BUTTON_DOWN if enabled and self._down(rect) else (BUTTON if enabled else tint(rl.WHITE, 8))
    if red and enabled:
      fill = tint(TONES[hc.BAD], 120 if self._down(rect) else 80)
    rl.draw_rectangle_rounded(rect, _roundness(rect, 22), 12, fill)
    rl.draw_rectangle_rounded_lines_ex(rect, _roundness(rect, 22), 12, 2, BUTTON_LINE)
    font = gui_app.font(FontWeight.SEMI_BOLD)
    label = fit(font, label, 38, rect.width - 24)
    size = measure_text_cached(font, label, 38)
    _text(label, rect.x + (rect.width - size.x) / 2, rect.y + (rect.height - size.y) / 2, 38, rl.WHITE if enabled else DIM,
          FontWeight.SEMI_BOLD)
    if enabled:
      self._targets.append((rect, name, arg))

  def _press(self, name: str, arg: object) -> None:
    pass

  def _scroll_ok(self) -> bool:
    return True

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    if not self._scroll_ok():
      return
    for rect, name, arg in reversed(self._targets):
      if rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), rect):
        self._press(name, arg)
        return


class HistoryDialog(_Page):
  def __init__(self, reader: hr.HistoryReader | None = None):
    super().__init__(tr("History"))
    self._reader = reader or hr.HistoryReader()
    self._scroll = GuiScrollPanel()
    self._message = ""

  def show_event(self):
    super().show_event()
    self._message = ""
    self._reader.force()

  def _update_state(self):
    super()._update_state()
    if self.is_visible:
      self._reader.poll()

  def _scroll_ok(self) -> bool:
    return self._scroll.is_touch_valid()

  def _press(self, name: str, arg: object) -> None:
    if name == REFRESH:
      self._message = hr.start(sh.REFRESH)
      self._reader.force()
    elif name == RETURN:
      gui_app.push_widget(HistoryPlanDialog(sh.RETURN, self._reader))
    elif name == MORE:
      self._reader.more()
    elif name == OPEN and isinstance(arg, dict):
      gui_app.push_widget(HistoryPlanDialog(arg["commit"], self._reader))

  def _render_header_detail(self, rect: rl.Rectangle) -> None:
    data = self._reader.data
    if not data or not data["branch"]:
      return
    label = data["branch"]
    font = gui_app.font(FontWeight.MEDIUM)
    label = fit(font, label, 40, rect.width / 3)
    size = measure_text_cached(font, label, 40)
    _text(label, rect.x + rect.width - HEADER_PAD - size.x, rect.y + (rect.height - size.y) / 2, 40, DIM)

  def _render_body(self, rect: rl.Rectangle) -> None:
    self._targets = []
    data = self._reader.data
    status = rl.Rectangle(rect.x, rect.y, rect.width, STATUS_H)
    self._draw_status(status, data)
    body = rl.Rectangle(rect.x, rect.y + STATUS_H + GAP, rect.width, rect.height - STATUS_H - GAP)
    if data is None or not self._reader.commits:
      rl.draw_rectangle_rounded(body, _roundness(body, 28), 12, CARD)
      text = self._reader.error or (tr("Reading the history...") if data is None else tr("No commits to show."))
      _text(fit(gui_app.font(FontWeight.MEDIUM), text, TITLE_SIZE, body.width - 2 * PAD), body.x + PAD, body.y + PAD,
            TITLE_SIZE, DIM)
      return
    rows = items(self._reader.commits)
    more = len(self._reader.commits) < data["total"]
    content_h = sum(DAY_H if kind == "day" else ROW_H + 8 for kind, _ in rows) + (MORE_H + GAP if more else 0)
    offset = self._scroll.update(body, rl.Rectangle(body.x, body.y, body.width, content_h))
    can_open = data["actions"]["checkout"] is None
    rl.begin_scissor_mode(int(body.x), int(body.y), int(body.width), int(body.height))
    y = body.y + offset
    for kind, value in rows:
      h = DAY_H if kind == "day" else ROW_H
      if y + h >= body.y and y <= body.y + body.height:
        if kind == "day":
          _text(str(value), body.x + 8, y + (DAY_H - DAY_SIZE) / 2, DAY_SIZE, DIM, FontWeight.SEMI_BOLD)
        else:
          self._draw_commit(rl.Rectangle(body.x, y, body.width, ROW_H), value, can_open)  # ty: ignore[invalid-argument-type]
      y += h if kind == "day" else h + 8
    if more:
      button = rl.Rectangle(body.x + (body.width - 520) / 2, y + GAP / 2, 520, MORE_H - GAP)
      self._button(button, tr("Show older commits"), True, MORE)
    rl.end_scissor_mode()

  def _draw_status(self, rect: rl.Rectangle, data: dict | None) -> None:
    rl.draw_rectangle_rounded(rect, _roundness(rect, 28), 12, CARD)
    actions = (data or {}).get("actions") or {}
    right = rect.x + rect.width - PAD
    buttons = []
    if data and (data.get("rollback") or data["running"]["detached"]):
      buttons.append((tr("Return to latest"), RETURN, actions.get("return") is None, 420))
    buttons.append((tr("Check origin"), REFRESH, data is not None and actions.get("refresh") is None
                    and not hr.running(data.get("job")), 320))
    for label, name, enabled, w in buttons:
      b = rl.Rectangle(right - w, rect.y + (rect.height - BUTTON_H) / 2, w, BUTTON_H)
      self._button(b, label, enabled, name)
      right = b.x - GAP
    text, tone = hr.status_line(data)
    job, job_tone = hr.job_line((data or {}).get("job"))
    if self._message:
      job, job_tone = self._message, "bad"
    elif not job:
      reasons = {r for r in actions.values() if r}
      if not ui_state.is_offroad() or sh.PARK_FIRST in reasons:
        job, job_tone = tr("Park to check out a commit."), ""
      elif actions.get("checkout"):
        job, job_tone = actions["checkout"], "bad"
    width = right - rect.x - PAD
    lines = [(text, tone, TITLE_SIZE, FontWeight.SEMI_BOLD)] + ([(job, job_tone, DETAIL_SIZE, FontWeight.MEDIUM)] if job else [])
    block = sum(size * 1.25 for _, _, size, _ in lines)
    y = rect.y + (rect.height - block) / 2
    for line, t, size, weight in lines:
      color = TONES[TONE[t]] if t else (rl.WHITE if size == TITLE_SIZE else MUTED)
      _text(fit(gui_app.font(weight), line, size, width), rect.x + PAD, y, size, color, weight)
      y += size * 1.25

  def _draw_commit(self, rect: rl.Rectangle, commit: dict, can_open: bool) -> None:
    enabled = can_open and not commit.get("running")
    rl.draw_rectangle_rounded(rect, _roundness(rect, 24), 12, CARD_DOWN if enabled and self._down(rect) else CARD)
    if commit.get("running"):
      rl.draw_rectangle_rounded_lines_ex(rect, _roundness(rect, 24), 12, 3, tint(TONES[hc.GOOD], 140))
    elif commit.get("previous"):
      rl.draw_rectangle_rounded_lines_ex(rect, _roundness(rect, 24), 12, 3, tint(TONES[hc.INFO], 140))
    bold, medium = gui_app.font(FontWeight.SEMI_BOLD), gui_app.font(FontWeight.MEDIUM)
    x, right = rect.x + PAD, rect.x + rect.width - PAD
    # badges, right to left
    for label, tone in reversed(hr.marks(commit)):
      w = measure_text_cached(bold, label, BADGE_SIZE).x + BADGE_SIZE
      if right - w < rect.x + rect.width / 2:
        break
      draw_badge(label, TONE[tone], rl.Rectangle(right - w, rect.y + (rect.height - BADGE_H) / 2, w, BADGE_H), BADGE_SIZE)
      right -= w + 12
    y = rect.y + (rect.height - TITLE_SIZE * 1.2 - DETAIL_SIZE * 1.2) / 2
    lines = wrap_text(bold, commit["subject"], TITLE_SIZE, int(right - x - GAP))
    subject = lines[0] + ("..." if len(lines) > 1 else "") if lines else ""
    _text(fit(bold, subject, TITLE_SIZE, right - x - GAP), x, y, TITLE_SIZE, rl.WHITE if enabled or commit.get("running")
          else MUTED, FontWeight.SEMI_BOLD)
    detail = f"{hr.short(commit['commit'])}   {hr.when(commit['date'], '%H:%M')}"
    _text(fit(medium, detail, DETAIL_SIZE, right - x), x, y + TITLE_SIZE * 1.2, DETAIL_SIZE, DIM)
    if enabled:
      self._targets.append((rect, OPEN, commit))


class HistoryPlanDialog(_Page):
  """What a checkout of one commit (or Return to latest) changes, and the button that starts it."""

  def __init__(self, target: str, reader: hr.HistoryReader | None = None, plan: hr.PlanReader | None = None):
    super().__init__(tr("Return to latest") if target == sh.RETURN else tr("Check out {}").format(hr.short(target)))
    self._target = target
    self._list = reader
    self._plan = plan or hr.PlanReader(target)
    self._message = ""
    self._started = False

  def _press(self, name: str, arg: object) -> None:
    if name == "cancel":
      gui_app.pop_widget()
    elif name == "go" and ui_state.is_offroad() and not self._started:
      action = sh.RETURN if self._target == sh.RETURN else sh.CHECKOUT
      self._message = hr.start(action, "" if action == sh.RETURN else self._target)
      if not self._message:
        self._started = True
        if self._list is not None:
          self._list.force()
        gui_app.pop_widget()  # back to the list, which shows the job until the comma restarts

  def _render_body(self, rect: rl.Rectangle) -> None:
    self._targets = []
    footer = rl.Rectangle(rect.x, rect.y + rect.height - BUTTON_H - 2 * GAP, rect.width, BUTTON_H + 2 * GAP)
    card = rl.Rectangle(rect.x, rect.y, rect.width, rect.height - footer.height - GAP)
    rl.draw_rectangle_rounded(card, _roundness(card, 28), 12, CARD)
    medium, bold = gui_app.font(FontWeight.MEDIUM), gui_app.font(FontWeight.SEMI_BOLD)
    plan = self._plan.plan
    if not self._plan.done:
      lines = [(tr("Checking what changes..."), "")]
    elif plan is None:
      lines = [(self._plan.error or tr("This can't be checked out."), "bad")]
    else:
      lines = hr.plan_lines(plan)
    y = card.y + PAD
    width = int(card.width - 2 * PAD)
    for i, (text, tone) in enumerate(lines):
      size = TITLE_SIZE if i == 0 else DETAIL_SIZE
      font = bold if i == 0 else medium
      color = TONES[TONE[tone]] if tone else (rl.WHITE if i == 0 else MUTED)
      for line in wrap_text(font, text, size, width)[:3 if i == 0 else 2]:
        if y + size * 1.25 > card.y + card.height - PAD / 2:
          break
        _text(line, card.x + PAD, y, size, color, FontWeight.SEMI_BOLD if i == 0 else FontWeight.MEDIUM)
        y += size * 1.25
      y += 10
    if self._message:
      _text(fit(medium, self._message, DETAIL_SIZE, footer.width - 2 * 420 - 4 * GAP), footer.x + PAD,
            footer.y + (footer.height - DETAIL_SIZE) / 2, DETAIL_SIZE, TONES[hc.BAD])
    go = rl.Rectangle(footer.x + footer.width - 520, footer.y + GAP, 520, BUTTON_H)
    cancel = rl.Rectangle(go.x - GAP - 300, footer.y + GAP, 300, BUTTON_H)
    self._button(cancel, tr("Cancel"), True, "cancel")
    label = tr("Return and restart") if self._target == sh.RETURN else tr("Check out and restart")
    self._button(go, label, plan is not None and ui_state.is_offroad() and not self._started, "go", red=True)
