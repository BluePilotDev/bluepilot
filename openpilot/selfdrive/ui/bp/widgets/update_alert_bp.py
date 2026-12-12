"""
BluePilot's update view on the comma 3X home, in place of upstream's UpdateAlert (one block of release notes over a
Close and a Reboot and Update button). It fills the home's content area with two panels:

- left, the update: the version it brings, the branch and build date, installed against new (version and commit),
  how many commits, whether it flashes AGNOS, and Reboot and Update / Later;
- right, its notes in tabs: BluePilot (the new build's BP_CHANGES.json entries since the installed version, then its
  commits), SP (sunnypilot's release notes, the ones upstream's update view shows, and any newer releases the update
  skips over, from its CHANGELOG.md) and, when the build has openpilot release notes, OP (from its RELEASES.md).

The notes come from updated's finalized copy of the new build (lib/update_notes.py), read on a thread once per update,
never per frame. Reboot and Update does what upstream's does: reboot, and the manager swaps in the new build. When the
update flashes AGNOS and the GitHub SSH key's backup is missing or out of date, it offers the backup first.
"""
import threading
from collections.abc import Callable

import raylib_nb as rl

from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware import HARDWARE
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.bp.lib import github_key_jobs as kj
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import update_notes as un
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit, tint
from openpilot.selfdrive.ui.bp.lib.updater_draw import draw_badge
from openpilot.selfdrive.ui.bp.lib.updater_reader import os_version
from openpilot.selfdrive.ui.bp.widgets.fullscreen_page import FullscreenPage
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.widgets.offroad_alerts import UpdateAlert
from openpilot.system.ui.lib.application import gui_app, FontWeight, FONT_SCALE, MouseEvent, MousePos
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.scroll_panel import DRAG_THRESHOLD, GuiScrollPanel
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget
from bluepilot.ui.lib.colors import BPColors

# the Software card's look (bluepilot/ui/widgets/software_card.py). Text is 40 or larger: the 3X's 5" screen.
CARD_BG = rl.Color(38, 38, 38, 255)
CARD_BORDER = rl.Color(255, 255, 255, 26)
TILE_BG = rl.Color(255, 255, 255, 13)
TILE_BORDER = rl.Color(255, 255, 255, 40)
DIVIDER = rl.Color(255, 255, 255, 22)
DIM = rl.Color(150, 150, 150, 255)
TEXT = BPColors.CHANGES_TEXT
GOOD = BPColors.CHANGES_GREEN
AMBER = rl.Color(255, 176, 32, 255)
TONES = {
  un.NEW: BPColors.CHANGES_GREEN,
  un.FIX: BPColors.CHANGES_BLUE,
  un.REMOVED: BPColors.CHANGES_ORANGE,
  un.ISSUE: BPColors.CHANGES_RED,
  un.INFO: rl.Color(170, 170, 170, 255),
}
SOURCE_COLORS = {"BluePilot": BPColors.ACCENT, "sunnypilot": rl.Color(255, 159, 67, 255), "openpilot": rl.Color(80, 211, 50, 255)}
TAG_COLORS = {"C3X": BPColors.BADGE_C3X, "C4": BPColors.BADGE_C4}

GAP = 25                 # between the two panels, as the home's columns
HERO_W = 660
PAD = 36
RADIUS = 48

READY_BADGE_SIZE, READY_BADGE_H = 38, 56
TITLE_SIZE = 76
SUB_SIZE = 44
LABEL_SIZE = 40
VALUE_SIZE = 44
ROW_H = 60
NOTE_SIZE = 40
BUTTON_H = 104
LATER_H = 88
BUTTON_SIZE = 48
BUTTON_GAP = 18

TAB_H = 100
TAB_SIZE = 44
TAB_INSET = 8
EXPAND_GAP = 16

RELEASE_SIZE = 54
CHIP_SIZE = 34
CHIP_H = 50
CHIP_PAD = 18
SECTION_SIZE = 42
ITEM_SIZE = 42
META_SIZE = 34
ITEM_GAP = 14
DOT_R = 7
INDENT = 44
SHA_SIZE = 38
COMMIT_SIZE = 40
COMMIT_H = 62

BLUEPILOT, SP, OP = 0, 1, 2
TAB_LABELS = {BLUEPILOT: "BluePilot", SP: "SP", OP: "OP"}


def fit_size(font, text: str, size: int, smallest: int, width: float) -> int:
  """The largest font size from `size` down to `smallest` that fits `text` in `width` (`smallest` if none does)."""
  while size > smallest and measure_text_cached(font, text, size).x > width:
    size -= 2
  return size


def _card(rect: rl.Rectangle) -> None:
  roundness = min(1.0, RADIUS / max(min(rect.width, rect.height), 1))
  rl.draw_rectangle_rounded(rect, roundness, 10, CARD_BG)
  rl.draw_rectangle_rounded_lines_ex(rect, roundness, 10, 1, CARD_BORDER)


class _Button(Widget):
  def __init__(self, text: str, primary: bool):
    super().__init__()
    self._text = text
    self._primary = primary

  def _render(self, rect: rl.Rectangle):
    pressed = self.is_pressed
    if self._primary:
      rl.draw_rectangle_rounded(rect, 0.4, 12, BPColors.darker(BPColors.ACCENT) if pressed else BPColors.ACCENT)
    else:
      rl.draw_rectangle_rounded(rect, 0.4, 12, tint(rl.WHITE, 40) if pressed else TILE_BG)
      rl.draw_rectangle_rounded_lines_ex(rect, 0.4, 12, 2, TILE_BORDER)
    font = gui_app.font(FontWeight.BOLD)
    size = measure_text_cached(font, self._text, BUTTON_SIZE)
    rl.draw_text_ex(font, self._text, rl.Vector2(rect.x + (rect.width - size.x) / 2, rect.y + (rect.height - size.y) / 2),
                    BUTTON_SIZE, 0, rl.WHITE)


class UpdateAlertBP(UpdateAlert):
  def __init__(self):
    super().__init__()
    self.new_root = un.FINALIZED
    self.cur_root = BASEDIR
    self.agnos_running: str | None = None    # None: the device's (the frame tests set one)
    self._install_btn = self._child(_Button("Reboot and Update", primary=True))
    self._install_btn.set_click_callback(self._install_update)
    self._later_btn = self._child(_Button("Later", primary=False))

    self._new_description = ""
    self._cur_description = ""
    self._loaded_for: str | None = None      # the new description the notes were read for
    self._notes: un.UpdateNotes | None = None
    self._loading = False
    self._lock = threading.Lock()

    self._changes = self._child(_ChangesPane(self._get_notes, on_expand=self._open_changes))

  # -- state ---------------------------------------------------------------------------------------------------------

  def _install_update(self) -> None:
    def reboot():
      if ui_state.is_offroad() and self.params.get_bool("UpdateAvailable"):
        HARDWARE.reboot()
    if ui_state.is_offroad() and self.params.get_bool("UpdateAvailable"):
      kj.install_update(reboot, None)  # asks only to back up the GitHub key before an AGNOS flash

  def set_dismiss_callback(self, callback):
    super().set_dismiss_callback(callback)
    self._later_btn.set_click_callback(callback)

  def show_event(self):
    super().show_event()
    notes = self._notes
    self._changes.select_tab(BLUEPILOT if notes is None or notes.has_bp or not notes.sp else SP)
    self._changes.scroll.set_offset(0)

  def refresh(self) -> bool:
    """The home's refresh (every 10 s and on show): whether an update is ready; a new one starts reading its notes."""
    update_available = self.params.get_bool("UpdateAvailable")
    if not update_available:
      return False
    self._new_description = self.params.get("UpdaterNewDescription") or ""
    self._cur_description = self.params.get("UpdaterCurrentDescription") or ""
    if self._loaded_for != self._new_description and not self._loading:
      self._start_load(self._new_description)
    return True

  def _start_load(self, key: str) -> None:
    self._loading = True
    cur_commit = self.params.get("GitCommit") or hc.version_parts(self._cur_description)[2]
    stock = self._stock_notes()

    def run():
      try:
        notes = un.load(self.new_root, self.cur_root, cur_commit, self._agnos_running(), stock)
      except Exception:
        cloudlog.exception("update view: reading the new build's notes")
        notes = un.UpdateNotes(sp=un.stock_release(stock), errors=("unreadable",))
      with self._lock:
        self._notes, self._loaded_for, self._loading = notes, key, False

    threading.Thread(target=run, name="bp-update-notes", daemon=True).start()

  def load_now(self) -> None:
    """Reads the notes on this thread (the frame tests)."""
    self.refresh()
    cur_commit = self.params.get("GitCommit") or ""
    self._notes = un.load(self.new_root, self.cur_root, cur_commit, self._agnos_running(), self._stock_notes())
    self._loaded_for, self._loading = self._new_description, False

  def _stock_notes(self) -> str:
    """updated's UpdaterNewReleaseNotes: the notes upstream's update view and Software panel show."""
    raw = self.params.get("UpdaterNewReleaseNotes") or b""
    return raw.decode("utf-8", "replace") if isinstance(raw, bytes) else str(raw)

  def _agnos_running(self) -> str:
    return os_version() if self.agnos_running is None else self.agnos_running

  def get_content_height(self) -> float:
    return self._changes.content_height

  def _render_content(self, content_rect: rl.Rectangle):
    pass  # upstream's single column; _render draws both panels

  def _get_notes(self) -> un.UpdateNotes | None:
    return self._notes

  def _open_changes(self) -> None:
    if not ui_state.is_onroad():
      gui_app.push_widget(UpdateChangesPage(self._get_notes, self._changes.tab))

  # -- drawing -------------------------------------------------------------------------------------------------------

  def _render(self, rect: rl.Rectangle):
    hero = rl.Rectangle(rect.x, rect.y, HERO_W, rect.height)
    notes = rl.Rectangle(rect.x + HERO_W + GAP, rect.y, rect.width - HERO_W - GAP, rect.height)
    self._draw_hero(hero)
    self._changes.render(notes)

  def _hero_facts(self) -> tuple[str, str, list[tuple[str, str, rl.Color]]]:
    """The title, its subtitle, and the label, value and color of each fact."""
    n = self._notes
    # the descriptions' first part is sunnypilot's version, not BluePilot's: BluePilot's comes from each build's BPVERSION
    _, branch, new_sha, new_date = hc.version_parts(self._new_description)
    _, _, cur_sha, _ = hc.version_parts(self._cur_description)
    bp_to = n.bp_to if n else ""
    bp_from = (n.bp_from if n else "") or hc.bp_version()
    title = f"BluePilot {bp_to}" if bp_to else "BluePilot update"
    sub = "  /  ".join(p for p in (branch, new_date) if p)
    facts = [
      ("Installed", "  ".join(p for p in (bp_from, cur_sha) if p) or "-", TEXT),
      ("New", "  ".join(p for p in (bp_to, new_sha) if p) or "-", GOOD),
    ]
    if n is not None and n.commits_total:
      facts.append(("Commits", f"{n.commits_total} new", TEXT))
    if n is not None and n.agnos_to:
      facts.append(("AGNOS", f"{n.agnos_from} to {n.agnos_to}", AMBER))
    elif n is not None and n.agnos_from:
      facts.append(("AGNOS", n.agnos_from, TEXT))
    return title, sub, facts

  def _draw_hero(self, rect: rl.Rectangle) -> None:
    _card(rect)
    bold, semi, medium = gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.SEMI_BOLD), gui_app.font(FontWeight.MEDIUM)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    title, sub, facts = self._hero_facts()

    draw_badge("Update ready", hc.INFO, rl.Rectangle(x, y, w, READY_BADGE_H), READY_BADGE_SIZE)
    y += READY_BADGE_H + 10
    size = fit_size(bold, title, TITLE_SIZE, 56, w)
    rl.draw_text_ex(bold, fit(bold, title, size, w), rl.Vector2(x, y + (TITLE_SIZE - size) * 0.8), size, 0, rl.WHITE)
    y += TITLE_SIZE * 1.05
    if sub:
      size = fit_size(medium, sub, SUB_SIZE, 36, w)
      rl.draw_text_ex(medium, fit(medium, sub, size, w), rl.Vector2(x, y + (SUB_SIZE - size) / 2), size, 0, DIM)
      y += SUB_SIZE + 10
    y += 22
    rl.draw_line_ex(rl.Vector2(x, y), rl.Vector2(x + w, y), 2, DIVIDER)
    y += 14

    label_w = max(measure_text_cached(medium, label, LABEL_SIZE).x for label, _, _ in facts) + 30
    for label, value, color in facts:
      ty = y + (ROW_H - VALUE_SIZE) / 2
      rl.draw_text_ex(medium, label, rl.Vector2(x, ty + (VALUE_SIZE - LABEL_SIZE) / 2), LABEL_SIZE, 0, DIM)
      value = fit(semi, value, VALUE_SIZE, w - label_w)
      rl.draw_text_ex(semi, value, rl.Vector2(x + label_w, ty), VALUE_SIZE, 0, color)
      y += ROW_H

    # the buttons at the foot, and over them what an AGNOS flash means
    later = rl.Rectangle(x, rect.y + rect.height - PAD - LATER_H, w, LATER_H)
    install = rl.Rectangle(x, later.y - BUTTON_GAP - BUTTON_H, w, BUTTON_H)
    n = self._notes
    if n is not None and n.agnos_to:
      lines = wrap_text(medium, f"Flashes AGNOS {n.agnos_to}: the reboot takes several minutes longer. Keep it "
                        + "powered.", NOTE_SIZE, int(w))
      line_h = NOTE_SIZE * FONT_SCALE
      ny = install.y - 24 - len(lines) * line_h
      if ny > y + 8:
        for i, line in enumerate(lines):
          rl.draw_text_ex(medium, line, rl.Vector2(x, ny + i * line_h), NOTE_SIZE, 0, AMBER)
    self._install_btn.render(install)
    self._later_btn.render(later)


class UpdateChangesPage(FullscreenPage):
  def __init__(self, get_notes: Callable[[], un.UpdateNotes | None], tab: int = BLUEPILOT, *,
               title: str | None = None, show_tabs: bool = True, on_close: Callable[[], None] | None = None):
    super().__init__(title or tr("Update Changes"), on_close)
    self._changes = self._child(_ChangesPane(get_notes, show_tabs=show_tabs))
    self._changes.select_tab(tab)

  def _render_body(self, rect: rl.Rectangle) -> None:
    self._changes.render(rect)


class _ChangesPane(Widget):
  def __init__(self, get_notes: Callable[[], un.UpdateNotes | None], on_expand: Callable[[], None] | None = None, *,
               show_tabs: bool = True):
    super().__init__()
    self._get_notes = get_notes
    self._on_expand = on_expand
    self._show_tabs = show_tabs
    self._notes: un.UpdateNotes | None = None
    self.tab = BLUEPILOT
    self.scroll = GuiScrollPanel()
    self._tab_rects: list[tuple[int, rl.Rectangle]] = []
    self._body = rl.Rectangle(0, 0, 0, 0)
    self._expand = rl.Rectangle(0, 0, 0, 0)
    self._rows: list[tuple[float, float, str, object]] = []
    self._rows_key: tuple | None = None
    self.content_height = 0.0
    self._press: MousePos | None = None
    self._can_expand = False

  def select_tab(self, tab: int) -> None:
    if tab != self.tab:
      self.tab = tab
      self.scroll.set_offset(0)

  def tabs(self) -> list[int]:
    if not self._show_tabs:
      return [BLUEPILOT]
    n = self._notes
    return [BLUEPILOT, SP] + ([OP] if n is not None and n.op else [])

  def _releases(self, tab: int) -> tuple[un.Release, ...]:
    n = self._notes
    if n is None:
      return ()
    return {BLUEPILOT: n.bp, SP: n.sp, OP: n.op}.get(tab, ())

  def _update_state(self) -> None:
    self._notes = self._get_notes()
    if self.tab not in self.tabs():
      self.select_tab(BLUEPILOT)

  @staticmethod
  def _hit(pos: MousePos, rect: rl.Rectangle) -> bool:
    return rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), rect)

  def _handle_mouse_press(self, mouse_pos: MousePos) -> None:
    self._press = mouse_pos
    self._can_expand = self._hit(mouse_pos, self._expand) or (
      self._hit(mouse_pos, self._body) and self.scroll.is_touch_valid())

  def _handle_mouse_event(self, mouse_event: MouseEvent) -> None:
    if self._press is not None:
      pos = mouse_event.pos
      if max(abs(pos.x - self._press.x), abs(pos.y - self._press.y)) > DRAG_THRESHOLD:
        self._press = None

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    start, self._press = self._press, None
    if start is None:
      return
    for tab, rect in self._tab_rects:
      if self._hit(start, rect) and self._hit(mouse_pos, rect):
        self.select_tab(tab)
        return
    if self._on_expand is not None and self._can_expand:
      for rect in (self._expand, self._body):
        if self._hit(start, rect) and self._hit(mouse_pos, rect):
          self._on_expand()
          return

  def _draw_expand(self, rect: rl.Rectangle) -> None:
    pressed = self.is_pressed and self._hit(gui_app.last_mouse_event.pos, rect)
    rl.draw_rectangle_rounded(rect, 0.4, 12, tint(rl.WHITE, 40) if pressed else TILE_BG)
    cx, cy = rect.x + rect.width / 2, rect.y + rect.height / 2
    for dx, dy in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
      corner = rl.Vector2(cx + dx * 19, cy + dy * 19)
      rl.draw_line_ex(corner, rl.Vector2(cx + dx * 6, corner.y), 4, rl.WHITE)
      rl.draw_line_ex(corner, rl.Vector2(corner.x, cy + dy * 6), 4, rl.WHITE)

  def _render(self, rect: rl.Rectangle) -> None:
    _card(rect)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    if self._show_tabs:
      tabs = rl.Rectangle(x, y, w, TAB_H)
      if self._on_expand is not None:
        tabs.width -= TAB_H + EXPAND_GAP
        self._expand = rl.Rectangle(x + tabs.width + EXPAND_GAP, tabs.y, TAB_H, TAB_H)
        self._draw_expand(self._expand)
      self._draw_tabs(tabs)
      y += TAB_H + 20

    body = rl.Rectangle(x, y, w, rect.y + rect.height - y - 12)
    self._body = body
    n = self._notes
    if n is None:
      self._draw_centered(body, "Reading the new build's notes", DIM)
      return

    key = (id(n), self.tab, int(w))
    if key != self._rows_key:
      self._rows, self.content_height = self._layout_rows(n, self.tab, w)
      self._rows_key = key
    if not self._rows:
      if not n.bp_to:
        empty = "The new build's notes can't be read"
      else:
        empty = {BLUEPILOT: "No BluePilot notes in this build", SP: "No sunnypilot notes in this build"}.get(
          self.tab, "No openpilot notes in this build")
      self._draw_centered(body, empty, DIM)
      return

    offset = self.scroll.update(body, rl.Rectangle(0, 0, w, self.content_height))
    rl.begin_scissor_mode(int(body.x), int(body.y), int(body.width), int(body.height))
    top = body.y + offset
    for ry, rh, kind, payload in self._rows:
      y = top + ry
      if y + rh < body.y or y > body.y + body.height:
        continue
      self._draw_row(kind, payload, x, y, w, rh)
    rl.end_scissor_mode()

    # a fade at the foot while there is more below
    if self.content_height + offset > body.height + 4:
      fade = rl.Rectangle(body.x, body.y + body.height - 60, body.width, 60)
      rl.draw_rectangle_gradient_v(int(fade.x), int(fade.y), int(fade.width), int(fade.height), tint(CARD_BG, 0), CARD_BG)

  def _draw_tabs(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rounded(rect, 0.5, 12, TILE_BG)
    font = gui_app.font(FontWeight.SEMI_BOLD)
    tabs = self.tabs()
    n = self._notes
    counts, widths = [], []
    for tab in tabs:
      count = len([r for r in self._releases(tab) if not r.installed])
      if n is not None and tab == BLUEPILOT and not count:
        count = n.commits_total
      badge = max(56, measure_text_cached(font, str(count) if count < 100 else "99+", CHIP_SIZE).x + 28) + 14 if count else 0
      counts.append(count)
      widths.append(measure_text_cached(font, TAB_LABELS[tab], TAB_SIZE).x + badge + 60)
    inner = rect.width - 2 * TAB_INSET
    extra = max(0.0, (inner - sum(widths)) / len(tabs))
    widths = [wd + extra for wd in widths] if extra else [inner / len(tabs)] * len(tabs)
    self._tab_rects = []
    sx = rect.x + TAB_INSET
    for tab, count, seg_w in zip(tabs, counts, widths, strict=True):
      label = TAB_LABELS[tab]
      seg = rl.Rectangle(sx, rect.y + TAB_INSET, seg_w, rect.height - 2 * TAB_INSET)
      self._tab_rects.append((tab, rl.Rectangle(sx, rect.y, seg_w, rect.height)))
      sx += seg_w
      active = tab == self.tab
      if active:
        rl.draw_rectangle_rounded(seg, 0.5, 12, BPColors.ACCENT)
      badge_w = 0.0
      if count:
        badge_w = max(56, measure_text_cached(font, str(count) if count < 100 else "99+", CHIP_SIZE).x + 28) + 14
      text = fit(font, label, TAB_SIZE, seg.width - 40 - badge_w)
      size = measure_text_cached(font, text, TAB_SIZE)
      tx = seg.x + (seg.width - size.x - badge_w) / 2
      rl.draw_text_ex(font, text, rl.Vector2(tx, seg.y + (seg.height - size.y) / 2), TAB_SIZE, 0, rl.WHITE if active else DIM)
      if count:
        ct = str(count) if count < 100 else "99+"
        cw = max(56, measure_text_cached(font, ct, CHIP_SIZE).x + 28)
        b = rl.Rectangle(tx + size.x + 14, seg.y + (seg.height - 50) / 2, cw, 50)
        rl.draw_rectangle_rounded(b, 1.0, 12, tint(rl.WHITE, 60) if active else tint(GOOD, 50))
        cs = measure_text_cached(font, ct, CHIP_SIZE)
        rl.draw_text_ex(font, ct, rl.Vector2(b.x + (b.width - cs.x) / 2, b.y + (b.height - cs.y) / 2), CHIP_SIZE, 0,
                        rl.WHITE if active else GOOD)

  @staticmethod
  def _draw_centered(rect: rl.Rectangle, text: str, color: rl.Color) -> None:
    font = gui_app.font(FontWeight.MEDIUM)
    size = measure_text_cached(font, text, SUB_SIZE)
    rl.draw_text_ex(font, text, rl.Vector2(rect.x + (rect.width - size.x) / 2, rect.y + rect.height / 3), SUB_SIZE, 0, color)

  # rows: laid out once per notes, tab and width; drawn each frame with the scroll offset

  @staticmethod
  def _item_lines(item: un.Item, w: float) -> tuple[list[str], float, bool]:
    """The item's wrapped lines; the width its device tags take on the right of the first line; and whether its meta
    (PR and author) goes on a line of its own under the text, when the last line has no room for it on the right."""
    normal = gui_app.font(FontWeight.NORMAL)
    semi = gui_app.font(FontWeight.SEMI_BOLD)
    trailer = 0.0
    if item.tags:
      trailer = sum(measure_text_cached(semi, t, CHIP_SIZE - 4).x + 2 * 14 + 10 for t in item.tags) + 14
    text_w = w - INDENT * (1 + item.depth) - trailer
    lines = wrap_text(normal, item.text, ITEM_SIZE, int(max(text_w, 200)))
    meta_below = False
    if item.meta and lines:
      room = text_w - measure_text_cached(normal, lines[-1], ITEM_SIZE).x
      meta_below = room < measure_text_cached(normal, item.meta, META_SIZE).x + 32
    return lines, trailer, meta_below

  def _layout_rows(self, n: un.UpdateNotes, tab: int, w: float) -> tuple[list, float]:
    rows: list[tuple[float, float, str, object]] = []
    y = 0.0

    def add(kind: str, h: float, payload: object = None):
      nonlocal y
      rows.append((y, h, kind, payload))
      y += h

    releases = list(self._releases(tab))

    line_h = ITEM_SIZE * FONT_SCALE

    def add_releases(rels):
      for rel in rels:
        if rows:
          add("gap", 28)
        add("release", RELEASE_SIZE * FONT_SCALE + 26, rel)
        for sec in rel.sections:
          add("section", SECTION_SIZE * FONT_SCALE + 22, sec)
          for item in sec.items:
            lines, trailer, meta_below = self._item_lines(item, w)
            h = len(lines) * line_h + (META_SIZE * FONT_SCALE if meta_below else 0) + ITEM_GAP
            add("item", h, (item, lines, trailer, sec.tone, meta_below))
          add("gap", 12)

    def add_commits():
      if rows:
        add("gap", 28)
      add("commits", RELEASE_SIZE * FONT_SCALE + 26, n.commits_total)
      for c in n.commits:
        add("commit", COMMIT_H, c)
      if n.commits_total > len(n.commits):
        add("more", COMMIT_H, n.commits_total - len(n.commits))

    commits = tab == BLUEPILOT and bool(n.commits)
    same_version = bool(releases) and all(r.installed for r in releases)
    if commits and same_version:
      add_commits()
      add_releases(releases)
    else:
      add_releases(releases)
      if commits:
        add_commits()
    if rows:
      add("gap", 40)
    return rows, y

  def _chip(self, x: float, y: float, text: str, color: rl.Color, filled: bool = False, right: float = 1e9) -> float:
    """A rounded label at (x, y); its width, or 0 when it would pass `right` (then it isn't drawn)."""
    font = gui_app.font(FontWeight.SEMI_BOLD)
    size = measure_text_cached(font, text, CHIP_SIZE)
    r = rl.Rectangle(x, y, size.x + 2 * CHIP_PAD, CHIP_H)
    if r.x + r.width > right:
      return 0
    rl.draw_rectangle_rounded(r, 1.0, 12, color if filled else tint(color, 45))
    rl.draw_text_ex(font, text, rl.Vector2(r.x + CHIP_PAD, r.y + (CHIP_H - size.y) / 2), CHIP_SIZE, 0,
                    rl.BLACK if filled else color)
    return r.width

  def _draw_row(self, kind: str, payload, x: float, y: float, w: float, h: float) -> None:
    bold, semi = gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.SEMI_BOLD)
    normal, medium = gui_app.font(FontWeight.NORMAL), gui_app.font(FontWeight.MEDIUM)
    if kind == "release":
      rel: un.Release = payload
      color = SOURCE_COLORS.get(rel.source, BPColors.ACCENT)
      rl.draw_rectangle_rounded(rl.Rectangle(x, y + 6, 8, RELEASE_SIZE * FONT_SCALE - 6), 1.0, 6, color)
      title = f"{rel.source} {rel.version}".strip()
      size = measure_text_cached(bold, title, RELEASE_SIZE)
      rl.draw_text_ex(bold, title, rl.Vector2(x + 26, y), RELEASE_SIZE, 0, rl.WHITE)
      cx = x + 26 + size.x + 20
      cy = y + (RELEASE_SIZE * FONT_SCALE - CHIP_H) / 2
      right = x + w
      if rel.agnos and not rel.installed:
        cx += self._chip(cx, cy, f"AGNOS {rel.agnos}", BPColors.CHANGES_AGNOS, right=right) + 12
      if rel.date:
        dsize = measure_text_cached(medium, rel.date, CHIP_SIZE + 2)
        if cx + 10 < x + w - dsize.x:
          rl.draw_text_ex(medium, rel.date, rl.Vector2(x + w - dsize.x, y + (RELEASE_SIZE * FONT_SCALE - dsize.y) / 2),
                          CHIP_SIZE + 2, 0, DIM)
    elif kind == "commits":
      rl.draw_rectangle_rounded(rl.Rectangle(x, y + 6, 8, RELEASE_SIZE * FONT_SCALE - 6), 1.0, 6, DIM)
      size = measure_text_cached(bold, "Commits", RELEASE_SIZE)
      rl.draw_text_ex(bold, "Commits", rl.Vector2(x + 26, y), RELEASE_SIZE, 0, rl.WHITE)
      if any(not rel.installed for rel in self._releases(self.tab)):
        # On a release the tab counts releases, so the commit section needs its own count.
        self._chip(x + 26 + size.x + 20, y + (RELEASE_SIZE * FONT_SCALE - CHIP_H) / 2, f"{payload} in this update", DIM)
    elif kind == "section":
      sec: un.Section = payload
      color = TONES.get(sec.tone, DIM)
      rl.draw_text_ex(semi, fit(semi, sec.title, SECTION_SIZE, w - 26), rl.Vector2(x + 26, y + 8), SECTION_SIZE, 0, color)
    elif kind == "item":
      item, lines, _trailer, tone, meta_below = payload
      color = TONES.get(tone, DIM)
      line_h = ITEM_SIZE * FONT_SCALE
      ix = x + INDENT * (1 + item.depth)
      if item.depth:
        rl.draw_ring(rl.Vector2(ix - 20, y + line_h / 2), DOT_R - 3, DOT_R, 0, 360, 24, color)
      else:
        rl.draw_circle(int(ix - 20), int(y + line_h / 2), DOT_R, color)
      for i, line in enumerate(lines):
        rl.draw_text_ex(normal, line, rl.Vector2(ix, y + i * line_h), ITEM_SIZE, 0, TEXT)
      if item.meta:
        ms = measure_text_cached(normal, item.meta, META_SIZE)
        if meta_below:
          rl.draw_text_ex(normal, item.meta, rl.Vector2(ix, y + len(lines) * line_h), META_SIZE, 0, DIM)
        else:
          last = y + (len(lines) - 1) * line_h
          rl.draw_text_ex(normal, item.meta, rl.Vector2(x + w - ms.x, last + (line_h - ms.y) / 2), META_SIZE, 0, DIM)
      elif item.tags:
        tx = x + w
        for tag in reversed(item.tags):
          ts = measure_text_cached(semi, tag, CHIP_SIZE - 4)
          tw = ts.x + 28
          tx -= tw
          r = rl.Rectangle(tx, y + (line_h - 44) / 2, tw, 44)
          rl.draw_rectangle_rounded(r, 1.0, 10, TAG_COLORS.get(tag, DIM))
          rl.draw_text_ex(semi, tag, rl.Vector2(r.x + 14, r.y + (44 - ts.y) / 2), CHIP_SIZE - 4, 0, rl.BLACK)
          tx -= 10
    elif kind == "commit":
      c: un.Commit = payload
      sha = c.sha[:7]
      ss = measure_text_cached(semi, sha, SHA_SIZE)
      ty = y + (COMMIT_H - COMMIT_SIZE) / 2
      rl.draw_text_ex(semi, sha, rl.Vector2(x + 26, ty + (COMMIT_SIZE - SHA_SIZE) / 2), SHA_SIZE, 0, AMBER)
      sx = x + 26 + max(ss.x, 150) + 24
      rl.draw_text_ex(normal, fit(normal, c.subject, COMMIT_SIZE, x + w - sx), rl.Vector2(sx, ty), COMMIT_SIZE, 0, TEXT)
    elif kind == "more":
      rl.draw_text_ex(medium, f"and {payload} more", rl.Vector2(x + 26, y + (COMMIT_H - COMMIT_SIZE) / 2), COMMIT_SIZE, 0,
                      DIM)
