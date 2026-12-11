"""
BluePilot Drive Stats card, on the comma 3X offroad home: comma connect's all-time and this-week drives, distance and
hours as a compact two-row table, styled as the Driving Models card beside it. What it shows is
openpilot/selfdrive/ui/bp/lib/drive_stats.py; the stats come from comma's API every 30 s while offroad
and are read back from the ApiCache_DriveStats param.
"""

import requests
import threading
import time
import raylib_nb as rl

from openpilot.common.api import api_get
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.lib.api_helpers import get_token
from openpilot.selfdrive.ui.ui_state import ui_state, device
from openpilot.system.athena.registration import UNREGISTERED_DONGLE_ID
from openpilot.selfdrive.ui.bp.lib.driving_models_draw import fit
from openpilot.selfdrive.ui.bp.lib.drive_stats import drive_stats_view
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from bluepilot.ui.lib.colors import BPColors


# the Driving Models card's look (bluepilot/ui/widgets/model_info.py). Text is 40 or larger: the 3X's 5" screen.
CARD_BG = rl.Color(38, 38, 38, 255)
CARD_BORDER = rl.Color(255, 255, 255, 26)
TILE_BG = rl.Color(255, 255, 255, 13)
TILE_BORDER = rl.Color(255, 255, 255, 26)
DIM_COLOR = rl.Color(150, 150, 150, 255)
WEEK_COLOR = BPColors.ACCENT

PAD = 32
TITLE_SIZE = 56
TITLE_GAP = 16
HEAD_SIZE = 40
HEAD_H = 52
LABEL_SIZE = 42
VALUE_SIZE = 46
MIN_VALUE_SIZE = 40
ROW_H = 76
ROW_GAP = 12
TILE_PAD = 26
COL_GAP = 24
VALUE_GAP = 44  # at least this between two value columns
TITLE = "Drive Stats"


def column_layout(bold, medium, view, inner: float) -> tuple[int, list[float]]:
  """(the values' size, each column's width with its gap) for the three value columns in `inner`: the largest size
  from VALUE_SIZE down to MIN_VALUE_SIZE at which every column's widest text, header or value, fits."""
  def widths(size: int) -> list[float]:
    return [VALUE_GAP + max(measure_text_cached(medium, view.columns[c], HEAD_SIZE).x,
                            *(measure_text_cached(bold, row.values[c], size).x for row in view.rows)) for c in range(3)]
  size = VALUE_SIZE
  while size > MIN_VALUE_SIZE and sum(widths(size)) > inner:
    size -= 2
  return size, widths(size)


class DriveStatsWidget(Widget):
  PARAM_KEY = "ApiCache_DriveStats"
  UPDATE_INTERVAL = 30  # seconds

  def __init__(self):
    super().__init__()
    self._params = Params()
    self._session = requests.Session()
    self._stats = self._get_stats()
    self._metric = self._params.get_bool("IsMetric")
    self._view = drive_stats_view(self._stats, self._metric)
    self._last_read = 0.0

    self._running = True
    self._update_thread = threading.Thread(target=self._update_loop, daemon=True)
    self._update_thread.start()

  def __del__(self):
    self._running = False
    try:
      if self._update_thread and self._update_thread.is_alive():
        self._update_thread.join(timeout=1.0)
    except Exception:
      pass

  def _get_stats(self):
    stats = self._params.get(self.PARAM_KEY)
    if not stats:
      return {}
    try:
      return stats
    except Exception:
      cloudlog.exception(f"Failed to decode drive stats: {stats}")
      return {}

  def _fetch_drive_stats(self):
    try:
      dongle_id = self._params.get("DongleId")
      if not dongle_id or dongle_id == UNREGISTERED_DONGLE_ID:
        return
      identity_token = get_token(dongle_id)
      response = api_get(f"v1.1/devices/{dongle_id}/stats", access_token=identity_token, session=self._session)
      if response.status_code == 200:
        data = response.json()
        self._stats = data
        self._params.put(self.PARAM_KEY, data)
    except Exception as e:
      cloudlog.error(f"Failed to fetch drive stats: {e}")

  def _update_loop(self):
    while self._running:
      if not ui_state.started and device._awake:
        self._fetch_drive_stats()
      time.sleep(self.UPDATE_INTERVAL)

  @staticmethod
  def preferred_height() -> float:
    """The card's height with both rows: the home gives the rest of its column to the card below."""
    return PAD + TITLE_SIZE + TITLE_GAP + HEAD_H + 2 * ROW_H + ROW_GAP + PAD

  def _update_state(self):
    # the fetch thread writes self._stats; units and the view are refreshed once a second, not per frame
    now = time.monotonic()
    if now - self._last_read >= 1.0:
      self._last_read = now
      self._metric = self._params.get_bool("IsMetric")
      self._view = drive_stats_view(self._stats, self._metric)

  def _render(self, rect: rl.Rectangle):
    view = self._view
    rl.draw_rectangle_rounded(rect, min(1.0, 48 / max(min(rect.width, rect.height), 1)), 10, CARD_BG)
    rl.draw_rectangle_rounded_lines_ex(rect, min(1.0, 48 / max(min(rect.width, rect.height), 1)), 10, 1, CARD_BORDER)

    bold = gui_app.font(FontWeight.BOLD)
    semi = gui_app.font(FontWeight.SEMI_BOLD)
    medium = gui_app.font(FontWeight.MEDIUM)
    x, w = rect.x + PAD, rect.width - 2 * PAD
    y = rect.y + PAD
    rl.draw_text_ex(bold, TITLE, rl.Vector2(x, y), TITLE_SIZE, 0, rl.WHITE)
    y += TITLE_SIZE + TITLE_GAP

    # columns: the row label, then drives, distance and hours, each right-aligned to its column's edge and as wide as
    # its widest text, the spare room shared out; values take one size, the largest at which they all fit (six-digit
    # mileage included)
    label_w = max(measure_text_cached(semi, r.label, LABEL_SIZE).x for r in view.rows) + COL_GAP
    vs, widths = column_layout(bold, medium, view, w - 2 * TILE_PAD - label_w)
    cols = [w_ + (w - 2 * TILE_PAD - label_w - sum(widths)) / 3 for w_ in widths]  # each with its share of the spare
    rights = [x + TILE_PAD + label_w + sum(cols[:i + 1]) for i in range(3)]

    for name, right, col in zip(view.columns, rights, cols, strict=True):
      text = fit(medium, name, HEAD_SIZE, col)
      tw = measure_text_cached(medium, text, HEAD_SIZE).x
      rl.draw_text_ex(medium, text, rl.Vector2(right - tw, y + (HEAD_H - HEAD_SIZE) / 2 - 4), HEAD_SIZE, 0, DIM_COLOR)
    y += HEAD_H

    for i, row in enumerate(view.rows):
      tile = rl.Rectangle(x, y, w, ROW_H)
      rl.draw_rectangle_rounded(tile, 0.3, 10, TILE_BG)
      rl.draw_rectangle_rounded_lines_ex(tile, 0.3, 10, 2, TILE_BORDER)
      lh = measure_text_cached(semi, row.label, LABEL_SIZE).y
      rl.draw_text_ex(semi, row.label, rl.Vector2(x + TILE_PAD, y + (ROW_H - lh) / 2), LABEL_SIZE, 0,
                      rl.WHITE if i == 0 else DIM_COLOR)
      color = DIM_COLOR if not view.has_data else (rl.WHITE if i == 0 else WEEK_COLOR)
      for value, right, col in zip(row.values, rights, cols, strict=True):
        text = fit(bold, value, vs, col)
        size = measure_text_cached(bold, text, vs)
        rl.draw_text_ex(bold, text, rl.Vector2(right - size.x, y + (ROW_H - size.y) / 2), vs, 0, color)
      y += ROW_H + ROW_GAP
