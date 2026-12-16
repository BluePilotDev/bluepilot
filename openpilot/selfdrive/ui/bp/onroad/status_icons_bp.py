"""BluePilot: the battery temperature icon, sized and placed for the 3X road view."""
import raylib_nb as rl

from openpilot.selfdrive.ui.bp.mici.onroad.battery_temp_icon import BODY_W, BatteryTempIcon

SCALE = 2.2
BATTERY_PANEL_GAP = 8           # left of the bottom gauge panel
BATTERY_NO_PANEL_X = 435        # left of screen center when there is no panel


class BatteryTempIconTiciBP(BatteryTempIcon):
  def __init__(self):
    super().__init__(SCALE)
    self._spot = (0.0, 0.0)

  def place(self, content_rect: rl.Rectangle, panel: rl.Rectangle | None, default_y: float) -> None:
    half_w = BODY_W * SCALE / 2
    if panel is None:
      self._spot = (content_rect.x + content_rect.width / 2 - BATTERY_NO_PANEL_X, default_y)
    else:
      self._spot = (panel.x - BATTERY_PANEL_GAP - half_w, panel.y + panel.height / 2)

  def _center(self, rect: rl.Rectangle) -> tuple[float, float]:
    return self._spot
