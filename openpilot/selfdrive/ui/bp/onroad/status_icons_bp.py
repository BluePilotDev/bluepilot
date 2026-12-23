"""BluePilot: the eGPU wattage icon and the battery temperature icon, sized and placed for the 3X road view."""
import raylib_nb as rl

from openpilot.selfdrive.ui.bp.mici.onroad.battery_temp_icon import BODY_W, BatteryTempIcon
from openpilot.selfdrive.ui.bp.mici.onroad.egpu_watts_icon import EgpuWattsIcon
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui import DeveloperUiState
from openpilot.selfdrive.ui.ui_state import ui_state

SCALE = 2.2
EGPU_CENTER_FROM_RIGHT = 126    # under the steering wheel
EGPU_TOP = 250
RIGHT_DEV_UI_W = 210            # the right developer UI column takes the spot under the wheel
BATTERY_PANEL_GAP = 8           # left of the bottom gauge panel
BATTERY_NO_PANEL_X = 435        # left of screen center when there is no panel


class EgpuWattsIconTiciBP(EgpuWattsIcon):
  def __init__(self):
    super().__init__(SCALE)

  def _anchor(self, rect: rl.Rectangle) -> tuple[float, float]:
    right = rect.x + rect.width - EGPU_CENTER_FROM_RIGHT
    if ui_state.developer_ui in (DeveloperUiState.RIGHT, DeveloperUiState.BOTH):
      right -= RIGHT_DEV_UI_W
    return right, rect.y + EGPU_TOP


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
