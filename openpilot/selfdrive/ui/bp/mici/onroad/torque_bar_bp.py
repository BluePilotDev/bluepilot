import raylib_nb as rl

from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar
from openpilot.selfdrive.ui.bp.onroad.torque_bar_state_bp import TorqueBarStateBP
from openpilot.selfdrive.ui.bp.lib import theme_scene


class TorqueBarBP(TorqueBarStateBP, TorqueBar):
  """BluePilot Mici torque bar with shared BP torque-state math.

  Rendering stays inherited from Mici, while the update math is shared with the
  TICI BP renderer. While a theme is active (8-Bit Racer or a theme pack) the bar
  isn't drawn: the small screen is crowded, and on the comma 3X 8-Bit Racer draws its
  own torque segments in place of the bar.
  """

  def _update_state(self):
    try:
      self._update_torque_filter_bp()
    except (KeyError, AttributeError):
      pass

  def _render(self, rect: rl.Rectangle) -> None:
    # the state above keeps updating, so the bar is current when the theme is turned off
    if theme_scene.active_scene() is not None:
      return
    super()._render(rect)
