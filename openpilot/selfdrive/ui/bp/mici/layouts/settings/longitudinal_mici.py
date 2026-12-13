"""BluePilot MICI: Longitudinal tuning panel — BP long bypass, downhill comp, Coast Downhills."""

from collections.abc import Callable

from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigParamControlBP
from openpilot.selfdrive.ui.bp.mici.widgets.floatbutton import BigParamIntControl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets.scroller import NavScroller


class LongitudinalLayoutMici(NavScroller):
  def __init__(self, back_callback: Callable[[], None] | None = None):
    super().__init__()
    if back_callback is not None:
      self.set_back_callback(back_callback)

    self.disable_BP_long = BigParamControlBP("Bypass BP Longitudinal Control", "disable_BP_long_UI")
    self.disable_downhill_comp = BigParamControlBP("Disable Downhill Compensation", "disable_downhill_comp_UI")
    # Coast Downhills: the toggle, and the allowance over SET (grayed while the toggle is off)
    self._coast_downhills_on = ui_state.params.get_bool("CoastDownhills")  # kept on a toggle or a page show, not read per frame
    self.coast_downhills = BigParamControlBP("Coast Downhills", "CoastDownhills", toggle_callback=self._coast_downhills_toggled)
    self.downhill_speed_surplus = BigParamIntControl("Downhill mph Over SET", "DownhillSpeedSurplus",
                                                     is_active=lambda: self._coast_downhills_on, min=0, max=25, step=1)

    self._scroller.add_widgets([
      self.disable_BP_long,
      self.disable_downhill_comp,
      self.coast_downhills,
      self.downhill_speed_surplus,
    ])

    self._refresh_toggles = (
      ("disable_BP_long_UI", self.disable_BP_long),
      ("disable_downhill_comp_UI", self.disable_downhill_comp),
      ("CoastDownhills", self.coast_downhills),
    )

    ui_state.add_offroad_transition_callback(self._update_toggles)

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _coast_downhills_toggled(self, state: bool):
    self._coast_downhills_on = state

  def _update_toggles(self):
    ui_state.update_params()
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
    self._coast_downhills_on = ui_state.params.get_bool("CoastDownhills")
