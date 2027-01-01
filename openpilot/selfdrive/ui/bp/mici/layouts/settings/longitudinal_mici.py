"""BluePilot MICI: Longitudinal tuning panel — BP long bypass, downhill comp, regen coasting (grayed with a note where the
car has no regen, vehicle_support.py)."""

from collections.abc import Callable

from openpilot.selfdrive.ui.bp.lib.vehicle_support import one_pedal_supported, regen_supported
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigParamControlBP
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller


class LongitudinalLayoutMici(NavScroller):
  def __init__(self, back_callback: Callable[[], None] | None = None):
    super().__init__()
    if back_callback is not None:
      self.set_back_callback(back_callback)

    self.disable_BP_long = BigParamControlBP("Bypass BP Longitudinal Control", "disable_BP_long_UI")
    self.disable_downhill_comp = BigParamControlBP("Disable Downhill Compensation", "disable_downhill_comp_UI")
    self.regen_blend = BigParamControlBP("Regen Coasting (Stock-Like Decel Experimental)", "BPLongRegenBlend")
    self._regen_supported = True
    self.regen_blend.set_enabled(lambda: self._regen_supported)
    self.auto_one_pedal = BigParamControlBP("1-Pedal Drive When Engaged", "BPAutoOnePedal")
    self._one_pedal_supported = True
    self.auto_one_pedal.set_enabled(lambda: self._one_pedal_supported and ui_state.is_offroad())

    self._scroller.add_widgets([
      self.disable_BP_long,
      self.disable_downhill_comp,
      self.regen_blend,
      self.auto_one_pedal,
    ])

    self._refresh_toggles = (
      ("disable_BP_long_UI", self.disable_BP_long),
      ("disable_downhill_comp_UI", self.disable_downhill_comp),
      ("BPLongRegenBlend", self.regen_blend),
      ("BPAutoOnePedal", self.auto_one_pedal),
    )

    ui_state.add_offroad_transition_callback(self._update_toggles)

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._regen_supported = regen_supported(ui_state.CP)
    self.regen_blend.set_value("" if self._regen_supported else tr("not supported on this vehicle"))
    self._one_pedal_supported = one_pedal_supported(ui_state.CP)
    self.auto_one_pedal.set_value("" if self._one_pedal_supported else tr("not supported on this vehicle"))
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
