"""
BluePilot steering-delay param cache and per-frame selector for controlsd (100 Hz).

Caches LagdToggle and LagdValueCache on ControlsExt.get_params_sp()'s PARAMS_UPDATE_PERIOD (3 s) timer
so 100 Hz Controls.state_control() performs zero disk reads, while tracking live sm["lateralDelay"].lateralDelay
every frame when LagdToggle is on and honoring BPSpeedDelay when enabled on Ford vehicles.
"""
import openpilot.cereal.messaging as messaging
from opendbc.car import structs
from openpilot.bluepilot.selfdrive.modeld.speed_delay import resolve_speed_delay
from openpilot.common.bluepilot import is_bluepilot
from openpilot.common.params import Params


class LatDelayBP:
  """Per-drive steering-delay cache and selector for ControlsExt / Controls."""

  def __init__(self, CP: structs.CarParams, params: Params, default_delay: float):
    self.CP = CP
    self.params = params
    self.speed_delay_enabled: bool = params.get_bool("BPSpeedDelay")
    self.lagd_toggle: bool = True
    self.lagd_value_cache: float = float(default_delay)
    self.refresh()

  def refresh(self) -> None:
    """Refresh LagdToggle and LagdValueCache from Params (called on get_params_sp()'s 3 s timer)."""
    self.lagd_toggle = bool(self.params.get("LagdToggle", return_default=True))
    if not self.lagd_toggle:
      self.lagd_value_cache = float(self.params.get("LagdValueCache", return_default=True))

  def lat_delay(self, sm: messaging.SubMaster, v_ego: float) -> float:
    """Return active steering delay in seconds (before LAT_SMOOTH_SECONDS) with zero disk reads."""
    lateral_delay_msg = sm["lateralDelay"]
    if not is_bluepilot():
      return float(lateral_delay_msg.lateralDelay)
    speed_delay = resolve_speed_delay(self.CP.carFingerprint, self.CP.brand, self.speed_delay_enabled,
                                      max(v_ego, 0.), lateral_delay_msg)
    if speed_delay is not None:
      return speed_delay
    if self.lagd_toggle:
      return float(lateral_delay_msg.lateralDelay)
    return self.lagd_value_cache
