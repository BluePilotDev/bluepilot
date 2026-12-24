"""An in-memory Params for Companion settings tests: types and defaults from params_keys.h, values in a dict."""
from openpilot.common.params import Params

_REAL = Params()

# What sunnylink's capabilities report for a parked Ford with BluePilot's longitudinal control.
FORD_CAPABILITIES = {
  "protocol_version": 1, "has_longitudinal_control": True, "has_icbm": False, "icbm_available": False,
  "torque_allowed": False, "brand": "ford", "platform": "FORD_F_150_MK14", "pcm_cruise": False,
  "alpha_long_available": False, "steer_control_type": "angle", "has_bsm": True, "is_release": False,
  "is_sp_release": False, "is_development": True, "tesla_has_vehicle_bus": False, "has_stop_and_go": True,
  "stock_longitudinal": False, "device_type": "tizi", "subaru_has_sng": False, "hyundai_alpha_long_available": False,
  "toyota_tss2": False, "custom_model_active": False, "bp_battery": True, "bp_power_flow": True,
  "bp_cluster": True, "bp_blinker_hold": True, "bp_canfd_radar": True,
  "bp_wheel_alerts": True,
}


class SettingsParams:
  def __init__(self, values=None):
    self.values = {"IsOffroad": True, **(values or {})}
    self.writes = []

  def get_type(self, key):
    return _REAL.get_type(key)

  def get(self, key, block=False, return_default=False):
    if key in self.values:
      return self.values[key]
    return _REAL.get_default_value(key) if return_default else None

  def get_default_value(self, key):
    return _REAL.get_default_value(key)

  def get_bool(self, key, block=False):
    return bool(self.values.get(key, False))

  def put(self, key, value, block=False):
    _REAL.get_type(key)
    self.values[key] = value
    self.writes.append((key, value))

  def put_bool(self, key, value, block=False):
    self.put(key, bool(value), block)

  def remove(self, key):
    self.values.pop(key, None)
    self.writes.append((key, None))
