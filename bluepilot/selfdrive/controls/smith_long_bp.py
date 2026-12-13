"""BluePilot: opt-in 2-pole Smith reference model for Ford longitudinal integral anti-windup.

Ford PCM propulsion and ABS braking actuators exhibit ~0.30-0.35 s first-order lag followed by ~0.10 s
wheel-speed Kalman filter lag in CS.aEgo. Cascading two exact-discrete 1st-order lags on the clipped
acceleration command produces the expected measured acceleration a_pred; feeding (a_pred - CS.aEgo)
to LongControl's PI integrator keeps feedforward undelayed while preventing windup on normal actuator
lag and preserving steady-state grade/load rejection.

Off by default behind ``FordSmithLong`` (read once at drive start) so stock longitudinal control is
unchanged unless enabled.
"""
import math

import numpy as np
from openpilot.common.params import Params, UnknownKeyName

SMITH_LONG_PARAM = "FordSmithLong"
SMITH_TAU_BRAKE = 0.30  # s
SMITH_TAU_GAS = 0.35  # s
SMITH_TAU_KF = 0.10  # s
POST_OVERRIDE_HOLD_MIN_ACCEL = -0.05  # m/s^2


def is_smith_long_enabled(params: Params | None = None) -> bool:
  """Return True only when FordSmithLong is declared and enabled; defaults to False."""
  p = params if params is not None else Params()
  try:
    return bool(p.get_bool(SMITH_LONG_PARAM))
  except UnknownKeyName:
    return False


def make_smith_long(CP, params: Params | None = None) -> "SmithLongModel | None":
  """Return a SmithLongModel for Ford openpilot longitudinal when FordSmithLong is on, else None."""
  if getattr(CP, "brand", "") != "ford" or not getattr(CP, "openpilotLongitudinalControl", False):
    return None
  if not is_smith_long_enabled(params):
    return None
  return SmithLongModel()


def _discrete_alpha(dt: float, tau: float) -> float:
  if tau <= 0.0:
    return 1.0
  if dt <= 0.0:
    return 0.0
  return 1.0 - math.exp(-dt / tau)


class SmithLongModel:
  """Two-pole cascaded 1st-order reference model (actuator lag -> KF lag) for Ford LongControl."""

  def __init__(
    self,
    tau_brake: float = SMITH_TAU_BRAKE,
    tau_gas: float = SMITH_TAU_GAS,
    tau_kf: float = SMITH_TAU_KF,
  ):
    self.tau_brake = float(tau_brake)
    self.tau_gas = float(tau_gas)
    self.tau_kf = float(tau_kf)
    self.a_act = 0.0
    self.a_pred = 0.0
    self._in_pid = False

  def reset(self, a_init: float = 0.0) -> None:
    """Seed both lag states to a_init (m/s^2) for bumpless engagement and stop exit."""
    val = float(a_init) if math.isfinite(a_init) else 0.0
    self.a_act = val
    self.a_pred = val

  def on_inactive(self, a_ego: float) -> None:
    """Track live CS.aEgo while off or stopping so next pid entry starts bumplessly."""
    self._in_pid = False
    self.reset(a_ego)

  @staticmethod
  def hold_post_override(should_stop: bool, standstill: bool, last_output_accel: float) -> bool:
    """Hold 0.0 m/s^2 in stopping while waiting for PCM standstill to clear after a gas-tap override."""
    return not should_stop and bool(standstill) and last_output_accel >= POST_OVERRIDE_HOLD_MIN_ACCEL

  def update(self, a_target: float, dt: float) -> float:
    """Advance the 2-pole model by dt (s) for target accel a_target (m/s^2) and return a_pred."""
    a_cmd = float(a_target) if math.isfinite(a_target) else self.a_act
    tau_act = self.tau_brake if a_cmd < 0.0 else self.tau_gas
    self.a_act += (a_cmd - self.a_act) * _discrete_alpha(dt, tau_act)
    self.a_pred += (self.a_act - self.a_pred) * _discrete_alpha(dt, self.tau_kf)
    return self.a_pred

  def pid_error(self, a_target: float, a_ego: float, accel_limits: tuple[float, float], dt: float) -> float:
    """Return disturbance-only PI error (a_pred - a_ego) using saturated target accel."""
    if not self._in_pid:
      self.reset(a_ego)
      self._in_pid = True
    a_cmd = float(np.clip(a_target, accel_limits[0], accel_limits[1]))
    return self.update(a_cmd, dt) - a_ego
