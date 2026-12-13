"""BluePilot: per-car planner and MPC acceleration bounds for Ford openpilot longitudinal.

Upstream LongitudinalPlanner and LongitudinalMpc clip acceleration to global [-3.5, +2.0] m/s^2.
For Ford openpilot longitudinal, widens the bounds to match:
- Ford's speed-dependent low-speed ABS braking floor (when fork_brake_floor is available in opendbc),
- Stronger Launches (+2.25 m/s^2) when the launch safety param bit (0x80) is set on supported models.

Always returns a superset of [default_min, default_max] so OCP feasibility is preserved, and returns
exact upstream bounds for all non-Ford vehicles and stock-ACC drives.
"""
import numpy as np
from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN

FORD_SAFETY_BP_LAUNCH_ACCEL = 0x80  # main safetyParam bit for Stronger Launches (+2.25 m/s^2)
FORD_LAUNCH_ACCEL_MAX = 2.25  # m/s^2
_NO_LAUNCH_225_PREFIXES = ("FORD_BRONCO_", "FORD_TRANSIT_")


def _ford_brake_floor(v_ego: float) -> float:
  """Speed-dependent Ford ABS braking floor when opendbc provides fork_brake_floor, else ACCEL_MIN."""
  try:
    from opendbc.sunnypilot.car.ford.bluepilot.longitudinal_ext import fork_brake_floor
    return float(fork_brake_floor(v_ego))
  except ImportError:
    return float(ACCEL_MIN)


def _has_launch_accel_bit(CP) -> bool:
  cfgs = getattr(CP, "safetyConfigs", None)
  if not cfgs:
    return False
  return bool(int(cfgs[-1].safetyParam) & FORD_SAFETY_BP_LAUNCH_ACCEL)


def get_planner_accel_limits(
  CP,
  v_ego: float,
  default_min: float = ACCEL_MIN,
  default_max: float = ACCEL_MAX,
) -> tuple[float, float]:
  """Return per-car (accel_min, accel_max) in m/s^2, always a superset of [default_min, default_max]."""
  if getattr(CP, "brand", "") != "ford" or not getattr(CP, "openpilotLongitudinalControl", False):
    return float(default_min), float(default_max)

  accel_min = min(float(default_min), _ford_brake_floor(float(v_ego)))
  accel_max = float(default_max)

  car_fp = str(getattr(CP, "carFingerprint", ""))
  if _has_launch_accel_bit(CP) and not car_fp.startswith(_NO_LAUNCH_225_PREFIXES):
    accel_max = max(accel_max, FORD_LAUNCH_ACCEL_MAX)

  return accel_min, accel_max


def get_cruise_accel_bp(
  v_cruise: float,
  v_ego: float,
  a_cruise_prev: float,
  a_target_prev: float,
  dt: float,
  a_min: float,
  a_max: float,
  j_cruise_bp,
  j_cruise_vals,
) -> float:
  """Cruise accel law honoring a widened per-car upper bound a_max without modifying upstream get_cruise_accel."""
  target_accel = np.clip(v_cruise - v_ego, a_min, a_max)
  j_cruise = np.interp(v_ego, j_cruise_bp, j_cruise_vals)
  return float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))
