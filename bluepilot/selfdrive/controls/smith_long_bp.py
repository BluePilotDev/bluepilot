"""Estimate the acceleration expected from the previous Ford longitudinal targets."""
import math

from opendbc.car.ford.values import CAR
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.realtime import DT_CTRL

# Reference model time constants in seconds. These are tuning values, not firmware identifiers.
TAU_BRAKE = 0.10
TAU_GAS = 0.25
TAU_GAS_EV = 0.15
TAU_FILTER = 0.05
POS_INTEGRAL_BLEED_RATE = 2.0  # m/s³
EVS = (CAR.FORD_F_150_LIGHTNING_MK1, CAR.FORD_MUSTANG_MACH_E_MK1, CAR.FORD_MUSTANG_MACH_E_MK1_5)


def make_smith_long(CP):
  if CP.brand != "ford" or not CP.openpilotLongitudinalControl:
    return None
  try:
    return SmithLongModel(CP.carFingerprint) if Params().get_bool("FordSmithLong") else None
  except UnknownKeyName:
    return None


class SmithLongModel:
  def __init__(self, fingerprint: str):
    self.explorer = fingerprint == CAR.FORD_EXPLORER_MK6
    self.brake = 1. - math.exp(-DT_CTRL / TAU_BRAKE)
    self.gas = 1. - math.exp(-DT_CTRL / (TAU_GAS_EV if fingerprint in EVS else TAU_GAS))
    self.filter_gain = 1. - math.exp(-DT_CTRL / TAU_FILTER)
    self.actuator = 0.
    self.predicted: float | None = None

  def reset(self):
    self.predicted = None

  def hold_post_override(self, should_stop: bool, standstill: bool, last_accel: float) -> bool:
    # Avoid another brake ramp while the Explorer PCM clears its stop mode.
    return self.explorer and not should_stop and standstill and last_accel >= -0.05

  def pid_error(self, pid, target: float, measured: float) -> float:
    if self.predicted is None:
      self.actuator = self.predicted = measured if math.isfinite(measured) else 0.

    # Compare like samples before advancing the actuator and speed filter to the next tick.
    error = self.predicted - measured
    command = min(max(target, pid.neg_limit), pid.pos_limit) if math.isfinite(target) else self.actuator
    self.actuator += (command - self.actuator) * (self.brake if command < 0. else self.gas)
    self.predicted += (self.actuator - self.predicted) * self.filter_gain

    # A positive integral left from acceleration should not fight a brake request.
    if target < 0. and pid.i > 0.:
      pid.i = 0. if target <= -0.20 or error < 0. else max(0., pid.i - POS_INTEGRAL_BLEED_RATE * DT_CTRL)
    if target <= -0.10:
      pid.pos_limit = min(0., pid.pos_limit)
    return error
