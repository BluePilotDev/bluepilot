"""Use the plan at low speed, where dividing the action by a fixed speed can straighten a turn."""
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Self

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_CURVATURE, MIN_STABLE_DELAY
from openpilot.selfdrive.modeld.constants import Plan

LOW_SPEED_CURVATURE_PARAM = "BPLowSpeedCurvature"
HOLD_SPEED = 1.5  # m/s
BLEND_END = 5.5  # m/s
UNWIND_BAND = 0.010  # 1/m


@dataclass
class LowSpeedHoldState:
  holding: bool = False
  plan_peak: float | None = None

  def prepare(self, active: bool, prev_action: log.ModelDataV2.Action, wheels: float, v_ego: float) -> Self | None:
    """Use one history for the driving model. A disengaged action must not restart the hold."""
    if not active:
      self.holding = False
      self.plan_peak = None
      return None
    if v_ego < HOLD_SPEED:
      # Never wind back in after the driver has straightened the wheels.
      prev_action.desiredCurvature = float(np.clip(prev_action.desiredCurvature, min(0., wheels), max(0., wheels)))
    return self

  def update(self, output: Mapping[str, np.ndarray], previous: float, action: float, v_ego: float,
             delay: float, times: Sequence[float] | np.ndarray, min_speed: float) -> float:
    was_holding = self.holding
    self.holding = v_ego <= min_speed
    plan = output.get('plan')
    if plan is not None and plan.ndim == 3 and len(plan):
      plan = plan[0]
    if (v_ego >= BLEND_END or plan is None or plan.ndim != 2 or
        len(plan) != len(times) or plan.shape[1] < Plan.ORIENTATION_RATE.stop):
      self.plan_peak = None
      return previous if self.holding else action

    t = max(delay, MIN_STABLE_DELAY)
    speed = float(np.interp(t, times, plan[:, Plan.VELOCITY][:, 0]))
    if v_ego < HOLD_SPEED and (speed < 0.75 if was_holding else speed <= 0.60):
      self.holding = True
    if self.holding:
      return previous
    if 'action' not in output or delay <= 0.:
      return action

    yaw = float(np.interp(t, times, plan[:, Plan.ORIENTATION_RATE][:, 2]))
    if not (math.isfinite(speed) and math.isfinite(yaw)):
      self.plan_peak = None
      return action
    curvature = float(np.clip(yaw / max(speed, 0.3), -MAX_CURVATURE, MAX_CURVATURE))
    # Follow the peak up, then let it trail by at most 0.010 1/m as the turn unwinds.
    mag = abs(curvature)
    peak = self.plan_peak
    peak_mag = mag if peak is None or peak * curvature <= 0. else float(np.clip(abs(peak), mag, mag + UNWIND_BAND))
    self.plan_peak = math.copysign(peak_mag, curvature)

    base = float(np.interp(v_ego, [2.5, 3.5], [curvature, action]))
    if v_ego < 2.5 or curvature * action <= 0. or mag <= max(abs(base), 0.030):
      return base

    # A sharp turn can need more than the action gives. Fade that extra curvature out on turn exit.
    turn = float(np.interp(peak_mag - mag, [UNWIND_BAND / 2, UNWIND_BAND], [1., 0.]))
    speed_weight = float(np.interp(v_ego, [4.5, BLEND_END], [1., 0.]))
    sharpness = float(np.interp(mag, [0.030, 0.055], [0., 1.]))
    return base + speed_weight * sharpness * turn * (curvature - base)
