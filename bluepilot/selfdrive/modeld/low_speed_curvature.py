"""
Low-speed curvature blending, mid-turn stop hold, and turn-in/hold sharp-turn plan floor for action-head driving models.

Action-head driving models output a lateral acceleration `action[0, 0]`, which modeld converts to curvature via
`action[0, 0] / max(2.5, v_ego)**2`. Below 2.5 m/s (9.0 km/h), clamping the denominator at 2.5 m/s while true lateral
acceleration scales with `v_ego**2` collapses desired curvature toward zero on tight low-speed turns and pull-outs,
and between 2.5 and 5.5 m/s (9-20 km/h) large action-head models still cap sharp-turn curvature below the plan head.
Meanwhile, when the vehicle slows to a stop mid-turn (still above `MIN_LAT_CONTROL_SPEED` = 0.3 m/s), the plan head's
heading prediction decays toward zero/noise as planned velocity drops to zero, which can unwind already-cranked wheels.

Gated behind `BPLowSpeedCurvature` (off by default). When enabled, using velocity-consistent plan curvature
`yaw_rate(T) / max(v_plan(T), 0.3)` at `T = max(lat_action_t, MIN_STABLE_DELAY)`:
- Holds `prev_curvature` when `v_ego <= min_lat_control_speed`, or across `[0, 1.5) m/s` with Schmitt hysteresis on
  `v_plan(T)` (`enter <= 0.60 m/s`, `release >= 0.75 m/s`). Below 1.5 m/s modeld keeps the held curvature within the
  wheels' own (`hold_within_wheels`), so a hold never re-cranks wheels the driver has unwound.
- Blends plan curvature linearly with `action_curvature` across `[2.5, 3.5] m/s` (`base`).
- Across `[2.5, 5.5) m/s`, applies a same-sign sharp-turn plan floor only during turn-in/hold when `plan * action > 0`,
  `|plan| > |base|`, and `|plan| > 0.030 1/m`, smoothly blending `base` toward `plan` with
  `w = clip((5.5 - v_ego) / 1.0, 0, 1) * clip((|plan| - 0.030) / 0.025, 0, 1) * (1 - unwind)`. `unwind` fades the
  floor out over turn-out: 0 while `|plan_curv|` is within 0.005 1/m of its peak envelope (`plan_peak`), rising
  linearly to 1 at 0.010 1/m (`SHARP_TURN_UNWIND_BAND`) below it.
- At or above 5.5 m/s (or when `plan` is absent), returns `action_curvature` unchanged.
"""
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from openpilot.selfdrive.controls.lib.drive_helpers import MAX_CURVATURE, MIN_STABLE_DELAY

LOW_SPEED_CURVATURE_PARAM = "BPLowSpeedCurvature"

LOW_SPEED_HOLD_MAX_SPEED = 1.5     # m/s (5.4 km/h): upper speed bound for mid-turn braking hold
LOW_SPEED_BLEND_START = 2.5        # m/s (9.0 km/h): pure plan curvature below this speed
LOW_SPEED_BLEND_END = 3.5          # m/s (12.6 km/h): pure action-head base curvature at and above this speed
SHARP_TURN_FLOOR_END = 5.5         # m/s (19.8 km/h): pure action-head curvature at and above this speed
SHARP_TURN_FLOOR_FADE_SPAN = 1.0   # m/s: linear speed fade across [4.5, 5.5] m/s
SHARP_TURN_PLAN_MIN_CURV = 0.030   # 1/m (R <= 33.3 m): floor activates only above this curvature
SHARP_TURN_PLAN_RAMP_SPAN = 0.025  # 1/m: linear curvature ramp across [0.030, 0.055] 1/m
SHARP_TURN_UNWIND_BAND = 0.010     # 1/m: floor fades out as |plan_curv| falls 0.005-0.010 below its peak (turn-out)
MIN_PLAN_END_SPEED = 0.60          # m/s (2.2 km/h): enter mid-turn stop hold when v_plan(T) <= this
PLAN_HOLD_RELEASE_SPEED = 0.75     # m/s (2.7 km/h): release mid-turn stop hold once v_plan(T) >= this
MIN_PLAN_CURV_SPEED = 0.3          # m/s: denominator floor for yaw_rate(T) / max(v_plan(T), 0.3)
_MIN_PLAN_WIDTH = 15


@dataclass
class LowSpeedHoldState:
  """Per-stream state for mid-turn braking hold and turn-in/hold sharp-turn floor gating."""
  holding: bool = False
  plan_peak: float | None = None  # signed plan curvature envelope: follows |plan| up at once, down SHARP_TURN_UNWIND_BAND behind

  def reset(self) -> None:
    self.holding = False
    self.plan_peak = None


def hold_within_wheels(held: float, wheels: float) -> float:
  """Keep held curvature between straight and the wheels' measured curvature (1/m) so a hold never re-cranks unwound wheels."""
  return float(np.clip(held, min(0.0, wheels), max(0.0, wheels)))


def reset_model_hold(model: Any) -> None:
  """Clear low-speed mid-turn hold hysteresis on a modeld_v2 ModelState, its wrapped _small, and/or JetLink."""
  hold_state = getattr(model, "_bp_hold_state", None)
  if isinstance(hold_state, LowSpeedHoldState):
    hold_state.reset()
  reset_fn = getattr(getattr(model, "get_action_from_model", None), "reset_low_speed_hold", None)
  if callable(reset_fn):
    reset_fn()
  small = getattr(model, "_small", None)
  if small is not None and small is not model:
    reset_model_hold(small)


def _extract_plan(model_output: Mapping[str, np.ndarray], expected_len: int) -> np.ndarray | None:
  raw_plan = model_output.get('plan')
  if raw_plan is None:
    return None
  plan = np.asarray(raw_plan)
  if plan.ndim == 3:
    if plan.shape[0] == 0:
      return None
    plan = plan[0]
  if plan.ndim != 2 or plan.shape[0] != expected_len or plan.shape[1] < _MIN_PLAN_WIDTH:
    return None
  return plan


def _plan_end_speed(plan: np.ndarray, lat_action_t: float, t_idxs: Sequence[float] | np.ndarray, plan_cls: Any) -> float:
  t_eval = max(float(lat_action_t), MIN_STABLE_DELAY)
  return float(np.interp(t_eval, t_idxs, plan[:, plan_cls.VELOCITY][:, 0]))


def _plan_curvature_at_delay(plan: np.ndarray, lat_action_t: float, t_idxs: Sequence[float] | np.ndarray, plan_cls: Any) -> float:
  t_eval = max(float(lat_action_t), MIN_STABLE_DELAY)
  v_plan_t = float(np.interp(t_eval, t_idxs, plan[:, plan_cls.VELOCITY][:, 0]))
  yaw_rate_t = float(np.interp(t_eval, t_idxs, plan[:, plan_cls.ORIENTATION_RATE][:, 2]))
  return float(np.clip(yaw_rate_t / max(v_plan_t, MIN_PLAN_CURV_SPEED), -MAX_CURVATURE, MAX_CURVATURE))


def _should_hold_speed(v_plan_end: float, was_holding: bool) -> bool:
  if was_holding:
    return v_plan_end < PLAN_HOLD_RELEASE_SPEED
  return v_plan_end <= MIN_PLAN_END_SPEED


def low_speed_plan_should_hold(
  model_output: Mapping[str, np.ndarray],
  v_ego: float,
  lat_action_t: float,
  t_idxs: Sequence[float] | np.ndarray,
  plan_cls: Any,
  min_lat_control_speed: float,
  was_holding: bool = False,
) -> bool:
  """Return True when curvature should be held at prev_curvature (standstill or mid-turn braking stop < 1.5 m/s)."""
  if v_ego <= min_lat_control_speed:
    return True
  if v_ego >= LOW_SPEED_HOLD_MAX_SPEED:
    return False
  plan = _extract_plan(model_output, len(t_idxs))
  if plan is None:
    return False
  v_plan_end = _plan_end_speed(plan, lat_action_t, t_idxs, plan_cls)
  return _should_hold_speed(v_plan_end, was_holding)


def low_speed_action_curvature(
  model_output: Mapping[str, np.ndarray],
  prev_curvature: float,
  action_curvature: float,
  v_ego: float,
  lat_action_t: float,
  t_idxs: Sequence[float] | np.ndarray,
  plan_cls: Any,
  min_lat_control_speed: float,
  was_holding: bool = False,
  hold_state: LowSpeedHoldState | None = None,
) -> tuple[float, bool]:
  """Blend action-head curvature with velocity-consistent plan curvature, hold mid-turn stops (< 1.5 m/s),
  and apply the same-sign sharp-turn plan floor across [2.5, 5.5) m/s on turn-in/hold only.

  Returns `(desired_curvature, hold)` where `hold=True` tells the caller to preserve `prev_curvature` directly
  without curvature smoothing.
  """
  if v_ego >= SHARP_TURN_FLOOR_END or 'plan' not in model_output:
    if hold_state is not None:
      hold_state.plan_peak = None
    return float(action_curvature), v_ego <= min_lat_control_speed

  plan = _extract_plan(model_output, len(t_idxs))
  if plan is None:
    if hold_state is not None:
      hold_state.plan_peak = None
    return float(action_curvature), v_ego <= min_lat_control_speed

  if v_ego <= min_lat_control_speed:
    return float(prev_curvature), True

  effective_was_holding = hold_state.holding if hold_state is not None else was_holding
  v_plan_end = _plan_end_speed(plan, lat_action_t, t_idxs, plan_cls)
  if v_ego < LOW_SPEED_HOLD_MAX_SPEED and _should_hold_speed(v_plan_end, effective_was_holding):
    return float(prev_curvature), True

  if lat_action_t <= 0.0:
    return float(action_curvature), False

  plan_curv = _plan_curvature_at_delay(plan, lat_action_t, t_idxs, plan_cls)
  # Gate sharp-turn plan floor to turn-in/hold only: a peak envelope with a deadband ignores plan noise and fades the
  # floor out smoothly as |plan_curv| falls on turn-out
  unwind = 0.0
  if hold_state is not None:
    peak = hold_state.plan_peak
    mag = abs(plan_curv)
    peak_mag = mag if peak is None or peak * plan_curv <= 0.0 else float(np.clip(abs(peak), mag, mag + SHARP_TURN_UNWIND_BAND))
    unwind = float(np.clip((peak_mag - mag) / (SHARP_TURN_UNWIND_BAND / 2) - 1.0, 0.0, 1.0))
    hold_state.plan_peak = float(np.copysign(peak_mag, plan_curv))

  alpha = float(np.clip((v_ego - LOW_SPEED_BLEND_START) / (LOW_SPEED_BLEND_END - LOW_SPEED_BLEND_START), 0.0, 1.0))
  base = (1.0 - alpha) * plan_curv + alpha * action_curvature

  if (
    unwind < 1.0
    and v_ego >= LOW_SPEED_BLEND_START
    and plan_curv * action_curvature > 0.0
    and abs(plan_curv) > abs(base)
    and abs(plan_curv) > SHARP_TURN_PLAN_MIN_CURV
  ):
    w_speed = float(np.clip((SHARP_TURN_FLOOR_END - v_ego) / SHARP_TURN_FLOOR_FADE_SPAN, 0.0, 1.0))
    w_curv = float(np.clip((abs(plan_curv) - SHARP_TURN_PLAN_MIN_CURV) / SHARP_TURN_PLAN_RAMP_SPAN, 0.0, 1.0))
    w = w_speed * w_curv * (1.0 - unwind)
    return float(base + w * (plan_curv - base)), False

  return float(base), False


def apply_low_speed_curvature(
  model_output: Mapping[str, np.ndarray],
  prev_curvature: float,
  desired_curvature: float,
  v_ego: float,
  lat_action_t: float,
  t_idxs: Sequence[float] | np.ndarray,
  plan_cls: Any,
  min_lat_control_speed: float,
  hold_state: LowSpeedHoldState | None = None,
) -> tuple[float, bool]:
  """Apply low-speed plan curvature blend, sharp-turn floor, and mid-turn stop hold, updating hold_state."""
  was_holding = hold_state.holding if hold_state is not None else False
  if 'action' not in model_output:
    hold = low_speed_plan_should_hold(
      model_output, v_ego, lat_action_t, t_idxs, plan_cls, min_lat_control_speed, was_holding=was_holding,
    )
    curvature = float(prev_curvature) if hold else float(desired_curvature)
  else:
    curvature, hold = low_speed_action_curvature(
      model_output, prev_curvature, desired_curvature, v_ego, lat_action_t,
      t_idxs, plan_cls, min_lat_control_speed, was_holding=was_holding, hold_state=hold_state,
    )
  if hold_state is not None:
    hold_state.holding = hold
  return curvature, hold
