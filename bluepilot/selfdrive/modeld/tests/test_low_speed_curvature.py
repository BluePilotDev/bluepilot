"""Behavioral tests for optional low-speed plan curvature blending, sharp-turn floor, and mid-turn stop hold."""
import types
import unittest

import numpy as np

from openpilot.bluepilot import jetlink_adapter
from openpilot.bluepilot.selfdrive.modeld.low_speed_curvature import (
  LOW_SPEED_HOLD_MAX_SPEED,
  SHARP_TURN_UNWIND_BAND,
  LowSpeedHoldState,
  hold_within_wheels,
  low_speed_action_curvature,
  low_speed_plan_should_hold,
  reset_model_hold,
)
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_CURVATURE, MIN_STABLE_DELAY
from openpilot.selfdrive.modeld import modeld
from openpilot.selfdrive.modeld.constants import ModelConstants as StockConstants, Plan as StockPlan
from openpilot.sunnypilot.modeld_v2 import modeld as modeld_v2
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants as V2Constants


def _make_plan(v_plan_end: float, plan_curv: float, v_ego: float, t_idxs=StockConstants.T_IDXS,
               v_now: float | None = None, v_eval_t: float | None = None) -> np.ndarray:
  t = np.asarray(t_idxs, dtype=np.float32)
  plan = np.zeros((1, len(t), 15), dtype=np.float32)
  if v_now is None or v_eval_t is None or v_eval_t <= 0.0:
    v_profile = np.full(len(t), float(v_plan_end), dtype=np.float32)
  else:
    slope = (float(v_plan_end) - float(v_now)) / float(v_eval_t)
    v_profile = np.clip(float(v_now) + slope * t, 0.0, None).astype(np.float32)
  plan[0, :, StockPlan.VELOCITY][:, 0] = v_profile
  plan[0, :, StockPlan.ORIENTATION_RATE][:, 2] = plan_curv * v_profile
  plan[0, :, StockPlan.T_FROM_CURRENT_EULER][:, 2] = plan_curv * max(float(v_ego), 1.0) * t
  return plan


def _make_output(action_curv: float, v_ego: float, v_plan_end: float, plan_curv: float,
                 include_action: bool = True, include_plan: bool = True,
                 v_now: float | None = None, v_eval_t: float | None = None) -> dict[str, np.ndarray]:
  out: dict[str, np.ndarray] = {}
  if include_action:
    out['action'] = np.array([[action_curv * (max(2.5, float(v_ego)) ** 2), 0.0]], dtype=np.float32)
  if include_plan:
    out['plan'] = _make_plan(v_plan_end, plan_curv, v_ego, v_now=v_now, v_eval_t=v_eval_t)
  return out


def _prev(curv: float = 0.0):
  return log.ModelDataV2.Action(desiredCurvature=float(curv), desiredAcceleration=0.0, shouldStop=False)


def _v2_state(lat_smooth: float = 0.0, generation: int | None = 12, enabled: bool = True):
  state = types.SimpleNamespace(
    PLANPLUS_CONTROL=1.0,
    LONG_SMOOTH_SECONDS=0.3,
    LAT_SMOOTH_SECONDS=lat_smooth,
    MIN_LAT_CONTROL_SPEED=0.3,
    mlsim=False,
    generation=generation,
    constants=V2Constants,
  )
  if enabled:
    state._bp_hold_state = LowSpeedHoldState()
  return state


class TestLowSpeedCurvature(unittest.TestCase):
  def test_feature_off_preserves_exact_stock_behavior(self):
    prev = _prev(-0.10)
    turn_out = _make_output(action_curv=-0.01, v_ego=1.5, v_plan_end=1.8, plan_curv=-0.10)
    # Default low_speed_hold=None / no _bp_hold_state -> stock action head unchanged
    self.assertAlmostEqual(modeld.get_action_from_model(turn_out, prev, 0.45, 0.3, 1.5).desiredCurvature, -0.01, places=6)
    v2_off = _v2_state(enabled=False)
    self.assertAlmostEqual(
      modeld_v2.ModelState.get_action_from_model(v2_off, turn_out, prev, 0.45, 0.3, 1.5).desiredCurvature, -0.01, places=6,
    )
    # Mid-turn braking stop above 0.3 m/s does NOT hold when feature is off
    stop_out = _make_output(action_curv=0.0, v_ego=0.8, v_plan_end=0.29, plan_curv=0.03)
    self.assertAlmostEqual(modeld.get_action_from_model(stop_out, prev, 0.45, 0.3, 0.8).desiredCurvature, 0.0, places=6)
    self.assertAlmostEqual(
      modeld_v2.ModelState.get_action_from_model(v2_off, stop_out, prev, 0.45, 0.3, 0.8).desiredCurvature, 0.0, places=6,
    )

  def test_low_speed_plan_recovery_blend_and_clip(self):
    lat_t = 0.45
    prev = _prev(-0.09)
    out = _make_output(action_curv=-0.01, v_ego=1.5, v_plan_end=1.8, plan_curv=-0.10)
    stock_act = modeld.get_action_from_model(out, prev, lat_t, 0.3, 1.5, low_speed_hold=LowSpeedHoldState())
    v2_act = modeld_v2.ModelState.get_action_from_model(_v2_state(), out, prev, lat_t, 0.3, 1.5)  # type: ignore[arg-type]
    self.assertAlmostEqual(stock_act.desiredCurvature, -0.10, places=5)
    self.assertAlmostEqual(v2_act.desiredCurvature, -0.10, places=5)

    # Extreme plan curvature clips to MAX_CURVATURE
    extreme = _make_output(action_curv=0.01, v_ego=1.2, v_plan_end=1.5, plan_curv=0.45)
    self.assertAlmostEqual(
      modeld.get_action_from_model(extreme, prev, lat_t, 0.3, 1.2, low_speed_hold=LowSpeedHoldState()).desiredCurvature,
      MAX_CURVATURE, places=6,
    )

    # Velocity-consistent curvature stays exact under braking, accel, and creep
    for v_ego, v_plan_end in ((2.4, 0.80), (1.0, 2.10), (0.50, 0.85)):
      vc_out = _make_output(action_curv=-0.01, v_ego=v_ego, v_plan_end=v_plan_end, plan_curv=-0.10,
                            v_now=v_ego, v_eval_t=0.55)
      curv, hold = low_speed_action_curvature(vc_out, -0.10, -0.01, v_ego, 0.55, StockConstants.T_IDXS, StockPlan, 0.3)
      self.assertFalse(hold)
      self.assertAlmostEqual(curv, -0.10, places=5)

    # Gentle curve (|plan| <= 0.030): linear blend midpoint at v_ego=3.0
    mid_out = _make_output(action_curv=-0.010, v_ego=3.0, v_plan_end=3.0, plan_curv=-0.028)
    mid_curv, hold = low_speed_action_curvature(mid_out, 0.0, -0.010, 3.0, lat_t, StockConstants.T_IDXS, StockPlan, 0.3)
    self.assertFalse(hold)
    self.assertAlmostEqual(mid_curv, -0.019, places=5)

  def test_sharp_turn_floor_and_high_speed_invariance(self):
    lat_t = 0.45
    # Active sharp turn at 3.3 m/s (w_speed=1, w_curv=1) -> full plan floor
    sharp = _make_output(action_curv=-0.070, v_ego=3.3, v_plan_end=3.3, plan_curv=-0.105)
    curv, _ = low_speed_action_curvature(sharp, 0.0, -0.070, 3.3, lat_t, StockConstants.T_IDXS, StockPlan, 0.3)
    self.assertAlmostEqual(curv, -0.105, places=5)

    # Mid-ramp & mid-fade: v_ego=5.0 (w_speed=0.5), plan=0.0425 (w_curv=0.5 -> w=0.25)
    mid = _make_output(action_curv=0.020, v_ego=5.0, v_plan_end=5.0, plan_curv=0.0425)
    curv_mid, _ = low_speed_action_curvature(mid, 0.0, 0.020, 5.0, lat_t, StockConstants.T_IDXS, StockPlan, 0.3)
    self.assertAlmostEqual(curv_mid, 0.020 + 0.25 * (0.0425 - 0.020), places=5)

    # Inactive on gentle, opposite-sign, stronger-action, or >= 5.5 m/s
    for v_ego, act_c, plan_c in ((4.0, 0.005, 0.030), (4.0, 0.020, -0.090), (4.0, -0.110, -0.080), (5.5, 0.0087, -0.19)):
      out = _make_output(action_curv=act_c, v_ego=v_ego, v_plan_end=v_ego, plan_curv=plan_c)
      got, hold = low_speed_action_curvature(out, 0.0, act_c, v_ego, lat_t, StockConstants.T_IDXS, StockPlan, 0.3)
      self.assertFalse(hold)
      self.assertAlmostEqual(got, act_c, places=6)

  def test_sharp_turn_floor_peak_envelope_ignores_noise_and_fades_on_turn_out(self):
    self.assertEqual(SHARP_TURN_UNWIND_BAND, 0.010)
    lat_t = 0.45

    # Steady sharp turn with +-5e-4 plan jitter keeps floor on every frame (no single-frame flip chatter)
    st_noise = LowSpeedHoldState()
    rng = np.random.default_rng(0)
    outs = []
    for _ in range(60):
      plan = -0.080 + float(rng.uniform(-5e-4, 5e-4))
      out = _make_output(action_curv=-0.050, v_ego=4.0, v_plan_end=4.0, plan_curv=plan)
      c, _ = low_speed_action_curvature(out, 0.0, -0.050, 4.0, lat_t, StockConstants.T_IDXS, StockPlan, 0.3, hold_state=st_noise)
      outs.append(c)
    self.assertLess(max(abs(c + 0.080) for c in outs), 1.5e-3)

    # Smooth fade on real turn-out (-0.080 -> -0.060 over 20 frames): no large 1-frame jump, converges to action (-0.050)
    st_fade = LowSpeedHoldState()
    prev = None
    for i in range(21):
      plan = -0.080 + 0.001 * i
      out = _make_output(action_curv=-0.050, v_ego=4.0, v_plan_end=4.0, plan_curv=plan)
      c, _ = low_speed_action_curvature(out, 0.0, -0.050, 4.0, lat_t, StockConstants.T_IDXS, StockPlan, 0.3, hold_state=st_fade)
      if prev is not None:
        self.assertLess(abs(c - prev), 0.012)
      prev = c
    self.assertAlmostEqual(prev, -0.050, places=5)

    # Turn-in -> steady apex -> sharp unwind (-0.080 -> -0.065) suppresses floor to pure action (-0.035)
    st_exit = LowSpeedHoldState()
    out_in = _make_output(action_curv=-0.050, v_ego=4.0, v_plan_end=4.0, plan_curv=-0.080)
    c_in, _ = low_speed_action_curvature(out_in, 0.0, -0.050, 4.0, lat_t, StockConstants.T_IDXS, StockPlan, 0.3, hold_state=st_exit)
    self.assertAlmostEqual(c_in, -0.080, places=5)
    out_exit = _make_output(action_curv=-0.035, v_ego=4.0, v_plan_end=4.0, plan_curv=-0.065)
    c_exit, _ = low_speed_action_curvature(out_exit, 0.0, -0.035, 4.0, lat_t, StockConstants.T_IDXS, StockPlan, 0.3, hold_state=st_exit)
    self.assertAlmostEqual(c_exit, -0.035, places=5)

    # High-speed (>= 5.5) and reset() clear plan_peak
    out_hi = _make_output(action_curv=-0.010, v_ego=5.5, v_plan_end=5.5, plan_curv=-0.010)
    low_speed_action_curvature(out_hi, 0.0, -0.010, 5.5, lat_t, StockConstants.T_IDXS, StockPlan, 0.3, hold_state=st_exit)
    self.assertIsNone(st_exit.plan_peak)

  def test_hold_within_wheels(self):
    self.assertEqual(LOW_SPEED_HOLD_MAX_SPEED, 1.5)
    # Held curvature follows unwound wheels in; never re-cranks wheels; wheels across center hold straight
    self.assertAlmostEqual(hold_within_wheels(0.1538, 0.0885), 0.0885)
    self.assertAlmostEqual(hold_within_wheels(0.0800, 0.1000), 0.0800)
    self.assertAlmostEqual(hold_within_wheels(-0.0800, -0.0500), -0.0500)
    self.assertEqual(hold_within_wheels(0.0800, -0.0100), 0.0)

  def test_mid_turn_stop_hold_schmitt_hysteresis_and_reset(self):
    lat_t = 0.45
    prev = _prev(-0.10)
    hold_state = LowSpeedHoldState()
    v2_state = _v2_state(lat_smooth=0.1)

    # Enter at v_plan_end <= 0.60 below 1.5 m/s (smoothing skipped), stay held in (0.60, 0.75), release at >= 0.75
    out_enter = _make_output(action_curv=0.0, v_ego=1.2, v_plan_end=0.58, plan_curv=0.01)
    out_band = _make_output(action_curv=-0.02, v_ego=1.2, v_plan_end=0.70, plan_curv=-0.04)
    out_release = _make_output(action_curv=-0.02, v_ego=1.2, v_plan_end=0.75, plan_curv=-0.02)

    s_enter = modeld.get_action_from_model(out_enter, prev, lat_t, 0.3, 1.2, low_speed_hold=hold_state)
    v_enter = modeld_v2.ModelState.get_action_from_model(v2_state, out_enter, prev, lat_t, 0.3, 1.2)  # type: ignore[arg-type]
    self.assertTrue(hold_state.holding)
    self.assertEqual(s_enter.desiredCurvature, prev.desiredCurvature)
    self.assertEqual(v_enter.desiredCurvature, prev.desiredCurvature)

    s_band = modeld.get_action_from_model(out_band, prev, lat_t, 0.3, 1.2, low_speed_hold=hold_state)
    v_band = modeld_v2.ModelState.get_action_from_model(v2_state, out_band, prev, lat_t, 0.3, 1.2)  # type: ignore[arg-type]
    self.assertEqual(s_band.desiredCurvature, prev.desiredCurvature)
    self.assertEqual(v_band.desiredCurvature, prev.desiredCurvature)

    # Disengage reset clears hysteresis and plan_peak so a value inside (0.60, 0.75) unlocks cleanly
    v2_state._bp_hold_state.plan_peak = -0.09
    reset_model_hold(v2_state)
    self.assertFalse(v2_state._bp_hold_state.holding)
    self.assertIsNone(v2_state._bp_hold_state.plan_peak)
    v_after_reset = modeld_v2.ModelState.get_action_from_model(v2_state, out_band, prev, lat_t, 0.3, 1.2)  # type: ignore[arg-type]
    self.assertNotEqual(v_after_reset.desiredCurvature, prev.desiredCurvature)

    # Disengage reset on a JoiningModelState-like wrapper clears both JetLink action hook and wrapped _small
    small_state = _v2_state(lat_smooth=0.1)
    big_hold = LowSpeedHoldState(holding=True, plan_peak=-0.08)
    small_state._bp_hold_state.holding = True
    small_state._bp_hold_state.plan_peak = -0.08
    def _big_action(*_args):
      return prev
    _big_action.reset_low_speed_hold = big_hold.reset  # type: ignore[attr-defined]
    joining_model = types.SimpleNamespace(_small=small_state, get_action_from_model=_big_action)
    reset_model_hold(joining_model)
    self.assertFalse(big_hold.holding)
    self.assertIsNone(big_hold.plan_peak)
    self.assertFalse(small_state._bp_hold_state.holding)
    self.assertIsNone(small_state._bp_hold_state.plan_peak)

    # Release at >= 0.75 without reset
    s_rel = modeld.get_action_from_model(out_release, prev, lat_t, 0.3, 1.2, low_speed_hold=hold_state)
    self.assertFalse(hold_state.holding)
    self.assertAlmostEqual(s_rel.desiredCurvature, -0.02, places=5)

    # Plan-only model and generation=None also hold; t_eval clamps to MIN_STABLE_DELAY; v_ego >= 1.5 never holds
    plan_only = _make_output(action_curv=0.0, v_ego=0.8, v_plan_end=0.29, plan_curv=0.03, include_action=False)
    self.assertEqual(modeld.get_action_from_model(plan_only, prev, lat_t, 0.3, 0.8, low_speed_hold=LowSpeedHoldState()).desiredCurvature,
                     prev.desiredCurvature)
    self.assertEqual(modeld_v2.ModelState.get_action_from_model(_v2_state(generation=None), out_enter, prev, lat_t, 0.3, 1.2).desiredCurvature,
                     prev.desiredCurvature)
    t_clamp = _make_output(action_curv=0.0, v_ego=0.9, v_plan_end=0.30, plan_curv=0.02, v_now=1.0, v_eval_t=MIN_STABLE_DELAY)
    self.assertEqual(modeld.get_action_from_model(t_clamp, prev, 0.1, 0.3, 0.9, low_speed_hold=LowSpeedHoldState()).desiredCurvature,
                     prev.desiredCurvature)
    self.assertFalse(low_speed_plan_should_hold(out_enter, 1.5, lat_t, StockConstants.T_IDXS, StockPlan, 0.3, was_holding=True))
    self.assertFalse(low_speed_plan_should_hold(out_enter, 2.8, lat_t, StockConstants.T_IDXS, StockPlan, 0.3, was_holding=True))

  def test_missing_plan_fallback_and_jetlink_with_blendful_parity(self):
    # Missing or malformed plan falls back to action_curvature without raising
    no_plan = _make_output(action_curv=0.02, v_ego=1.5, v_plan_end=1.5, plan_curv=-0.10, include_plan=False)
    self.assertEqual(low_speed_action_curvature(no_plan, -0.05, 0.02, 1.5, 0.45, StockConstants.T_IDXS, StockPlan, 0.3), (0.02, False))
    bad_plan = {'action': no_plan['action'], 'plan': np.zeros((1, 5, 15), dtype=np.float32)}
    self.assertEqual(low_speed_action_curvature(bad_plan, -0.05, 0.02, 1.5, 0.45, StockConstants.T_IDXS, StockPlan, 0.3), (0.02, False))

    # JetLink with_blendful matches modeld_v2 across turn, mid-turn hold (nonzero blendful), release, and high speed
    prev = _prev(-0.10)
    hold_state = LowSpeedHoldState()
    jl_action = jetlink_adapter.with_blendful(
      lambda out, p, lt, lng_t, v: modeld.get_action_from_model(out, p, lt, lng_t, v, low_speed_hold=hold_state),
      modeld.LAT_SMOOTH_SECONDS, modeld.MIN_LAT_CONTROL_SPEED, DT_MDL,
      should_hold=lambda *_args: hold_state.holding,
    )
    v2_state = _v2_state(lat_smooth=modeld.LAT_SMOOTH_SECONDS)
    for v_ego, v_plan_end, plan_c, act_c, bf_delta, expect_held in (
      (1.5, 1.8, -0.10, -0.01, 0.0, False),
      (0.8, 0.29, 0.03, 0.0, 0.004, True),
      (0.9, 0.68, 0.02, 0.0, 0.004, True),
      (0.41, 0.94, -0.08, -0.005, 0.0, False),
      (15.0, 15.0, -0.05, -0.01, 0.003, False),
    ):
      out = _make_output(action_curv=act_c, v_ego=v_ego, v_plan_end=v_plan_end, plan_curv=plan_c)
      got_jl = jl_action(out, prev, 0.45, 0.3, v_ego, lambda _c, d=bf_delta: d)
      got_v2 = modeld_v2.ModelState.get_action_from_model(v2_state, out, prev, 0.45, 0.3, v_ego, lambda _c, d=bf_delta: d)  # type: ignore[arg-type]
      self.assertAlmostEqual(got_jl.desiredCurvature, got_v2.desiredCurvature, places=6)
      if expect_held:
        self.assertEqual(got_jl.desiredCurvature, prev.desiredCurvature)


if __name__ == "__main__":
  unittest.main()
