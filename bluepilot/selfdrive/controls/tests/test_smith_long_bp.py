"""BluePilot: behavioral tests for opt-in FordSmithLong and LongControl hooks."""
import math
from types import SimpleNamespace
import unittest
from unittest import mock

from opendbc.car.structs import car
from openpilot.bluepilot.selfdrive.controls.smith_long_bp import (
  POS_INTEGRAL_BLEED_RATE,
  SMITH_LONG_PARAM,
  SMITH_TAU_BRAKE,
  SMITH_TAU_GAS,
  SMITH_TAU_GAS_EV,
  SMITH_TAU_KF,
  SmithLongModel,
  is_smith_long_enabled,
  smith_model_for_car,
)
from openpilot.cereal import custom
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState


def _make_cp(brand: str = "ford", openpilot_long: bool = True, fingerprint: str = "FORD_EXPLORER_MK6"):
  CP = car.CarParams.new_message()
  CP.brand = brand
  CP.carFingerprint = fingerprint
  CP.openpilotLongitudinalControl = openpilot_long
  CP.stopAccel = -2.0
  CP.longitudinalTuning.kiBP = [0.0, 0.3, 1.0]
  CP.longitudinalTuning.kiV = [0.0, 0.0, 0.5]
  CP_SP = custom.CarParamsSP.new_message()
  return CP, CP_SP


def _make_cs(a_ego: float = 0.0, v_ego: float = 20.0, brake_pressed: bool = False, standstill: bool = False):
  return SimpleNamespace(
    aEgo=float(a_ego),
    vEgo=float(v_ego),
    brakePressed=brake_pressed,
    cruiseState=SimpleNamespace(standstill=standstill),
  )


class _TwoPolePlant:
  """Matched 2-pole Ford actuator + wheel-speed KF plant for closed-loop LongControl tests."""

  def __init__(self, a_init: float = 0.0, tau_brake: float = SMITH_TAU_BRAKE,
               tau_gas: float = SMITH_TAU_GAS, tau_kf: float = SMITH_TAU_KF):
    self.a_act = float(a_init)
    self.a_ego = float(a_init)
    self.tau_brake = tau_brake
    self.tau_gas = tau_gas
    self.tau_kf = tau_kf

  def step(self, a_cmd: float, dt: float = DT_CTRL, disturbance: float = 0.0) -> float:
    tau_act = self.tau_brake if a_cmd < 0.0 else self.tau_gas
    alpha_act = 1.0 - math.exp(-dt / tau_act)
    alpha_kf = 1.0 - math.exp(-dt / self.tau_kf)
    self.a_act += (a_cmd - self.a_act) * alpha_act
    self.a_ego += ((self.a_act + disturbance) - self.a_ego) * alpha_kf
    return self.a_ego


class TestSmithLongBP(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    Params().put_bool(SMITH_LONG_PARAM, False)

  def test_off_by_default_and_gated_to_ford_op_long(self):
    self.assertFalse(is_smith_long_enabled())
    # Unknown param key fails closed
    bad_params = mock.Mock()
    bad_params.get_bool.side_effect = UnknownKeyName("missing")
    self.assertFalse(is_smith_long_enabled(bad_params))

    # Default OFF: LongControl runs stock path (even on Ford openpilot longitudinal)
    lc_off = LongControl(*_make_cp("ford", True))
    self.assertIsNone(lc_off._smith_long)

    # Toggle ON: active only for Ford with openpilot longitudinal
    Params().put_bool(SMITH_LONG_PARAM, True)
    self.assertIsNotNone(LongControl(*_make_cp("ford", True))._smith_long)
    self.assertIsNone(LongControl(*_make_cp("ford", False))._smith_long)
    self.assertIsNone(LongControl(*_make_cp("toyota", True))._smith_long)

  def test_tuned_constants_and_ev_vs_ice_tau_selection(self):
    self.assertEqual((SMITH_TAU_BRAKE, SMITH_TAU_GAS, SMITH_TAU_GAS_EV, SMITH_TAU_KF), (0.10, 0.25, 0.15, 0.05))
    self.assertEqual(POS_INTEGRAL_BLEED_RATE, 2.0)

    Params().put_bool(SMITH_LONG_PARAM, True)
    lc_ice = LongControl(*_make_cp("ford", True, "FORD_EXPLORER_MK6"))
    lc_f150 = LongControl(*_make_cp("ford", True, "FORD_F_150_MK14"))
    lc_ev = LongControl(*_make_cp("ford", True, "FORD_F_150_LIGHTNING_MK1"))
    lc_mache = LongControl(*_make_cp("ford", True, "FORD_MUSTANG_MACH_E_MK1"))
    lc_mache_15 = smith_model_for_car(_make_cp("ford", True, "FORD_MUSTANG_MACH_E_MK1_5")[0])
    assert lc_ice._smith_long is not None and lc_f150._smith_long is not None
    assert lc_ev._smith_long is not None and lc_mache._smith_long is not None
    self.assertEqual(lc_ice._smith_long.tau_gas, SMITH_TAU_GAS)
    self.assertEqual(lc_f150._smith_long.tau_gas, SMITH_TAU_GAS)
    self.assertEqual(lc_ev._smith_long.tau_gas, SMITH_TAU_GAS_EV)
    self.assertEqual(lc_mache._smith_long.tau_gas, SMITH_TAU_GAS_EV)
    self.assertEqual(lc_mache_15.tau_gas, SMITH_TAU_GAS_EV)

  def test_default_off_matches_stock_output_bit_for_bit(self):
    CP, CP_SP = _make_cp("ford", True)
    lc = LongControl(CP, CP_SP)
    out = lc.update(True, _make_cs(a_ego=0.0), -1.5, False, (-3.5, 2.0))
    # First frame error = -1.5 - 0.0; feedforward = -1.5; ki = 0.5 * DT_CTRL = 0.005 -> -1.5075
    self.assertAlmostEqual(out, -1.5 + 0.5 * DT_CTRL * (-1.5), places=6)

  def test_smith_reference_model_reduces_step_windup_and_preserves_grade_rejection(self):
    Params().put_bool(SMITH_LONG_PARAM, True)
    lc_smith = LongControl(*_make_cp("ford", True))
    Params().put_bool(SMITH_LONG_PARAM, False)
    lc_stock = LongControl(*_make_cp("ford", True))

    # Closed-loop -2.0 m/s^2 brake step on a matched 2-pole plant: near-zero windup vs stock
    plant_smith = _TwoPolePlant(a_init=0.0)
    plant_stock = _TwoPolePlant(a_init=0.0)
    max_abs_i_smith = 0.0
    max_abs_i_stock = 0.0
    for _ in range(300):
      u_smith = lc_smith.update(True, _make_cs(a_ego=plant_smith.a_ego), -2.0, False, (-4.0, 2.0))
      plant_smith.step(u_smith)
      max_abs_i_smith = max(max_abs_i_smith, abs(lc_smith.pid.i))
      u_stock = lc_stock.update(True, _make_cs(a_ego=plant_stock.a_ego), -2.0, False, (-4.0, 2.0))
      plant_stock.step(u_stock)
      max_abs_i_stock = max(max_abs_i_stock, abs(lc_stock.pid.i))
    self.assertLess(max_abs_i_smith, 0.02)
    self.assertGreater(max_abs_i_stock, 0.10)

    # Persistent downhill grade disturbance (+0.5 m/s^2) while braking at -1.0 m/s^2 is fully canceled
    Params().put_bool(SMITH_LONG_PARAM, True)
    lc_grade = LongControl(*_make_cp("ford", True))
    plant_grade = _TwoPolePlant(a_init=0.0)
    for _ in range(1500):
      u = lc_grade.update(True, _make_cs(a_ego=plant_grade.a_ego, v_ego=25.0), -1.0, False, (-4.0, 2.0))
      plant_grade.step(u, disturbance=0.5)
    self.assertAlmostEqual(lc_grade.pid.i, -0.5, delta=0.02)
    self.assertAlmostEqual(plant_grade.a_ego, -1.0, delta=0.02)

  def test_positive_integral_braking_drop_bleed_and_pos_limit(self):
    Params().put_bool(SMITH_LONG_PARAM, True)

    # 1. Immediate drop at a_target <= -0.20 (even when error >= 0) and output capped <= 0
    lc_firm = LongControl(*_make_cp("ford", True))
    lc_firm.update(True, _make_cs(a_ego=-0.5, v_ego=26.0), 0.5, False, (-4.0, 2.0))
    lc_firm.pid.i = 0.76
    out_firm = lc_firm.update(True, _make_cs(a_ego=-0.5, v_ego=26.0), -0.20, False, (-4.0, 2.0))
    self.assertLess(lc_firm.pid.i, 0.05)
    self.assertLessEqual(out_firm, 0.0)

    # 2. Immediate drop when a_target < 0 and error < 0 (car still accelerating above a_pred)
    lc_neg_err = LongControl(*_make_cp("ford", True))
    lc_neg_err.update(True, _make_cs(a_ego=0.2, v_ego=26.0), 0.5, False, (-4.0, 2.0))
    lc_neg_err.pid.i = 0.76
    lc_neg_err.update(True, _make_cs(a_ego=0.3, v_ego=26.0), -0.05, False, (-4.0, 2.0))
    self.assertLessEqual(lc_neg_err.pid.i, 0.0)

    # 3. Mild negative target (-0.05) with positive error bleeds at 2.0 m/s^2/s (not instant zero)
    lc_bleed = LongControl(*_make_cp("ford", True))
    lc_bleed.update(True, _make_cs(a_ego=-0.1, v_ego=26.0), 0.5, False, (-4.0, 2.0))
    lc_bleed.pid.i = 0.50
    lc_bleed.update(True, _make_cs(a_ego=-0.1, v_ego=26.0), -0.05, False, (-4.0, 2.0))
    self.assertAlmostEqual(lc_bleed.pid.i, 0.50 - POS_INTEGRAL_BLEED_RATE * DT_CTRL, delta=0.005)

    # 4. At a_target <= -0.10, pos_limit = 0.0 prevents positive output even while integral is bleeding
    lc_cap = LongControl(*_make_cp("ford", True))
    lc_cap.update(True, _make_cs(a_ego=-0.1, v_ego=26.0), 0.5, False, (-4.0, 2.0))
    lc_cap.pid.i = 0.76
    out_cap = lc_cap.update(True, _make_cs(a_ego=-0.1, v_ego=26.0), -0.10, False, (-4.0, 2.0))
    self.assertLessEqual(out_cap, 0.0)

    # 5. Positive target leaves positive integral alone
    lc_pos = LongControl(*_make_cp("ford", True))
    lc_pos.update(True, _make_cs(a_ego=0.2, v_ego=26.0), 0.5, False, (-4.0, 2.0))
    lc_pos.pid.i = 0.30
    lc_pos.update(True, _make_cs(a_ego=0.5, v_ego=26.0), 0.5, False, (-4.0, 2.0))
    self.assertGreater(lc_pos.pid.i, 0.29)

  def test_saturated_target_prevents_windup_and_non_finite_safe(self):
    m = SmithLongModel()
    # Target 2.5 clipped to accel_limits upper bound 1.0 -> a_pred converges to 1.0, not 2.5
    for _ in range(300):
      err = m.pid_error(2.5, 1.0, (-3.5, 1.0), DT_CTRL)
    self.assertAlmostEqual(err, 0.0, places=2)
    # Non-finite target / reset input never produces NaN
    m.reset(float("nan"))
    self.assertEqual(m.a_pred, 0.0)
    self.assertTrue(abs(m.update(float("inf"), DT_CTRL)) < 1e-9)

  def test_post_override_standstill_holds_zero_on_explorer_only_while_real_stop_ramps(self):
    Params().put_bool(SMITH_LONG_PARAM, True)
    lc = LongControl(*_make_cp("ford", True, "FORD_EXPLORER_MK6"))
    # Gas override ends while PCM still reports standstill and should_stop=False -> Explorer holds 0.0 m/s^2
    lc.update(False, _make_cs(standstill=True), 0.0, False, (-3.5, 2.0))
    for _ in range(20):
      out = lc.update(True, _make_cs(standstill=True), 0.5, False, (-3.5, 2.0))
      self.assertEqual(lc.long_control_state, LongCtrlState.stopping)
      self.assertEqual(out, 0.0)

    # Real stop request (should_stop=True) ramps negative toward stopAccel as upstream does
    out_stop = lc.update(True, _make_cs(standstill=True), -0.5, True, (-3.5, 2.0))
    self.assertLess(out_stop, 0.0)

    # Non-Explorer Ford (F-150) keeps stock stopping ramp even when should_stop=False & standstill=True
    lc_f150 = LongControl(*_make_cp("ford", True, "FORD_F_150_MK14"))
    lc_f150.update(False, _make_cs(standstill=True), 0.0, False, (-3.5, 2.0))
    for _ in range(36):
      out_f150 = lc_f150.update(True, _make_cs(standstill=True), 0.5, False, (-3.5, 2.0))
    self.assertLessEqual(out_f150, -0.35)


if __name__ == "__main__":
  unittest.main()
