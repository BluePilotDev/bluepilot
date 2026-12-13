"""BluePilot: behavioral tests for opt-in FordSmithLong and LongControl hooks."""
from types import SimpleNamespace
import unittest
from unittest import mock

from opendbc.car.structs import car
from openpilot.bluepilot.selfdrive.controls.smith_long_bp import (
  SMITH_LONG_PARAM,
  SmithLongModel,
  is_smith_long_enabled,
)
from openpilot.cereal import custom
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState


def _make_cp(brand: str = "ford", openpilot_long: bool = True):
  CP = car.CarParams.new_message()
  CP.brand = brand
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

  def test_default_off_matches_stock_output_bit_for_bit(self):
    CP, CP_SP = _make_cp("ford", True)
    lc = LongControl(CP, CP_SP)
    out = lc.update(True, _make_cs(a_ego=0.0), -1.5, False, (-3.5, 2.0))
    # First frame error = -1.5 - 0.0; feedforward = -1.5; ki = 0.5 * DT_CTRL = 0.005 -> -1.5075
    self.assertAlmostEqual(out, -1.5 + 0.5 * DT_CTRL * (-1.5), places=6)

  def test_smith_reference_model_reduces_step_windup_and_preserves_grade_rejection(self):
    Params().put_bool(SMITH_LONG_PARAM, True)
    lc = LongControl(*_make_cp("ford", True))

    # Engage from coasting at aEgo=0.0 into a -1.5 m/s^2 brake step: feedforward fires immediately,
    # while a_pred lags near 0 so frame-0 integral windup is near zero (<< stock -0.0075).
    out0 = lc.update(True, _make_cs(a_ego=0.0), -1.5, False, (-3.5, 2.0))
    self.assertAlmostEqual(out0, -1.5, places=2)
    self.assertGreater(lc.pid.i, -0.001)

    # Persistent disturbance (grade holding aEgo = 0.0 while target = 1.0 m/s^2): integrator builds steadily
    for _ in range(100):
      lc.update(True, _make_cs(a_ego=0.0), 1.0, False, (-3.5, 2.0))
    self.assertGreater(lc.pid.i, 0.25)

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

  def test_post_override_standstill_holds_zero_while_real_stop_ramps(self):
    Params().put_bool(SMITH_LONG_PARAM, True)
    lc = LongControl(*_make_cp("ford", True))
    # Gas override ends while PCM still reports standstill and should_stop=False -> hold 0.0 m/s^2
    lc.update(False, _make_cs(standstill=True), 0.0, False, (-3.5, 2.0))
    for _ in range(20):
      out = lc.update(True, _make_cs(standstill=True), 0.5, False, (-3.5, 2.0))
      self.assertEqual(lc.long_control_state, LongCtrlState.stopping)
      self.assertEqual(out, 0.0)

    # Real stop request (should_stop=True) ramps negative toward stopAccel as upstream does
    out_stop = lc.update(True, _make_cs(standstill=True), -0.5, True, (-3.5, 2.0))
    self.assertLess(out_stop, 0.0)


if __name__ == "__main__":
  unittest.main()
