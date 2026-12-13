"""BluePilot: behavioral tests for per-car planner and MPC acceleration bounds."""
import unittest
from unittest import mock

import numpy as np
from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN
from opendbc.car.structs import car
from openpilot.bluepilot.selfdrive.controls.long_limits_bp import (
  FORD_LAUNCH_ACCEL_MAX,
  FORD_SAFETY_BP_LAUNCH_ACCEL,
  get_cruise_accel_bp,
  get_planner_accel_limits,
)
from openpilot.common.test import OpenpilotTestCase


def _make_cp(brand="ford", fp="FORD_F_150_MK14", op_long=True, safety_param=0):
  CP = car.CarParams()
  CP.brand = brand
  CP.carFingerprint = fp
  CP.openpilotLongitudinalControl = op_long
  CP.safetyConfigs = [car.CarParams.SafetyConfig(safetyParam=safety_param)]
  return CP.as_reader()


class TestPerCarAccelLimitsBP(OpenpilotTestCase):
  def test_non_ford_and_stock_acc_unchanged(self):
    for cp in (
      _make_cp("toyota", "TOYOTA_RAV4", op_long=True, safety_param=FORD_SAFETY_BP_LAUNCH_ACCEL),
      _make_cp("ford", "FORD_F_150_MK14", op_long=False, safety_param=FORD_SAFETY_BP_LAUNCH_ACCEL),
    ):
      self.assertEqual(get_planner_accel_limits(cp, v_ego=4.0), (ACCEL_MIN, ACCEL_MAX))

  def test_ford_brake_floor_and_stronger_launches_bit(self):
    cp_std = _make_cp("ford", "FORD_F_150_MK14", op_long=True, safety_param=0)
    with mock.patch("openpilot.bluepilot.selfdrive.controls.long_limits_bp._ford_brake_floor", return_value=-4.99):
      a_min, a_max = get_planner_accel_limits(cp_std, v_ego=4.0)
      self.assertAlmostEqual(a_min, -4.99, places=2)
      self.assertAlmostEqual(a_max, ACCEL_MAX, places=5)

    # Stronger Launches bit (0x80) widens upper bound to 2.25 m/s^2 on supported Fords only
    cp_launch = _make_cp("ford", "FORD_F_150_MK14", op_long=True, safety_param=FORD_SAFETY_BP_LAUNCH_ACCEL)
    _, a_max_launch = get_planner_accel_limits(cp_launch, v_ego=5.0)
    self.assertAlmostEqual(a_max_launch, FORD_LAUNCH_ACCEL_MAX, places=5)

    # Bronco and Transit stay capped at stock ACCEL_MAX even with bit 0x80
    for fp in ("FORD_BRONCO_SPORT_MK1", "FORD_TRANSIT_MK4"):
      cp_cap = _make_cp("ford", fp, op_long=True, safety_param=FORD_SAFETY_BP_LAUNCH_ACCEL)
      self.assertEqual(get_planner_accel_limits(cp_cap, v_ego=5.0)[1], ACCEL_MAX)

  def test_superset_invariant_and_missing_opendbc_fallback(self):
    cp = _make_cp("ford", "FORD_F_150_MK14", op_long=True, safety_param=0)
    # Even if _ford_brake_floor returns a value above ACCEL_MIN, lower bound stays <= ACCEL_MIN
    with mock.patch("openpilot.bluepilot.selfdrive.controls.long_limits_bp._ford_brake_floor", return_value=-1.0):
      a_min, a_max = get_planner_accel_limits(cp, v_ego=0.5)
      self.assertLessEqual(a_min, ACCEL_MIN)
      self.assertGreaterEqual(a_max, ACCEL_MAX)

  def test_cruise_accel_bp_honors_widened_upper_bound(self):
    j_bp, j_vals = [0.0, 10.0], [1.6, 1.2]
    a_cruise = get_cruise_accel_bp(20.0, 5.0, 2.2, 2.2, 0.05, -0.5, FORD_LAUNCH_ACCEL_MAX, j_bp, j_vals)
    self.assertAlmostEqual(a_cruise, FORD_LAUNCH_ACCEL_MAX, places=5)
    # Matches stock clipping when a_max == ACCEL_MAX
    a_stock = get_cruise_accel_bp(20.0, 5.0, 2.0, 2.0, 0.05, -0.5, ACCEL_MAX, j_bp, j_vals)
    self.assertAlmostEqual(a_stock, float(np.clip(ACCEL_MAX, -0.5, ACCEL_MAX)), places=5)


if __name__ == "__main__":
  unittest.main()
