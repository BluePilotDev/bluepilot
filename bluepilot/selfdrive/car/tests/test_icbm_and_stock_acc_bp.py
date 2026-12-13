"""BluePilot: behavioral tests for Ford hardened ICBM, stock-ACC planner inputs, and runtime param gating."""
from types import SimpleNamespace as NS
import unittest
from unittest import mock

from openpilot.bluepilot.selfdrive.car.icbm_bp import (
  BP_ICBM_STEP_FRAMES,
  FordIcbmBP,
  FordPlannerSPHelper,
  INACTIVE_TIMER,
  make_ford_icbm,
  make_ford_planner_sp,
)
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import (
  IntelligentCruiseButtonManagement,
)
from openpilot.sunnypilot.selfdrive.car.interfaces import _cleanup_unsupported_params

ICBMState = custom.IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState
LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource


class TestHardenedIcbmAndStockAccBP(OpenpilotTestCase):
  def test_non_ford_untouched(self):
    cp_toyota = NS(brand="toyota", openpilotLongitudinalControl=False)
    cp_sp = NS(pcmCruiseSpeed=False, intelligentCruiseButtonManagementAvailable=True)
    self.assertIsNone(make_ford_icbm(cp_toyota))
    self.assertIsNone(make_ford_planner_sp(cp_toyota, cp_sp))

  def test_ford_icbm_half_unit_hysteresis_and_zero_integer_bias(self):
    cp = NS(brand="ford")
    cp_sp = NS(pcmCruiseSpeed=False)
    icbm = IntelligentCruiseButtonManagement(cp, cp_sp)
    icbm.is_metric = False
    cs = NS(cruiseState=NS(speedCluster=60 * CV.MPH_TO_MS))

    # Exact integer target stays exact (no static offset)
    icbm.update_calculations(cs, NS(vTarget=60.0 * CV.MPH_TO_MS))
    self.assertEqual(icbm.v_target, 60)

    # Crossing 60.5 mph cleanly steps up to 61, then jitter down to 60.4 holds 61 (0.5 mph deadband)
    icbm.update_calculations(cs, NS(vTarget=60.8 * CV.MPH_TO_MS))
    self.assertEqual(icbm.v_target, 61)
    icbm.update_calculations(cs, NS(vTarget=60.4 * CV.MPH_TO_MS))
    self.assertEqual(icbm.v_target, 61)
    # Dropping past 60.25 clears the hysteresis band back to 60
    icbm.update_calculations(cs, NS(vTarget=60.1 * CV.MPH_TO_MS))
    self.assertEqual(icbm.v_target, 60)

  def test_ford_icbm_settle_reload_and_230ms_pulse_pacing(self):
    bp = FordIcbmBP()
    icbm = NS(state=ICBMState.holding, pre_active_timer=0)
    self.assertEqual(bp.post_state_machine(icbm, SendButtonState.none), SendButtonState.none)

    # holding -> preActive reloads full 0.4 s settle timer
    icbm.state = ICBMState.preActive
    bp.post_state_machine(icbm, SendButtonState.none)
    self.assertEqual(icbm.pre_active_timer, int(INACTIVE_TIMER / DT_CTRL))

    # Active button pulses emit once every 23 frames (230 ms coprime cadence)
    icbm.state = ICBMState.increasing
    emitted = [i for i in range(50) if bp.post_state_machine(icbm, SendButtonState.increase) == SendButtonState.increase]
    self.assertEqual(emitted, [0, BP_ICBM_STEP_FRAMES, 2 * BP_ICBM_STEP_FRAMES])

  def test_stock_acc_raw_inputs_and_runtime_scc_gating(self):
    # Stock ACC without ICBM (pcmCruiseSpeed=True): raw CS inputs used, SCC-V/M gated out
    helper_stock = FordPlannerSPHelper(NS(openpilotLongitudinalControl=False), NS(pcmCruiseSpeed=True))
    cs = NS(vEgo=25.0, aEgo=-0.4)
    self.assertEqual(helper_stock.resolve_inputs(cs, 18.0, 0.2), (25.0, -0.4))
    self.assertFalse(helper_stock.scc_available)
    targets = {
      LongitudinalPlanSource.cruise: (30.0, 0.0),
      LongitudinalPlanSource.sccVision: (20.0, -0.5),
      LongitudinalPlanSource.sccMap: (22.0, -0.3),
      LongitudinalPlanSource.speedLimitAssist: (28.0, 0.0),
    }
    helper_stock.filter_targets(targets)
    self.assertNotIn(LongitudinalPlanSource.sccVision, targets)
    self.assertNotIn(LongitudinalPlanSource.sccMap, targets)

    # Openpilot longitudinal: filtered inputs preserved, SCC-V/M available
    helper_op = FordPlannerSPHelper(NS(openpilotLongitudinalControl=True), NS(pcmCruiseSpeed=True))
    self.assertEqual(helper_op.resolve_inputs(cs, 18.0, 0.2), (18.0, 0.2))
    self.assertTrue(helper_op.scc_available)

  def test_ford_cleanup_preserves_user_params(self):
    from opendbc.car import structs
    params = mock.Mock()
    params.get_bool.return_value = False
    cp_ford = NS(brand="ford", openpilotLongitudinalControl=True, steerControlType=structs.CarParams.SteerControlType.angle)
    cp_sp = NS(intelligentCruiseButtonManagementAvailable=True, pcmCruiseSpeed=True)
    with mock.patch("openpilot.sunnypilot.selfdrive.car.interfaces.set_speed_limit_assist_availability") as mock_sla:
      _cleanup_unsupported_params(cp_ford, cp_sp, params)
    mock_sla.assert_called_once_with(cp_ford, cp_sp, params)
    removed = [call.args[0] for call in params.remove.call_args_list]
    for key in ("IntelligentCruiseButtonManagement", "CustomAccIncrementsEnabled",
                "SmartCruiseControlVision", "SmartCruiseControlMap"):
      self.assertNotIn(key, removed)


if __name__ == "__main__":
  unittest.main()
