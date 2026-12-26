"""Ford ICBM target and timing tests."""
from types import SimpleNamespace as NS
import unittest

from opendbc.car import structs

from openpilot.bluepilot.selfdrive.car.icbm_bp import (
  BP_ICBM_STEP_FRAMES,
  FordIcbmBP,
  INACTIVE_TIMER,
  make_ford_icbm,
)
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import (
  IntelligentCruiseButtonManagement,
)

ICBMState = custom.IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState


class TestFordIcbmBP(OpenpilotTestCase):
  def test_non_ford_untouched(self):
    cp_toyota = NS(brand="toyota", openpilotLongitudinalControl=False)
    self.assertIsNone(make_ford_icbm(cp_toyota))

  def test_ford_icbm_half_unit_hysteresis_and_zero_integer_bias(self):
    cp = structs.CarParams(brand="ford")
    cp_sp = structs.CarParamsSP(pcmCruiseSpeed=False)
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


if __name__ == "__main__":
  unittest.main()
