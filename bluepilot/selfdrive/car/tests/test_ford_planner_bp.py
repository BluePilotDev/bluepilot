from types import SimpleNamespace as NS
from unittest import mock

from openpilot.bluepilot.selfdrive.car.ford_planner_bp import FordPlannerSPHelper, make_ford_planner_sp
from openpilot.cereal import custom
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.interfaces import _cleanup_unsupported_params

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource


class TestFordPlanner(OpenpilotTestCase):
  def test_non_ford_untouched(self):
    self.assertIsNone(make_ford_planner_sp(NS(brand="toyota"), NS()))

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

  def test_cruise_settings_across_modes(self):
    from opendbc.car import structs
    keys = {"IntelligentCruiseButtonManagement", "CustomAccIncrementsEnabled", "SmartCruiseControlVision", "SmartCruiseControlMap"}
    for brand, op_long, expected in (("ford", True, set()), ("ford", False, set()), ("toyota", False, keys)):
      with self.subTest(brand=brand, op_long=op_long):
        params = mock.Mock()
        params.get_bool.return_value = False
        cp = structs.CarParams.new_message(brand=brand, openpilotLongitudinalControl=op_long, steerControlType="angle")
        cp_sp = structs.CarParamsSP(intelligentCruiseButtonManagementAvailable=False, pcmCruiseSpeed=True)
        with mock.patch("openpilot.sunnypilot.selfdrive.car.interfaces.set_speed_limit_assist_availability") as sla:
          _cleanup_unsupported_params(cp, cp_sp, params)
        sla.assert_called_once_with(cp, cp_sp, params)
        removed = {call.args[0] for call in params.remove.call_args_list}
        self.assertEqual(removed & keys, expected)
