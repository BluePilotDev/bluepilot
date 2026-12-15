import unittest

import numpy as np

from openpilot.bluepilot.jetlink_adapter import with_blendful
from openpilot.bluepilot.selfdrive.modeld.low_speed_curvature import LowSpeedHoldState
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_CURVATURE
from openpilot.selfdrive.modeld import modeld
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.sunnypilot.modeld_v2 import modeld as modeld_v2


def _output(v_ego, planned_speed, curvature, action=-0.01):
  plan = np.zeros((1, len(ModelConstants.T_IDXS), 15))
  plan[0, :, Plan.VELOCITY][:, 0] = planned_speed
  plan[0, :, Plan.ORIENTATION_RATE][:, 2] = curvature * planned_speed
  return {'plan': plan, 'action': np.array([[action * max(2.5, v_ego)**2, 0.]])}


class TestLowSpeedCurvature(unittest.TestCase):
  def setUp(self):
    self.prev = log.ModelDataV2.Action(desiredCurvature=-0.08)
    self.hold = LowSpeedHoldState()
    self.model = modeld_v2.ModelState.__new__(modeld_v2.ModelState)
    self.model.constants = modeld_v2.ModelConstants()
    self.model.generation = 12
    self.model.MIN_LAT_CONTROL_SPEED = modeld.MIN_LAT_CONTROL_SPEED
    self.model.LAT_SMOOTH_SECONDS = modeld.LAT_SMOOTH_SECONDS
    self.model.LONG_SMOOTH_SECONDS = modeld.LONG_SMOOTH_SECONDS

  def _curvature(self, speed, curvature, action=-0.01):
    output = _output(speed, speed, curvature, action)
    return modeld.get_action_from_model(output, self.prev, 0.45, 0.3, speed, self.hold).desiredCurvature

  def test_default_keeps_action(self):
    for get_action in (modeld.get_action_from_model, self.model.get_action_from_model):
      for speed, planned in ((1.5, 1.8), (0.8, 0.29)):
        output = _output(speed, planned, -0.10)
        self.assertAlmostEqual(get_action(output, self.prev, 0.45, 0.3, speed).desiredCurvature, -0.01)

  def test_plan_blend_and_limits(self):
    self.assertAlmostEqual(self._curvature(1.5, -0.5), -MAX_CURVATURE)
    self.assertAlmostEqual(self._curvature(3., -0.028), -0.019)
    self.assertAlmostEqual(self._curvature(3.3, -0.105), -0.105)
    self.assertAlmostEqual(self._curvature(5., 0.0425, 0.020), 0.025625)
    self.assertAlmostEqual(self._curvature(4., 0.1), -0.01)
    self.assertAlmostEqual(self._curvature(5.5, -0.1), -0.01)

  def test_turn_exit_ignores_jitter_then_fades(self):
    previous = -0.08
    for plan in [-0.0805, -0.0795, *np.linspace(-0.08, -0.06, 21)]:
      current = self._curvature(4., plan, -0.05)
      self.assertLess(abs(current - previous), 0.012)
      previous = current
    self.assertAlmostEqual(previous, -0.05)

  def test_release_and_disengagement(self):
    for active, planned, expected in ((True, 0.6, -0.05), (True, 0.7, -0.05), (True, 0.75, -0.04),
                                      (False, 0.5, -0.01), (True, 0.7, -0.04)):
      hold = self.hold.prepare(active, self.prev, -0.05, 1.2)
      result = modeld.get_action_from_model(_output(1.2, planned, -0.04), self.prev, 0.45, 0.3, 1.2, hold)
      self.assertAlmostEqual(result.desiredCurvature, expected)
    self.hold.prepare(True, self.prev, 0.01, 1.2)
    self.assertEqual(self.prev.desiredCurvature, 0.)

  def test_jetlink_and_modeld_v2_apply_blendful_only_outside_hold(self):
    jetlink = with_blendful(modeld.get_action_from_model, modeld.LAT_SMOOTH_SECONDS, modeld.MIN_LAT_CONTROL_SPEED, DT_MDL)
    for get_action in (jetlink, self.model.get_action_from_model):
      hold = LowSpeedHoldState()
      for planned, expected in ((0.5, -0.08), (0.7, -0.08), (1., -0.036)):
        output = _output(1.2, planned, -0.04)
        action = get_action(output, self.prev, 0.45, 0.3, 1.2, blendful=lambda _: 0.004, low_speed_hold=hold)
        self.assertAlmostEqual(action.desiredCurvature, expected)

  def test_missing_plan_falls_back_to_action(self):
    output = _output(1.5, 1.5, -0.10)
    del output['plan']
    self.assertAlmostEqual(modeld.get_action_from_model(output, self.prev, 0.45, 0.3, 1.5, self.hold).desiredCurvature, -0.01)


if __name__ == "__main__":
  unittest.main()
