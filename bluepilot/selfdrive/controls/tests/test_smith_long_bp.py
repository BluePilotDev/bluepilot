import math

from opendbc.car.ford.values import CAR
from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongControl

LIMITS = (-3.5, 2.0)


def _controller(model=CAR.FORD_EXPLORER_MK6, brand="ford", op_long=True):
  cp = car.CarParams.new_message(brand=brand, carFingerprint=model, openpilotLongitudinalControl=op_long, stopAccel=-2.)
  cp.longitudinalTuning.kiBP = [0., 0.3, 1.]
  cp.longitudinalTuning.kiV = [0., 0., 0.5]
  return LongControl(cp, custom.CarParamsSP.new_message())


class TestSmithLongBP(OpenpilotTestCase):
  def setup_method(self):
    self.cs = car.CarState.new_message(vEgo=20.)

  def test_opt_in(self):
    stock = _controller()
    self.assertAlmostEqual(stock.update(True, self.cs, -1.5, False, LIMITS), -1.5075)
    Params().put_bool("FordSmithLong", True, block=True)
    self.assertIsNone(stock._smith_long)
    self.assertIsNone(_controller(brand="toyota")._smith_long)
    self.assertIsNone(_controller(op_long=False)._smith_long)
    self.assertIsNotNone(_controller()._smith_long)

  def test_no_windup_with_matching_actuator_and_filter(self):
    Params().put_bool("FordSmithLong", True, block=True)
    for model, target, lag in ((CAR.FORD_EXPLORER_MK6, -2., 0.10), (CAR.FORD_F_150_MK14, 1., 0.25),
                               (CAR.FORD_F_150_LIGHTNING_MK1, 1., 0.15), (CAR.FORD_MUSTANG_MACH_E_MK1, 1., 0.15)):
      with self.subTest(model=model):
        control = _controller(model)
        measured = actual = 0.
        for _ in range(100):
          self.cs.aEgo = float(measured)
          command = control.update(True, self.cs, target, False, LIMITS)
          self.assertAlmostEqual(command, target)
          actual += (command - actual) * (1 - math.exp(-DT_CTRL / lag))
          measured += (actual - measured) * (1 - math.exp(-DT_CTRL / 0.05))

  def test_grade_and_reset(self):
    Params().put_bool("FordSmithLong", True, block=True)
    control = _controller()
    actual = measured = 0.
    for _ in range(1500):
      self.cs.aEgo = float(measured)
      command = control.update(True, self.cs, -1., False, LIMITS)
      actual += (command - actual) * (1 - math.exp(-DT_CTRL / 0.10))
      measured += (actual + 0.5 - measured) * (1 - math.exp(-DT_CTRL / 0.05))
    self.assertAlmostEqual(measured, -1., delta=0.02)
    self.assertAlmostEqual(control.pid.i, -0.5, delta=0.02)
    control.reset()
    self.cs.aEgo = 1.
    self.assertEqual(control.update(True, self.cs, 2.5, False, (-3.5, 1.)), 1.)
    self.assertEqual(control.pid.i, 0.)

  def test_braking_unwinds_positive_integral(self):
    Params().put_bool("FordSmithLong", True, block=True)
    for target, residual in ((-0.05, 0.48), (-0.20, 0.)):
      control = _controller()
      control.pid.i = 0.5
      control.update(True, self.cs, target, False, LIMITS)
      self.assertAlmostEqual(control.pid.i, residual)
    control = _controller()
    control.pid.i = 0.5
    self.assertLessEqual(control.update(True, self.cs, -0.1, False, LIMITS), 0.)

  def test_only_explorer_waits_for_standstill_release(self):
    Params().put_bool("FordSmithLong", True, block=True)
    self.cs.cruiseState.standstill = True
    explorer = _controller()
    self.assertEqual(explorer.update(True, self.cs, 0.5, False, LIMITS), 0.)
    self.assertLess(explorer.update(True, self.cs, 0.5, True, LIMITS), 0.)
    self.assertLess(_controller(CAR.FORD_F_150_MK14).update(True, self.cs, 0.5, False, LIMITS), 0.)
