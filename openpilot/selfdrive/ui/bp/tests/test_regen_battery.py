import unittest
from types import SimpleNamespace as NS

from openpilot.selfdrive.ui.bp.lib.regen_battery import is_regen, regen_braking, regen_share


def _sm(car_state, alive=True, lamps=True, friction=False, regen=0.0, amps=None):
  msg = NS(brakeLightStatus=NS(dataAvailable=True, brakeLightsOn=lamps),
           longitudinal=NS(frictionBrake=friction, regenDecel=regen),
           hybridBattery=NS(dataAvailable=amps is not None, voltActual=380.0, ampsActual=amps or 0.0))

  class SM(dict):
    def __init__(self):
      super().__init__(carStateBP=msg, carState=car_state)
      self.alive, self.valid, self.recv_frame = {"carStateBP": alive}, {"carStateBP": True}, {"carStateBP": 10}

  return SM()


class TestRegenBraking(unittest.TestCase):
  def test_requests_and_the_pedal(self):
    self.assertFalse(is_regen(True, True, 1.0))
    self.assertTrue(is_regen(True, False, 0.8))
    self.assertTrue(is_regen(False, False, 0.8))
    self.assertFalse(is_regen(True, False, 0.0))
    self.assertFalse(is_regen(False, False, 0.1))

  def test_lift_off_is_regen_until_the_pedal_is_pressed(self):
    self.assertTrue(is_regen(True, False, 0.0, decel=1.5))
    self.assertFalse(is_regen(True, False, 0.0, pedal=True, decel=1.5))
    self.assertFalse(is_regen(True, True, 0.0, decel=1.5))
    self.assertFalse(is_regen(False, False, 0.0, decel=1.5))
    self.assertFalse(is_regen(True, False, 0.0, decel=0.1))

  def test_blended_braking_with_most_of_the_power_in_the_pack(self):
    self.assertTrue(is_regen(True, True, 0.0, decel=2.0, share=0.85))
    self.assertTrue(is_regen(True, False, 0.0, pedal=True, decel=2.0, share=0.85))
    self.assertFalse(is_regen(True, True, 0.0, decel=2.0, share=0.40))
    self.assertFalse(is_regen(True, False, 0.0, pedal=True, decel=2.0, share=0.59))

  def test_regen_share_is_pack_power_over_braking_power(self):
    share = regen_share(80.0, 2.0, 20.0)  # 92 kW of braking, 80 kW into the pack
    assert share is not None
    self.assertAlmostEqual(share, 80.0 / 92.0)
    self.assertIsNone(regen_share(80.0, 0.3, 20.0))
    self.assertIsNone(regen_share(80.0, 2.0, 2.0))
    self.assertEqual(regen_share(-5.0, 2.0, 20.0), 0.0)

  def test_from_the_messages(self):
    cs = NS(brakePressed=False, aEgo=-2.0, vEgo=20.0)
    self.assertTrue(regen_braking(_sm(cs), 5))
    self.assertTrue(regen_braking(_sm(cs, friction=True, amps=210.0), 5))
    self.assertFalse(regen_braking(_sm(cs, friction=True, amps=60.0), 5))
    self.assertFalse(regen_braking(_sm(cs, alive=False), 5))
    self.assertFalse(regen_braking(_sm(cs), 11))
