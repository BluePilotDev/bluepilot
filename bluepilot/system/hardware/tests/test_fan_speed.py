"""The fan's least speed (fan_speed.py): hardwared runs the fan at the controller's speed or the least speed set under
the fan icon, whichever is faster, so the slider can add cooling and never take it away."""
import unittest

from openpilot.bluepilot.system.hardware import fan_speed
from openpilot.common.params import Params, ParamKeyFlag, ParamKeyType, UnknownKeyName


class FakeParams:
  def __init__(self, value=None, known: bool = True):
    self.value = value
    self.known = known
    self.writes: list = []

  def get(self, key):
    if not self.known:
      raise UnknownKeyName(key)
    return self.value

  def put(self, key, value):
    self.writes.append((key, value))
    self.value = value


class TestFanSpeed(unittest.TestCase):
  def test_the_least_speed_only_ever_raises_the_controllers(self):
    for desired, least, runs in ((40, 0, 40), (40, 70, 70), (85, 70, 85), (100, 100, 100), (0, 30, 30)):
      with self.subTest(desired=desired, least=least):
        self.assertEqual(fan_speed.at_least(FakeParams(least), desired), runs)

  def test_unset_unreadable_or_unknown_is_automatic(self):
    for params in (FakeParams(None), FakeParams("fast"), FakeParams(50, known=False)):
      self.assertEqual(fan_speed.read(params), 0)
      self.assertEqual(fan_speed.at_least(params, 35), 35)

  def test_values_land_on_the_sliders_steps_inside_0_to_100(self):
    for given, kept in ((-20, 0), (0, 0), (2, 0), (3, 5), (62, 60), (63, 65), (100, 100), (180, 100)):
      self.assertEqual(fan_speed.clamp(given), kept)
    self.assertEqual(fan_speed.read(FakeParams(250)), 100)

  def test_write_saves_the_stepped_value(self):
    params = FakeParams()
    self.assertEqual(fan_speed.write(params, 57.4), 55)
    self.assertEqual(params.writes, [(fan_speed.MIN_SPEED, 55)])

  def test_the_key_is_a_persistent_int_defaulting_to_automatic_and_not_backed_up(self):
    params = Params()
    self.assertEqual(params.get_type(fan_speed.MIN_SPEED), ParamKeyType.INT)
    self.assertEqual(params.get_default_value(fan_speed.MIN_SPEED), 0)
    key = fan_speed.MIN_SPEED.encode()  # all_keys gives bytes for a flag
    self.assertTrue(key in params.all_keys(ParamKeyFlag.PERSISTENT))
    # device state, not a setting: a restore onto another comma should not bring a loud fan with it
    self.assertFalse(key in params.all_keys(ParamKeyFlag.BACKUP))


if __name__ == "__main__":
  unittest.main()
