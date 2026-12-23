"""BluePilot: at night a Ford's screen follows the dash brightness (bp/lib/cabin_brightness.py)."""
import unittest
from types import SimpleNamespace as NS

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.ui.bp.lib.cabin_brightness import NIGHT_MAX, CabinBrightness, night_brightness
from openpilot.selfdrive.ui.bp.lib.vehicle_support import cabin_brightness_supported

FLOOR = 30.0
AUTO = 55.0  # what the comma's light sensor asked for


class FakeParams:
  def __init__(self, on: bool):
    self.on = on

  def get_bool(self, key):
    assert key == "BPCabinBrightness"
    return self.on


class FakeSM:
  def __init__(self, level=4, day_night=2, available=True, alive=True):
    self.msg = messaging.new_message("carStateBP")
    lit = self.msg.carStateBP.illumination
    lit.dataAvailable, lit.dimmingLevel, lit.dayNight = available, level, day_night
    self.data = {"carStateBP": self.msg.carStateBP}
    self.alive = {"carStateBP": alive}

  def __getitem__(self, key):
    return self.data[key]


def _ui_state(brand="ford", **sm):
  return NS(CP=None if brand is None else NS(brand=brand), sm=FakeSM(**sm))


def _apply(ui_state, on=True):
  cabin = CabinBrightness(FakeParams(on))
  return cabin.apply(ui_state, AUTO, FLOOR, now=0.0)


class TestNightBrightness(unittest.TestCase):
  def test_night_levels_run_from_the_floor_to_the_max(self):
    self.assertEqual(night_brightness(1, FLOOR), FLOOR)
    self.assertEqual(night_brightness(12, FLOOR), NIGHT_MAX)
    levels = [night_brightness(n, FLOOR) or 0.0 for n in range(1, 13)]
    self.assertEqual(levels, sorted(levels))
    self.assertEqual(len(set(levels)), 12)

  def test_other_levels_have_none(self):
    for level in (0, 13, 18, 254, 255):  # off, Day_1, Day_6, unknown, invalid
      self.assertIsNone(night_brightness(level, FLOOR), level)

  def test_a_floor_above_the_max_holds(self):
    self.assertEqual(night_brightness(12, 80.0), 80.0)


class TestApply(unittest.TestCase):
  def test_night_follows_the_dash(self):
    self.assertEqual(_apply(_ui_state(level=4)), night_brightness(4, FLOOR))

  def test_day_keeps_the_comma_auto_level(self):
    self.assertEqual(_apply(_ui_state(level=18, day_night=1)), AUTO)  # Day_6, as logged on a 2025 F-150

  def test_off_keeps_auto(self):
    self.assertEqual(_apply(_ui_state(), on=False), AUTO)

  def test_not_a_ford_keeps_auto(self):
    self.assertEqual(_apply(_ui_state(brand="toyota")), AUTO)
    self.assertEqual(_apply(_ui_state(brand=None)), AUTO)

  def test_no_data_keeps_auto(self):
    self.assertEqual(_apply(_ui_state(available=False)), AUTO)
    self.assertEqual(_apply(_ui_state(alive=False)), AUTO)

  def test_night_with_an_off_level_keeps_auto(self):
    self.assertEqual(_apply(_ui_state(level=0)), AUTO)


class TestSetting(unittest.TestCase):
  def test_on_by_default(self):
    with OpenpilotPrefix():
      params = Params()
      self.assertIs(params.get_default_value("BPCabinBrightness"), True)  # the manager writes it at start-up

  def test_fords_only(self):
    self.assertTrue(cabin_brightness_supported(None))  # no car known yet
    self.assertTrue(cabin_brightness_supported(NS(brand="ford")))
    self.assertFalse(cabin_brightness_supported(NS(brand="toyota")))

  def test_in_the_settings_panels(self):
    import inspect
    from openpilot.selfdrive.ui.bp.layouts.settings import bluepilot
    from openpilot.selfdrive.ui.bp.mici.layouts.settings import vehicle_mici
    src = inspect.getsource(bluepilot.BluePilotLayout)
    for code in ('("BPCabinBrightness", self._cabin_brightness)', 'self._toggle_callback(state, "BPCabinBrightness")'):
      self.assertTrue(code in src, code)
    self.assertTrue('("BPCabinBrightness", self.cabin_brightness)' in inspect.getsource(vehicle_mici))


if __name__ == "__main__":
  unittest.main()
