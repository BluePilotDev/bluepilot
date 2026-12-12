import unittest
from types import SimpleNamespace

from bluepilot.system.bluetooth import device_health


class TestPandaHealth(unittest.TestCase):
  def test_voltage_and_current_are_volts_and_amps(self):
    panda = SimpleNamespace(voltage=4829, current=1250)
    entry = device_health._panda(panda)
    self.assertEqual(entry["voltage"], 4.83)
    self.assertEqual(entry["current"], 1.25)

  def test_missing_readings_stay_empty(self):
    entry = device_health._panda(SimpleNamespace())
    self.assertIsNone(entry["voltage"])
    self.assertIsNone(entry["current"])


if __name__ == "__main__":
  unittest.main()
