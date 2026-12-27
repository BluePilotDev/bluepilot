"""tools/ford_yaw_health_check.py: the zero offset of the RCM yaw rate and what it does to classic steering's window."""
import importlib.util
import unittest
from pathlib import Path

import numpy as np

TOOL = Path(__file__).resolve().parents[3] / "tools" / "ford_yaw_health_check.py"
spec = importlib.util.spec_from_file_location("ford_yaw_health_check", TOOL)
check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(check)

OFFSET = -0.013  # rad/s, as measured on an Expedition


def drive(stopped_samples, offset=OFFSET, n=3000):
  """Speed and RCM yaw rate of a drive at 20 m/s weaving left and right, after standing still for some samples."""
  rng = np.random.default_rng(4)
  true_yaw = np.concatenate([np.zeros(stopped_samples), 0.05 * np.sin(np.arange(n) / 80.0) + 0.02])
  v = np.concatenate([np.zeros(stopped_samples), np.full(n, 20.0)])
  return v, true_yaw + offset + rng.normal(0.0, 0.0005, true_yaw.size)


class TestZeroOffset(unittest.TestCase):
  def test_standing_still_gives_the_offset(self):
    for offset in (OFFSET, 0.0048, 0.0):
      self.assertAlmostEqual(check.zero_offset(*drive(400, offset)), offset, places=3)

  def test_it_needs_two_seconds_standing_still(self):
    self.assertTrue(np.isnan(check.zero_offset(*drive(0))))
    self.assertTrue(np.isnan(check.zero_offset(*drive(check.MIN_OFFSET_SAMPLES - 1))))
    self.assertFalse(np.isnan(check.zero_offset(*drive(check.MIN_OFFSET_SAMPLES))))
    self.assertTrue('not measured' in check.offset_report(float('nan'))[0])

  def test_samples_with_no_reading_are_left_out(self):
    v, yaw = drive(400)
    yaw[:150] = np.nan
    self.assertAlmostEqual(check.zero_offset(v, yaw), OFFSET, places=3)

  def test_window_shift(self):
    # -0.013 rad/s at 10 m/s moves the measured curvature by 0.0013 1/m: 65% of the 0.002 window, either sign
    self.assertAlmostEqual(check.window_shift(OFFSET, 10.0), 0.65)
    self.assertAlmostEqual(check.window_shift(-OFFSET, 10.0), 0.65)
    self.assertAlmostEqual(check.window_shift(OFFSET, 30.0), 0.65 / 3)

  def test_report_names_the_side_that_loses_room(self):
    # the raw yaw rate is negative in a right turn: a negative offset costs left turn-ins, a positive one right
    left, right = check.offset_report(OFFSET), check.offset_report(0.0048)
    self.assertTrue('-0.0130 rad/s' in left[0])
    self.assertTrue('left turn-ins' in left[1])
    self.assertTrue('right turn-ins' in right[1])
    self.assertEqual(len(left), 2 + len(check.OFFSET_SPEEDS_MPH))
    self.assertTrue('20 mph:  73%' in left[2])


if __name__ == "__main__":
  unittest.main()
