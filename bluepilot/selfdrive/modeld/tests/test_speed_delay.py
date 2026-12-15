import unittest

from openpilot.bluepilot.selfdrive.modeld.speed_delay import resolve_speed_delay
from openpilot.cereal import log
from openpilot.common.constants import CV


class TestSpeedDelay(unittest.TestCase):
  def test_off_and_other_brands_leave_control_delay_live(self):
    for brand, enabled in (("ford", False), ("toyota", True)):
      msg = log.LateralDelay.new_message(status="estimated", lateralDelay=0.33)
      self.assertIsNone(resolve_speed_delay("FORD_EXPLORER_MK6", brand, enabled, 15., msg))

  def test_curves_interpolate_and_hold_the_endpoints(self):
    for car, cases in (("FORD_EXPLORER_MK6", ((5., 0.50), (16., 0.45), (100., 0.30))),
                       ("FORD_F_150_MK14", ((0., 0.46), (15., 0.42), (120., 0.22)))):
      for kph, expected in cases:
        with self.subTest(car=car, kph=kph):
          delay = resolve_speed_delay(car, "ford", True, kph * CV.KPH_TO_MS)
          assert delay is not None
          self.assertAlmostEqual(delay, expected)

  def test_other_fords_use_the_learned_delay_when_available(self):
    for status, learned, kph, expected in (("unestimated", 0.40, 10., 0.48), ("estimated", 0.24, 20., 0.38),
                                           ("estimated", 0.55, 5., 0.65), ("estimated", 0.10, 80., 0.15)):
      msg = log.LateralDelay.new_message(status=status, lateralDelay=learned)
      delay = resolve_speed_delay("FORD_MAVERICK_MK1", "ford", True, kph * CV.KPH_TO_MS, msg)
      assert delay is not None
      self.assertAlmostEqual(delay, expected)


if __name__ == "__main__":
  unittest.main()
