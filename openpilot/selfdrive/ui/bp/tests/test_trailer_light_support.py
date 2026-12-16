"""The trailer side view on the turn signal (opendbc sunnypilot/car/ford/bluepilot/trailer_light.py): offered on the
F-150 Lightning only, and usable before any car is known."""
import unittest
from types import SimpleNamespace

from openpilot.selfdrive.ui.bp.lib.vehicle_support import trailer_light_supported


class TestTrailerLightSupport(unittest.TestCase):
  def test_lightning_only(self):
    self.assertTrue(trailer_light_supported(None))
    self.assertTrue(trailer_light_supported(SimpleNamespace(carFingerprint="")))
    self.assertTrue(trailer_light_supported(SimpleNamespace(carFingerprint="FORD_F_150_LIGHTNING_MK1")))
    for car in ("FORD_F_150_MK14", "FORD_MUSTANG_MACH_E_MK1", "FORD_EXPEDITION_MK4", "TOYOTA_RAV4"):
      self.assertFalse(trailer_light_supported(SimpleNamespace(carFingerprint=car)), car)


if __name__ == "__main__":
  unittest.main()
