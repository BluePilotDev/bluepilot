"""Turn Signal Views, the trailer side view on the turn signal (opendbc sunnypilot/car/ford/bluepilot/trailer_light.py): offered on a
CAN FD Ford that isn't a 16-byte (TRON) one, the rule the car code sets its safety bit by, and before any car is known."""
import unittest
from types import SimpleNamespace

from openpilot.selfdrive.ui.bp.lib.vehicle_support import trailer_light_supported

try:
  from opendbc.car.ford.values import FordFlags
except ImportError:  # an empty opendbc_repo: everything counts as supported
  FordFlags = None


def car(brand, flags):
  return SimpleNamespace(brand=brand, carFingerprint="X", flags=int(flags))


@unittest.skipIf(FordFlags is None, "needs opendbc_repo")
class TestTrailerLightSupport(unittest.TestCase):
  def test_can_fd_fords_not_tron(self):
    assert FordFlags is not None
    self.assertTrue(trailer_light_supported(None))
    self.assertTrue(trailer_light_supported(car("ford", FordFlags.CANFD)))
    self.assertFalse(trailer_light_supported(car("ford", 0)))
    self.assertFalse(trailer_light_supported(car("ford", FordFlags.CANFD | FordFlags.TRON)))
    self.assertFalse(trailer_light_supported(car("toyota", FordFlags.CANFD)))


if __name__ == "__main__":
  unittest.main()
