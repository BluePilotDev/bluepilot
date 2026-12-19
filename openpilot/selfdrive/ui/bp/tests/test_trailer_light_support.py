"""Turn Signal Views, the trailer side view on the turn signal (opendbc sunnypilot/car/ford/bluepilot/trailer_light.py): offered by
the rule the car code sets its safety bit by (a CAN FD Ford that isn't a 16-byte (TRON) one, in TRAILER_LIGHT_CARS, with an
automatic), and before any car is known."""
import json
import unittest
from pathlib import Path
from types import SimpleNamespace

from openpilot.selfdrive.ui.bp.lib.vehicle_support import trailer_light_supported

try:
  from opendbc.car.ford.values import FordFlags
except ImportError:  # an empty opendbc_repo: everything counts as supported
  FordFlags = None


def car(brand, flags, fingerprint="FORD_F_150_LIGHTNING_MK1", transmission="automatic"):
  return SimpleNamespace(brand=brand, carFingerprint=fingerprint, flags=int(flags), transmissionType=transmission)


@unittest.skipIf(FordFlags is None, "needs opendbc_repo")
class TestTrailerLightSupport(unittest.TestCase):
  def test_can_fd_fords_not_tron(self):
    assert FordFlags is not None
    self.assertTrue(trailer_light_supported(None))
    self.assertTrue(trailer_light_supported(car("ford", FordFlags.CANFD)))
    self.assertFalse(trailer_light_supported(car("ford", 0)))
    self.assertFalse(trailer_light_supported(car("ford", FordFlags.CANFD | FordFlags.TRON)))
    self.assertFalse(trailer_light_supported(car("toyota", FordFlags.CANFD)))

  def test_only_fords_that_send_the_frames(self):
    # the panda checks 0x443, 0x227 and 0x5A with the bit: the Mach-E and the 2023+ Escape send no 0x443, a manual no 0x5A
    assert FordFlags is not None
    for fingerprint in ("FORD_F_150_MK14", "FORD_F_150_LIGHTNING_MK1", "FORD_RANGER_MK2"):
      self.assertTrue(trailer_light_supported(car("ford", FordFlags.CANFD, fingerprint)), fingerprint)
    for fingerprint in ("FORD_MUSTANG_MACH_E_MK1", "FORD_ESCAPE_MK4_5"):
      self.assertFalse(trailer_light_supported(car("ford", FordFlags.CANFD, fingerprint)), fingerprint)
    self.assertFalse(trailer_light_supported(car("ford", FordFlags.CANFD, "FORD_RANGER_MK2", "manual")))


def _sunnylink_item(node, key):
  if isinstance(node, dict):
    if node.get("key") == key:
      return node
    node = list(node.values())
  if isinstance(node, list):
    for child in node:
      found = _sunnylink_item(child, key)
      if found is not None:
        return found
  return None


class TestTrailerLightOffroadOnly(unittest.TestCase):
  def test_sunnylink_offroad_only(self):
    # read at car start: a change mid-drive would do nothing until the next start, so it can't be made then
    schema = json.loads((Path(__file__).parents[4] / "sunnypilot/sunnylink/settings_ui.json").read_text())
    item = _sunnylink_item(schema, "BPTrailerLightSideView")
    self.assertIsNotNone(item)
    self.assertTrue(any(rule == {"type": "offroad_only"} for rule in item["enablement"]))
    self.assertTrue(item["needs_onroad_cycle"])


if __name__ == "__main__":
  unittest.main()
