"""Behavioral tests for BPSpeedDelay curves, Ford hybrid fallback, and gating."""
import unittest
from types import SimpleNamespace

from openpilot.bluepilot.selfdrive.modeld.speed_delay import (
  FORD_HYBRID_HIGHWAY_SEED,
  MAX_SPEED_DELAY,
  MIN_SPEED_DELAY,
  hybrid_ford_lat_delay,
  resolve_speed_delay,
  speed_delay_table,
  supports_speed_delay,
)
from openpilot.cereal import log
from openpilot.common.constants import CV


class TestSpeedDelay(unittest.TestCase):
  def test_disabled_or_non_ford_returns_none(self):
    self.assertIsNone(speed_delay_table("FORD_EXPLORER_MK6", False))
    self.assertIsNone(resolve_speed_delay("FORD_F_150_MK14", "ford", False, 10.0))
    self.assertIsNone(resolve_speed_delay("TOYOTA_RAV4_TSS2", "toyota", True, 10.0))
    self.assertFalse(supports_speed_delay("TOYOTA_RAV4_TSS2", "toyota"))
    self.assertTrue(supports_speed_delay("FORD_MAVERICK_MK1", "ford"))

  def test_verified_stock_curves(self):
    # Explorer: flat below 12 km/h, midpoint interpolation at 16 km/h, flat above 28 km/h
    self.assertAlmostEqual(resolve_speed_delay("FORD_EXPLORER_MK6", "ford", True, 5 * CV.KPH_TO_MS), 0.50)
    self.assertAlmostEqual(resolve_speed_delay("FORD_EXPLORER_MK6", "ford", True, 16 * CV.KPH_TO_MS), 0.45)
    self.assertAlmostEqual(resolve_speed_delay("FORD_EXPLORER_MK6", "ford", True, 100 * CV.KPH_TO_MS), 0.30)
    # F-150: endpoints and midpoint interpolation
    self.assertAlmostEqual(resolve_speed_delay("FORD_F_150_MK14", "ford", True, 0.0), 0.46)
    self.assertAlmostEqual(resolve_speed_delay("FORD_F_150_MK14", "ford", True, 15 * CV.KPH_TO_MS), 0.42)
    self.assertAlmostEqual(resolve_speed_delay("FORD_F_150_MK14", "ford", True, 120 * CV.KPH_TO_MS), 0.22)

  def test_ford_hybrid_fallback_seed_anchor_and_clamps(self):
    # Unestimated/invalid lagd uses 0.26 s seed instead of lagd's 0.40 s default
    unestimated = SimpleNamespace(status=log.LateralDelay.Status.unestimated, lateralDelay=0.40)
    self.assertAlmostEqual(resolve_speed_delay("FORD_MAVERICK_MK1", "ford", True, 10 * CV.KPH_TO_MS, unestimated),
                           FORD_HYBRID_HIGHWAY_SEED + 0.22)
    self.assertAlmostEqual(resolve_speed_delay("FORD_MAVERICK_MK1", "ford", True, 80 * CV.KPH_TO_MS, None),
                           FORD_HYBRID_HIGHWAY_SEED)

    # Converged lagd anchors highway delay and clamps to [MIN_SPEED_DELAY, MAX_SPEED_DELAY]
    capnp_msg = log.LateralDelay.new_message(status=log.LateralDelay.Status.estimated, lateralDelay=0.24)
    self.assertAlmostEqual(resolve_speed_delay("LINCOLN_AVIATOR_MK2", "ford", True, 20 * CV.KPH_TO_MS, capnp_msg), 0.38)
    self.assertAlmostEqual(hybrid_ford_lat_delay(5 * CV.KPH_TO_MS, SimpleNamespace(status="estimated", lateralDelay=0.55)),
                           MAX_SPEED_DELAY)
    self.assertAlmostEqual(hybrid_ford_lat_delay(80 * CV.KPH_TO_MS, SimpleNamespace(status="estimated", lateralDelay=0.10)),
                           MIN_SPEED_DELAY)

  def test_off_and_other_brands_leave_control_delay_live(self):
    for brand, enabled in (("ford", False), ("toyota", True)):
      for delay in (0.33, 0.28):
        msg = log.LateralDelay.new_message(status="estimated", lateralDelay=delay)
        self.assertIsNone(resolve_speed_delay("FORD_EXPLORER_MK6", brand, enabled, 15.0, msg))


if __name__ == "__main__":
  unittest.main()
