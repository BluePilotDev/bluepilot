"""Behavioral tests for BPSpeedDelay curves, Ford hybrid fallback, and LatDelayBP caching."""
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.car.structs import car
from openpilot.bluepilot.selfdrive.controls import lat_delay_bp
from openpilot.bluepilot.selfdrive.controls.lat_delay_bp import LatDelayBP
from openpilot.bluepilot.selfdrive.modeld.speed_delay import (
  FORD_HYBRID_HIGHWAY_SEED,
  MAX_SPEED_DELAY,
  MIN_SPEED_DELAY,
  hybrid_ford_lat_delay,
  resolve_speed_delay,
  speed_delay_table,
  supports_speed_delay,
)
from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls import controlsd_ext
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt


class _CountingParams:
  def __init__(self, values: dict):
    self.values = dict(values)
    self.reads = 0

  def get_bool(self, key: str) -> bool:
    self.reads += 1
    return bool(self.values.get(key, False))

  def get(self, key: str, return_default: bool = False):
    self.reads += 1
    if key in self.values:
      return self.values[key]
    return (True if key == "LagdToggle" else 0.2) if return_default else None


def _make_controls_ext(fingerprint="FORD_F_150_MK14", brand="ford", *, bp_speed_delay=False,
                       lagd_toggle: bool | None = True, lagd_value_cache=0.28):
  ext = ControlsExt.__new__(ControlsExt)
  ext.CP = car.CarParams.new_message(carFingerprint=fingerprint, brand=brand, steerControlType="angle")
  ext.CP_SP = custom.CarParamsSP.new_message()
  init_vals: dict = {"BPSpeedDelay": bp_speed_delay, "LagdValueCache": lagd_value_cache}
  if lagd_toggle is not None:
    init_vals["LagdToggle"] = lagd_toggle
  params = _CountingParams(init_vals)
  ext.params = params
  ext._param_update_time = 100.0
  ext.blinker_pause_lateral = SimpleNamespace(get_params=mock.Mock())
  ext.lat_delay = lagd_value_cache
  ext._bp_lat_delay = LatDelayBP(ext.CP, params, lagd_value_cache)  # type: ignore[arg-type]
  params.reads = 0
  return ext, params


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

  def test_lat_delay_bp_precedence_timer_refresh_and_non_bp_passthrough(self):
    sm = {"lateralDelay": log.LateralDelay.new_message(status="estimated", lateralDelay=0.33)}

    # 1. BPSpeedDelay overrides both LagdToggle=True and False with zero per-frame disk reads
    ext, params = _make_controls_ext("FORD_F_150_MK14", "ford", bp_speed_delay=True, lagd_toggle=False, lagd_value_cache=0.19)
    with mock.patch.object(lat_delay_bp, "is_bluepilot", return_value=True):
      self.assertAlmostEqual(ext._bp_lat_delay.lat_delay(sm, 20 * CV.KPH_TO_MS), 0.38)
      self.assertAlmostEqual(ext._bp_lat_delay.lat_delay(sm, 100 * CV.KPH_TO_MS), 0.22)
    self.assertEqual(params.reads, 0)

    # 2. LagdToggle=True/unset follows live lateralDelay with zero disk reads
    ext_live, params_live = _make_controls_ext(bp_speed_delay=False, lagd_toggle=None, lagd_value_cache=0.19)
    with mock.patch.object(lat_delay_bp, "is_bluepilot", return_value=True):
      self.assertAlmostEqual(ext_live._bp_lat_delay.lat_delay(sm, 15.0), 0.33)
    self.assertEqual(params_live.reads, 0)

    # 3. LagdToggle=False serves cached LagdValueCache and refreshes only on PARAMS_UPDATE_PERIOD
    ext_c, params_c = _make_controls_ext(bp_speed_delay=False, lagd_toggle=False, lagd_value_cache=0.28)
    with mock.patch.object(lat_delay_bp, "is_bluepilot", return_value=True):
      params_c.values["LagdValueCache"] = 0.31
      with mock.patch.object(controlsd_ext.time, "monotonic", return_value=100.0 + PARAMS_UPDATE_PERIOD - 0.1):
        ext_c.get_params_sp(sm)
      self.assertEqual(params_c.reads, 0)
      self.assertAlmostEqual(ext_c._bp_lat_delay.lat_delay(sm, 15.0), 0.28)

      with mock.patch.object(controlsd_ext.time, "monotonic", return_value=100.0 + PARAMS_UPDATE_PERIOD + 0.1):
        ext_c.get_params_sp(sm)
      self.assertGreater(params_c.reads, 0)
      self.assertAlmostEqual(ext_c._bp_lat_delay.lat_delay(sm, 15.0), 0.31)

    # 4. Non-BluePilot passes through raw live lateralDelay
    with mock.patch.object(lat_delay_bp, "is_bluepilot", return_value=False):
      self.assertAlmostEqual(ext._bp_lat_delay.lat_delay(sm, 20 * CV.KPH_TO_MS), 0.33)


if __name__ == "__main__":
  unittest.main()
