"""Unit tests for JetLink low-voltage-only host shutdown gating."""
from __future__ import annotations

import ast
import unittest
from pathlib import Path
from unittest.mock import patch

from openpilot.bluepilot.system.hardware.jetlink_shutdown import (
  JETLINK_SHUTDOWN_CAP_S,
  LOW_VOLTAGE_MIN_OFFROAD_S,
  LOW_VOLTAGE_SHUTDOWN_MV,
  JetlinkShutdown,
  is_low_voltage_shutdown,
)

REPO_ROOT = Path(__file__).resolve().parents[4]


def _read_power_monitoring_constants() -> dict[str, float]:
  source = (REPO_ROOT / "openpilot/system/hardware/power_monitoring.py").read_text()
  tree = ast.parse(source)
  constants: dict[str, float] = {}
  for node in tree.body:
    if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
      name = node.targets[0].id
      if name in ("VBATT_PAUSE_CHARGING", "VOLTAGE_SHUTDOWN_MIN_OFFROAD_TIME_S"):
        constants[name] = float(ast.literal_eval(node.value))
  return constants


class TestJetlinkShutdown(unittest.TestCase):
  def test_routine_offroad_shutdown_does_not_wake_or_poweroff_host(self):
    t = [100.0]
    js = JetlinkShutdown(clock=lambda: t[0])
    with patch("openpilot.bluepilot.system.hardware.jetlink_shutdown.jetlink_adapter.shutdown_step") as step_mock:
      # Routine 30 Wh / MaxTimeOffroad shutdown on a healthy 12.36 V battery -> comma shuts down without waking host
      self.assertTrue(js.step(True, "offroad since 0", power_off_host=False))
      step_mock.assert_not_called()
      self.assertFalse(js.waiting)

  def test_low_voltage_shutdown_powers_off_host_and_respects_cap(self):
    t = [100.0]
    js = JetlinkShutdown(clock=lambda: t[0])
    with patch("openpilot.bluepilot.system.hardware.jetlink_shutdown.jetlink_adapter.shutdown_step", return_value=False) as step_mock:
      self.assertFalse(js.step(True, "low voltage", power_off_host=True))
      self.assertTrue(js.waiting)
      step_mock.assert_called_once_with(True, "low voltage")
      # Once a host shutdown wait is already active, a momentary voltage rebound finishes the wait instead of skipping it
      self.assertFalse(js.step(True, "low voltage", power_off_host=False))
      self.assertEqual(step_mock.call_count, 2)
      # Past cap -> allows comma power-off anyway
      t[0] += JETLINK_SHUTDOWN_CAP_S + 1.0
      self.assertTrue(js.step(True, "low voltage", power_off_host=True))

  def test_no_shutdown_returns_false(self):
    js = JetlinkShutdown(clock=lambda: 10.0)
    with patch("openpilot.bluepilot.system.hardware.jetlink_shutdown.jetlink_adapter.shutdown_step", return_value=False) as step_mock:
      self.assertFalse(js.step(False, "offroad", power_off_host=False))
      step_mock.assert_called_once_with(False, "offroad")
      self.assertFalse(js.waiting)

  def test_is_low_voltage_shutdown_boundaries(self):
    self.assertFalse(is_low_voltage_shutdown(11500.0, None, now=200.0))
    self.assertFalse(is_low_voltage_shutdown(12364.0, 0.0, now=3600.0))
    self.assertFalse(is_low_voltage_shutdown(11800.0, 0.0, now=120.0))
    self.assertFalse(is_low_voltage_shutdown(11799.0, 100.0, now=160.0))
    self.assertTrue(is_low_voltage_shutdown(11799.0, 100.0, now=160.1))

  def test_thresholds_match_power_monitoring(self):
    constants = _read_power_monitoring_constants()
    self.assertAlmostEqual(LOW_VOLTAGE_SHUTDOWN_MV, constants["VBATT_PAUSE_CHARGING"] * 1e3)
    self.assertAlmostEqual(LOW_VOLTAGE_MIN_OFFROAD_S, constants["VOLTAGE_SHUTDOWN_MIN_OFFROAD_TIME_S"])

  def test_hardwared_passes_low_voltage_flag(self):
    source = (REPO_ROOT / "openpilot/system/hardware/hardwared.py").read_text()
    self.assertIn("from openpilot.bluepilot.system.hardware.jetlink_shutdown import JetlinkShutdown, is_low_voltage_shutdown", source)
    self.assertIn("power_off_host=is_low_voltage_shutdown(power_monitor.car_voltage_mV, off_ts)", source)


if __name__ == "__main__":
  unittest.main()
