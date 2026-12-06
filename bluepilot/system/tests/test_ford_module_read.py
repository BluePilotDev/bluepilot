import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from openpilot.bluepilot.system.ford_reads import ford_reads, runner


class TestModuleReader(unittest.TestCase):
  def test_parked_interlocks(self):
    state = SimpleNamespace(canValid=True, standstill=True, gearShifter="park")
    self.assertIsNone(runner.blocker("ford", True, True, False, state))
    for brand, ready, started, engaged in (
      ("other", True, True, False), ("ford", False, True, False),
      ("ford", True, False, False), ("ford", True, True, True),
    ):
      self.assertIsNotNone(runner.blocker(brand, ready, started, engaged, state))
    for field, value in (("gearShifter", "drive"), ("standstill", False), ("canValid", False)):
      changed = SimpleNamespace(**(vars(state) | {field: value}))
      self.assertIsNotNone(runner.blocker("ford", True, True, False, changed))

  def test_allowlist(self):
    client = Mock()
    request = client._uds_request
    ford_reads.guard(client, [0xF110])
    client._uds_request(0x10, 0x03)
    client._uds_request(0x22, None, bytes.fromhex("f110"))
    client._uds_request(0x19, 0x02, bytes.fromhex("ff"))
    for args in ((0x10, 0x02), (0x22, None, bytes.fromhex("f190")), (0x19, 0x02, None), (0x2E,)):
      with self.assertRaises(RuntimeError):
        client._uds_request(*args)
    self.assertEqual(request.call_count, 3)

  def test_failed_vehicle_check_leaves_openpilot_running(self):
    with tempfile.TemporaryDirectory() as folder, patch.object(runner, "OUT_DIR", Path(folder)), \
         patch.object(runner, "_check_vehicle", return_value="Park first."), \
         patch.object(ford_reads, "stop_openpilot") as stop, patch.object(runner.subprocess, "run") as reboot:
      self.assertEqual(runner.run(), 1)
      stop.assert_not_called()
      reboot.assert_not_called()
      self.assertEqual(runner.last_read_text(), "Park first.")

  def test_read_failure_still_reboots(self):
    with tempfile.TemporaryDirectory() as folder, patch.object(runner, "OUT_DIR", Path(folder)), \
         patch.object(runner, "_check_vehicle", return_value=None), patch.object(ford_reads, "stop_openpilot"), \
         patch.object(runner, "_read_modules", side_effect=RuntimeError("read failed")), \
         patch.object(runner.subprocess, "run") as reboot:
      self.assertEqual(runner.run(), 1)
      reboot.assert_called_once_with(["sudo", "reboot"], check=True)
      self.assertIn("read failed", runner.last_read_text())
