import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from bluepilot.system.bluetooth import accelerator


class TestAcceleratorOverview(unittest.TestCase):
  def setUp(self):
    self.device = SimpleNamespace(chestnutPresent=False)
    self.gpu = SimpleNamespace(**dict.fromkeys(accelerator.CHESTNUT_METRICS.values(), 0))
    self.bundle = SimpleNamespace(ref="local", displayName="Running local")
    self.messages = Mock()
    self.messages.seen = dict.fromkeys(("deviceState", "modelManagerSP", "chestnutState"), True)
    self.messages.valid = self.messages.seen.copy()
    self.messages.logMonoTime = dict.fromkeys(self.messages.seen, 99_900_000_000)
    self.messages.__getitem__ = Mock(side_effect={
      "deviceState": self.device, "modelManagerSP": SimpleNamespace(activeBundle=self.bundle), "chestnutState": self.gpu,
    }.__getitem__)
    self.enterContext(patch.object(accelerator.messaging, "SubMaster", return_value=self.messages))
    self.enterContext(patch.object(accelerator.time, "monotonic", return_value=100))
    self.enterContext(patch.object(accelerator.time, "time", return_value=200))
    self.enterContext(patch.object(accelerator, "get_selected_bundle", side_effect=lambda _, source: {
      "qcom": SimpleNamespace(displayName="Selected local"),
      "chestnut": SimpleNamespace(displayName="Selected Chestnut", runner="tinygrad"),
    }[source]))
    self.params = Mock()
    self.params.get.return_value = None
    self.reader = accelerator.OverviewReader(self.params)
    self.reader.jetlink = Mock()
    self.reader.jetlink.get.return_value = None

  def test_missing_hardware_and_unavailable_device_state_are_distinct(self):
    snapshot = self.reader.snapshot()
    self.assertEqual((snapshot["source"], snapshot["onDevice"]), ("none", "Running local"))
    self.assertIsNone(snapshot["readings"])
    self.messages.valid["deviceState"] = False
    snapshot = self.reader.snapshot()
    self.assertEqual((snapshot["source"], snapshot["onDevice"]), ("unknown", "Selected local"))

  def test_jetlink_uses_only_fresh_cached_samples_without_borrowing_usb(self):
    self.reader.jetlink.get.return_value = SimpleNamespace(shown=True, reason="private raw note", present=True,
      port_state="connected", transport="USB at private address", mode="usb", phase="active",
      active_model="Built JetLink", model="Selected JetLink")
    self.reader.jetlink.speed.return_value = "super-speed"
    record = {"ok": True, "at": 199.8, "sample": {"at": 199.8, "host": {"temp_c": 58.2, "gpu_load_pct": 0},
                                               "round_trip_ms": 4.1}}
    with (patch.object(accelerator.stats, "read_record", return_value=record),
          patch.object(accelerator.stats, "touch_wanted") as touch, patch.object(accelerator.stats, "request_wake") as wake):
      snapshot = self.reader.snapshot()
      self.assertEqual((snapshot["source"], snapshot["state"], snapshot["external"]), ("jetlink", "ready", "Built JetLink"))
      self.assertEqual(snapshot["readings"]["values"], {"temperature": 58.2, "gpu": 0, "statusRoundTrip": 4.1})
      self.assertNotIn("private", json.dumps(snapshot))
      record["sample"]["at"] = 180
      self.assertIsNone(self.reader.snapshot()["readings"])
      self.reader.jetlink.get.return_value.transport = "Different peer"
      self.assertGreater(self.reader.snapshot()["hostEpoch"], snapshot["hostEpoch"])
      touch.assert_not_called()
      wake.assert_not_called()

  def test_chestnut_supply_readings_and_hardware_faults_are_independent(self):
    self.device.chestnutPresent = True
    self.gpu.supplyVoltage, self.gpu.supplyCurrent = 5000, 1250
    snapshot = self.reader.snapshot()
    self.assertEqual((snapshot["source"], snapshot["state"], snapshot["onDevice"]), ("chestnut", "ready", "Selected local"))
    self.assertEqual(snapshot["readings"]["values"], {"voltage": 5000, "current": 1250})
    self.gpu.tempC = 64
    self.params.get.side_effect = lambda key: {} if key == "Offroad_ChestnutOverheated" else None
    self.assertEqual(self.reader.snapshot()["state"], "failed")
    self.messages.logMonoTime["chestnutState"] = 95_000_000_000
    self.assertIsNone(self.reader.snapshot()["readings"])
