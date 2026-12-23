import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from openpilot.common.logging_extra import SwagLogFileFormatter

from bluepilot.system.bluetooth import big_model


class TestAcceleratorDiagnostics(unittest.TestCase):
  def test_maps_recent_swaglog_records_and_active_alerts_without_private_details(self):
    secret = "private.example /data/keys/client.key token=secret"
    formatter = SwagLogFileFormatter(None)
    records = [
      {"module": "provision", "pathname": "/data/jetlink/worker.py", "msg": f"engine build failed for {secret}", "level": "ERROR"},
      {"module": "hardwared", "msg": {"event": "chestnut flash done", "error": True, "output": secret}, "level": "ERROR"},
      {"module": "hardwared", "msg": {"event": "chestnut flash done", "error": False}, "level": "ERROR"},
      {"module": "modeld", "msg": "big model failed, fall back to small", "level": "ERROR",
       "exc_info": f"{secret}\nRuntimeError: chestnut failed with 123"},
      {"module": "unrelated", "msg": f"unrelated error near chestnut {secret}", "level": "ERROR"},
      {"module": "provision", "msg": "JetLink: provisioning failed", "level": "ERROR", "exc_info": secret},
      {"module": "owner", "msg": "JetLink: the provisioning run finished (0)", "level": "WARNING"},
      {"module": "owner", "msg": "JetLink: the provisioning run finished (1)", "level": "WARNING"},
      {"module": "provision", "msg": f"JetLink: engine ready for {secret}", "level": "WARNING"},
    ]
    params = Mock()
    params.get.side_effect = {
      "Offroad_ChestnutPcieUnavailable": {"extra": "Chestnut power lost. Check the 12V connection, then restart the car.", "text": secret},
      "Offroad_ChestnutUsbSlow": {"extra": secret},
    }.get
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      log = root / "swaglog.0000000001"
      log.write_text("\n".join(formatter.format(json.dumps({**record, "created": 1796679600 + index}))
                               for index, record in enumerate(records)))
      result = big_model.snapshot(params, root)

    self.assertTrue(result["logAvailable"])
    self.assertEqual([(entry["code"], entry["severity"], entry["timestamp"]) for entry in result["jetlink"]["entries"]],
                     [("PROVISIONING", "error", 1796679607), ("PROVISIONING", "error", 1796679605), ("ENGINE_BUILD", "error", 1796679600)])
    self.assertEqual([entry["code"] for entry in result["chestnut"]["entries"]], ["MODEL_ERROR", "FIRMWARE_FAILED"])
    self.assertEqual([entry["code"] for entry in result["chestnut"]["alerts"]], ["POWER_LOST", "USB_SLOW"])
    self.assertTrue(all(entry["timestamp"] is None for entry in result["chestnut"]["alerts"]))
    response = json.dumps(result)
    for fragment in ("/data/", "private.example", "token=", "123"):
      self.assertNotIn(fragment, response)

  def test_only_newest_bounded_records_from_regular_log_files(self):
    event = b'{"msg":"JetLink: engine build failed","level":"ERROR","created":1796679600}\n'
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      params = Mock()
      params.get.return_value = None
      self.assertFalse(big_model.snapshot(params, root)["logAvailable"])
      old = root / "swaglog.0000000001"
      old.write_text('{"msg":"JetLink: failed to load","level":"CRITICAL"}\n')
      log = root / "swaglog.0000000002"
      log.write_bytes(event * 20 + b'{"msg":"JetLink: unfinished')
      (root / "swaglog.0000000003").symlink_to(old)
      with patch.object(big_model, "MAX_FILES", 1), patch.object(big_model, "FILE_TAIL", len(event) * 3), patch.object(big_model, "MAX_ENTRIES", 1):
        result = big_model.snapshot(params, root)
      self.assertTrue(result["logAvailable"])
      self.assertEqual([entry["code"] for entry in result["jetlink"]["entries"]], ["ENGINE_BUILD"])
      self.assertEqual(result["chestnut"]["entries"], [])

  def test_support_history_groups_repeats_and_keeps_only_recent_conditions(self):
    params = Mock()
    params.get.return_value = None
    failures = big_model.JETLINK_FAILURES[:big_model.SUPPORT_HISTORY + 3]
    records = [(message, index) for index, (message, _, _) in enumerate(failures)]
    latest_message, latest_code, _ = failures[-1]
    records.append((latest_message, 15))
    with tempfile.TemporaryDirectory() as directory:
      log = Path(directory) / "swaglog.0000000001"
      log.write_text("\n".join(json.dumps({"msg": f"JetLink: {message} at private location",
                                            "level": "ERROR", "created": 1796679600 + index})
                               for message, index in records))
      with patch.object(big_model.Paths, "swaglog_root", return_value=directory):
        result = big_model.support_snapshot(params)
    recent = result["jetlink"]["recent"]
    self.assertEqual(len(recent), big_model.SUPPORT_HISTORY)
    self.assertEqual(recent[0], {"code": latest_code, "severity": "error", "timestamp": 1796679615, "count": 2})
    self.assertNotIn(failures[0][1], {entry["code"] for entry in recent})
    self.assertNotIn("private", json.dumps(result))
