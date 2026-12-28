from base64 import b64decode
import hmac
from http.client import HTTPConnection
import json
from pathlib import Path
import struct
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system.bluetooth import bond, device_health, diagnostic_tools, log_sources, session


class Messages(dict):
  """A SubMaster stand-in: every service already has one message."""

  def __init__(self, **messages):
    super().__init__(messages)
    self.seen = dict.fromkeys(device_health.SERVICES, False) | dict.fromkeys(messages, True)
    self.alive = self.seen.copy()
    self.valid = self.seen.copy()
    self.logMonoTime = dict.fromkeys(device_health.SERVICES, 0)

  def update(self, timeout=0):
    pass


class _Process:
  def __init__(self, name, running, pid, exit_code):
    self.name, self.running, self.shouldBeRunning, self.pid, self.exitCode = name, running, True, pid, exit_code


class TestDiagnosticTools(unittest.TestCase):
  def setUp(self):
    self.secret = bytes(range(32))
    self.nonce = bytes(range(8))
    self.values = {"IsOffroad": True, "GitBranch": "bp-dev", "GitCommit": "0123456789abcdef0123", "DongleId": "feedfacecafe1234",
                   "LastGPSPosition": '{"latitude": 42.3}', "LongitudinalPersonality": 1, "CarParamsCache": b"\x00\xff"}
    self.params = Mock()
    self.params.get_bool.side_effect = lambda key: bool(self.values.get(key))
    self.params.get.side_effect = lambda key: self.values.get(key)
    self.params.all_keys.return_value = [key.encode() for key in self.values]
    self.enterContext(patch("bluepilot.system.bluetooth.pairing.parked", return_value=True))
    state = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(session.pairing.setup, "STATE", state))
    self.enterContext(patch.object(session.pairing, "LOCK", state / "pairing.lock"))
    self.log = state / "app.log"
    self.log.write_text("boot at 12.345678, -45.678901\nready\n")
    sources = [{"id": "file:app", "label": "app.log", "group": "bluepilot", "follow": True,
                "open": lambda: log_sources.FileReader(self.log)}]
    self.enterContext(patch.object(log_sources, "discover", return_value=sources))
    self.identity = bond.Bond(uuid4(), self.secret)
    self.enterContext(patch.object(bond, "phones", return_value=(self.identity,)))
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=self.identity)
    self.addCleanup(self.connection.close)
    self.sequence = 1

  def request(self, operation, argument=0):
    body = struct.pack(">II", self.sequence, (operation << 24) | argument)
    key = hmac.digest(self.secret, session.COMMAND_KEY + self.nonce, "sha256")
    return body + hmac.digest(key, body, "sha256")[:12]

  def decode(self, response):
    key = hmac.digest(self.secret, session.RESPONSE_KEY + self.nonce, "sha256")
    return AESGCM(key).decrypt(self.sequence.to_bytes(12, "big"), response, session.RESPONSE_AAD)

  def document(self, operation, argument=0):
    first = self.decode(self.connection.command(self.request(operation, argument)))
    self.sequence += 1
    size, body = int.from_bytes(first[:2], "big"), first[2:]
    while len(body) < size:
      body += self.decode(self.connection.command(self.request(11, len(body))))
      self.sequence += 1
    return json.loads(body)

  def test_logs_are_listed_opened_followed_and_redacted(self):
    self.assertEqual(self.document(diagnostic_tools.LOG_SOURCES)["sources"],
                     [{"id": "file:app", "label": "app.log", "group": "bluepilot", "follow": True}])
    page = self.document(diagnostic_tools.LOG_OPEN, 0)
    self.assertEqual(page["lines"], [[None, None, "boot at <location>"], [None, None, "ready"]])
    self.assertEqual((page["link"], page["older"]), ("ble", False))
    with open(self.log, "a") as file:
      file.write("paired feedfacecafe1234\n")
    self.assertEqual(self.document(diagnostic_tools.LOG_FOLLOW)["lines"], [[None, None, "paired <dongle-id>"]])
    with self.assertRaises(ValueError):
      self.document(diagnostic_tools.LOG_OPEN, 4)

  def test_an_unpaired_session_cannot_read_diagnostics(self):
    self.connection = session.Session(self.secret, self.nonce, self.params)
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(diagnostic_tools.LOG_SOURCES))

  def test_health_and_params_are_read_only_and_hide_identifying_values(self):
    device = Mock(started=False, cpuUsagePercent=[10, 20], cpuTempC=[41.25], gpuTempC=[39.0], memoryTempC=38.0, maxTempC=45.5,
                  memoryUsagePercent=31, gpuUsagePercent=7, fanSpeedPercentDesired=12, powerDrawW=4.2, freeSpacePercent=55.0,
                  networkType="wifi", networkStrength="good", networkMetered=False, thermalStatus="green")
    manager = Mock(processes=[_Process("ui", True, 30, 0), _Process("pandad", False, 0, 1)])
    messages = Messages(deviceState=device, managerState=manager)
    self.enterContext(patch.object(device_health.HealthReader, "_streams", return_value=messages))
    self.enterContext(patch.object(device_health, "_network", return_value={"wifi": "connected", "address": None, "hotspotSupported": True}))
    health = self.document(diagnostic_tools.HEALTH)
    self.assertEqual([row["name"] for row in health["processes"]], ["pandad", "ui"], "stopped processes come first")
    self.assertEqual(health["processes"][0]["exitCode"], 1)
    self.assertEqual(health["device"]["cpuTemp"], [41.2])
    self.assertEqual(health["versions"]["commit"], "0123456789ab")
    self.assertEqual(set(health["actions"]), set(diagnostic_tools.device_actions.ACTIONS))
    self.assertEqual(health["restartable"], ["pandad", "ui"])
    self.assertEqual(health["device"]["gpuPercent"], 7)
    self.assertIsNone(health["vehicle"], "no saved CarParams")
    self.assertIsNone(health["model"], "model timing is onroad only")
    params = self.document(diagnostic_tools.PARAMS, 0)
    by_key = {entry["key"]: entry for entry in params["params"]}
    self.assertEqual(by_key["DongleId"], {"key": "DongleId", "hidden": True})
    self.assertEqual(by_key["LastGPSPosition"], {"key": "LastGPSPosition", "hidden": True})
    self.assertEqual(by_key["CarParamsCache"], {"key": "CarParamsCache", "hidden": True})
    self.assertEqual(by_key["LongitudinalPersonality"], {"key": "LongitudinalPersonality", "value": "1"})
    self.params.put.assert_not_called()
    self.params.put_bool.assert_not_called()

  def test_processes_count_restarts_seen_by_this_session(self):
    reader = device_health.HealthReader(self.params)
    rows = reader._processes(Mock(processes=[_Process("ui", True, 30, 0)]))
    self.assertEqual(rows[0]["restarts"], 0)
    rows = reader._processes(Mock(processes=[_Process("ui", True, 31, 0)]))
    self.assertEqual(rows[0]["restarts"], 1)

  def test_panda_status_keeps_last_seen_and_marks_old_telemetry_unavailable(self):
    from bluepilot.system.hardware import panda_status

    panda = SimpleNamespace(pandaType="tres", faults=[], voltage=12500, current=300)
    manager = Mock(processes=[_Process("pandad", True, 42, 0)])
    messages = Messages(pandaStates=[panda], managerState=manager)
    messages.logMonoTime["pandaStates"] = 99_750_000_000
    firmware_path = Path(self.enterContext(tempfile.TemporaryDirectory())) / "firmware"
    self.enterContext(patch.object(panda_status, "FIRMWARE_STATUS", firmware_path))
    self.enterContext(patch.object(device_health.HealthReader, "_streams", return_value=messages))
    boot_clock = self.enterContext(patch.object(panda_status, "boot_time", return_value=100))
    wall_clock = self.enterContext(patch.object(device_health.time, "clock_gettime", return_value=2_000))

    firmware_path.write_text("42 99.5 1\n")
    matched = self.document(diagnostic_tools.HEALTH)
    self.assertEqual(matched["pandaStatus"], {"lastSeen": 1999.75, "firmwareMatchesBuild": True})
    self.assertEqual(matched["pandas"][0]["type"], "tres")

    boot_clock.return_value = 110
    wall_clock.return_value = 2_010
    stale = self.document(diagnostic_tools.HEALTH)
    self.assertEqual(stale["pandaStatus"], {"lastSeen": 1999.75, "firmwareMatchesBuild": None})
    self.assertEqual(stale["pandas"], [])

    firmware_path.write_text("42 109.8 0\n")
    self.assertIs(self.document(diagnostic_tools.HEALTH)["pandaStatus"]["firmwareMatchesBuild"], False)
    manager.processes[0].pid = 43
    self.assertIsNone(self.document(diagnostic_tools.HEALTH)["pandaStatus"]["firmwareMatchesBuild"])
    self.params.put.assert_not_called()

  def test_panda_firmware_result_round_trips_without_board_io(self):
    from bluepilot.system.hardware import panda_status

    status_path = Path(self.enterContext(tempfile.TemporaryDirectory())) / "firmware"
    self.enterContext(patch.object(panda_status, "FIRMWARE_STATUS", status_path))
    self.enterContext(patch.object(panda_status.os, "getpid", return_value=42))
    self.enterContext(patch.object(panda_status, "boot_time", return_value=100))
    panda_status.record_firmware_match(False)
    self.assertEqual(panda_status.firmware_check(42), (100, False))
    panda_status.record_firmware_match(True)
    self.assertEqual(panda_status.firmware_check(42), (100, True))
    panda_status.record_firmware_match(None)
    self.assertIsNone(panda_status.firmware_check(42))
    with patch.object(panda_status, "atomic_write", side_effect=OSError):
      panda_status.record_firmware_match(True)
    self.assertIsNone(panda_status.firmware_check(42))

  def test_logs_over_wifi_need_the_token_and_are_sealed(self):
    with patch("bluepilot.backend.network.utils.get_wifi_ip", return_value="127.0.0.1"):
      grant = self.document(diagnostic_tools.WIFI_GRANT)
    self.assertEqual(set(grant), {"address", "proofKey", "token", "key"})
    origin = grant["address"].removeprefix("http://")

    def get(path, token):
      client = HTTPConnection(origin, timeout=2)
      self.addCleanup(client.close)
      client.request("GET", path, headers={"X-Companion-Token": token} if token else {})
      response = client.getresponse()
      return response.status, json.load(response)

    self.document(diagnostic_tools.LOG_SOURCES)
    self.assertEqual(get("/api/companion/logs?op=81&arg=0", None)[0], 403)
    self.assertEqual(get("/api/companion/logs?op=81&arg=0", "00" * 32)[0], 403)
    self.assertEqual(get(f"/api/companion/logs?op={diagnostic_tools.ACTION_ARM}&arg=3", grant["token"])[0], 403,
                     "device actions never travel over Wi-Fi")
    status, sealed = get("/api/companion/logs?op=81&arg=0", grant["token"])
    self.assertEqual(status, 200)
    body = AESGCM(bytes.fromhex(grant["key"])).decrypt(bytes.fromhex(sealed["nonce"]), b64decode(sealed["data"]), diagnostic_tools.LOG_AAD)
    page = json.loads(body)
    self.assertEqual((page["link"], page["lines"][-1][2]), ("wifi", "ready"))
    self.connection.close()
    self.assertEqual(diagnostic_tools._granted(grant["token"]), None, "closing the Bluetooth session ends the grant")

  def test_a_wifi_read_the_session_closes_under_is_refused_not_failed(self):
    with patch("bluepilot.backend.network.utils.get_wifi_ip", return_value="127.0.0.1"):
      grant = self.document(diagnostic_tools.WIFI_GRANT)
    tools = diagnostic_tools._granted(grant["token"])
    read = tools._read

    def closing(*args):
      # The phone's next session closes this one on the session's thread while the read is going
      result = read(*args)
      self.connection.close()
      return result

    with patch.object(tools, "_read", side_effect=closing), self.assertRaises(PermissionError):
      tools.wifi_read(diagnostic_tools.LOG_SOURCES, 0)


if __name__ == "__main__":
  unittest.main()
