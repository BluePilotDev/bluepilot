import hmac
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import Mock, patch
from uuid import UUID

from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from openpilot.cereal import messaging

from bluepilot.system.bluetooth import bond, live, pairing, session
# Loaded before any test patches media.MediaServer: a module first imported under that patch keeps the mock.
from bluepilot.system.bluetooth import hotspot  # noqa: F401


class TestLiveTelemetry(unittest.TestCase):
  def setUp(self):
    self.identity = bond.Bond(UUID("6cc64c18-5515-4cd1-9b11-f77749c17f96"), bytes(range(32)))
    self.challenge = bytes([1]) + bytes(range(16))
    self.nonce = bytes(range(8))
    self.transcript = self.challenge + self.nonce

  def proof(self, prefix=live.DOMAIN + b" reconnect\0"):
    return self.nonce + hmac.digest(self.identity.secret, prefix + self.transcript, "sha256")[:12]

  def request(self, sequence, operation, argument=0, prefix=live.DOMAIN + b" command\0", data=b""):
    body = struct.pack(">II", sequence, (operation << 24) | argument) + data
    key = hmac.digest(self.identity.secret, prefix + self.transcript, "sha256")
    return body + hmac.digest(key, body, "sha256")[:12]

  def decode(self, sequence, reply):
    key = hmac.digest(self.identity.secret, live.DOMAIN + b" response\0" + self.transcript, "sha256")
    return AESGCM(key).decrypt(sequence.to_bytes(12, "big"), reply, live.DOMAIN)

  def test_live_profile_requires_saved_bond_onroad_and_cannot_run_management_commands(self):
    with (tempfile.TemporaryDirectory() as directory,
          patch.object(pairing, "PARAMS", Path(directory)),
          patch.object(pairing.setup, "enabled", return_value=True),
          patch.object(pairing.setup, "LIVE_PREVIEW", Path(directory) / "live-preview") as preview,
          patch.object(bond, "phones", return_value=(self.identity,)) as saved):
      flag = Path(directory) / "IsOffroad"
      for value in ("", "1"):
        flag.write_text(value)
        with self.assertRaises(PermissionError):
          live.reconnect(self.identity, self.challenge, self.proof())
      flag.write_text("0")
      basic, _ = live.reconnect(self.identity, self.challenge, self.proof())
      state = json.loads(self.decode(1, basic.command(self.request(1, 0))))
      self.assertFalse(state["livePreview"])
      self.assertFalse(state["cameraPreview"])
      self.assertFalse(state["phoneHotspot"])
      self.assertNotIn("metric", state)
      with patch.object(live.phone_hotspot.JOINER, "request") as join:
        self.assertEqual(json.loads(self.decode(2, basic.command(self.request(2, live.PHONE_HOTSPOT_JOIN))))["code"], "live_disabled")
        join.assert_not_called()
      with patch.object(messaging, "SubMaster") as streams:
        for seq, op in enumerate((1, live.SCREEN_START, live.CAMERA_START, live.CAMERA_HOTSPOT), 3):
          code = "live_disabled" if op in (1, live.SCREEN_START) else "camera_disabled"
          self.assertEqual(json.loads(self.decode(seq, basic.command(self.request(seq, op))))["code"], code)
        streams.assert_not_called()
      with patch.object(live.phone_bookmark, "request") as bookmark:
        self.assertEqual(json.loads(self.decode(7, basic.command(self.request(7, live.BOOKMARK))))["code"], "live_disabled")
        bookmark.assert_not_called()
      for op in (live.SETTINGS_LIST, live.SETTINGS_PAGE, *live.SETTINGS_WRITES):
        with self.assertRaises(PermissionError):
          basic.command(self.request(8, op, data=bytes(4) if op in live.SETTINGS_WRITES else b""))
      preview.write_text("1")
      with self.assertRaises(PermissionError):
        live.reconnect(self.identity, self.challenge, self.proof(session.RECONNECT_REQUEST))
      connection, hello = live.reconnect(self.identity, self.challenge, self.proof())
      self.assertEqual(self.decode(0, hello), b"\1")
      (Path(directory) / "IsMetric").write_text("1")
      state = json.loads(self.decode(1, connection.command(self.request(1, 0))))
      self.assertTrue(state["livePreview"])
      self.assertTrue(state["metric"])
      for wrong in (self.request(1, 0), self.request(2, 0, 1), self.request(2, 17), self.request(2, 26),
                    self.request(2, 47), self.request(2, 1, prefix=session.COMMAND_KEY)):
        with self.assertRaises(PermissionError):
          connection.command(wrong)
      saved.return_value = ()
      with self.assertRaises(PermissionError):
        connection.command(self.request(2, 0))
      saved.return_value = (self.identity,)
      parked_session = session.Session(self.identity.secret, self.transcript, Mock(), trusted=self.identity)
      with self.assertRaises(PermissionError):
        parked_session.command(self.request(1, 1, prefix=session.COMMAND_KEY))
      flag.write_text("1")
      with self.assertRaises(PermissionError):
        connection.command(self.request(2, 0))

  def onroad_connection(self, directory):
    self.enterContext(patch.object(pairing, "PARAMS", Path(directory)))
    self.enterContext(patch.object(pairing.setup, "enabled", return_value=True))
    self.enterContext(patch.object(pairing.setup, "LIVE_PREVIEW", Path(directory) / "live-preview"))
    self.enterContext(patch.object(bond, "phones", return_value=(self.identity,)))
    self.enterContext(patch.object(pairing, "LOCK", Path(directory) / "lock"))
    self.enterContext(patch.object(pairing.setup, "STATE", Path(directory)))
    (Path(directory) / "IsOffroad").write_text("0")
    (Path(directory) / "live-preview").write_text("1")
    connection, _ = live.reconnect(self.identity, self.challenge, self.proof())
    return connection

  def test_settings_list_pages_and_writes_while_driving(self):
    from bluepilot.backend import companion_settings

    directory = self.enterContext(tempfile.TemporaryDirectory())
    connection = self.onroad_connection(directory)
    document = {"revision": 1, "items": [{"handle": n, "label": "x" * 40} for n in range(40)], "parked": []}
    catalog = Mock()
    catalog.onroad_document.return_value = document
    catalog.onroad_state.return_value = [[0x123456, 2, None]]
    catalog.blocks.return_value = {"7": ["parked"]}
    clock = self.enterContext(patch.object(live.time, "monotonic", return_value=100.))
    self.enterContext(patch.object(live.LiveSession, "_catalog", return_value=catalog))
    self.enterContext(patch.object(companion_settings, "build", return_value=catalog))
    write = self.enterContext(patch.object(companion_settings, "write"))

    first = self.decode(1, connection.command(self.request(1, live.SETTINGS_LIST)))
    total = int.from_bytes(first[:2], "big")
    body, sequence = first[2:], 1
    while len(body) < total:
      sequence += 1
      body += self.decode(sequence, connection.command(self.request(sequence, live.SETTINGS_PAGE, len(body))))
    self.assertEqual(json.loads(body), document)
    self.assertGreater(sequence, 2)
    with self.assertRaises(PermissionError):
      connection.command(self.request(sequence + 1, live.SETTINGS_PAGE, total))

    handle = 0x123456
    reply = connection.command(self.request(sequence + 1, live.SETTINGS_WRITE, handle, data=(-3).to_bytes(4, "big", signed=True)))
    self.assertEqual(json.loads(self.decode(sequence + 1, reply)[2:]), {"rows": [[handle, 2, None]], "blocks": {"7": ["parked"]}})
    self.assertEqual(write.call_args.args[2:], (handle, -3))
    self.assertEqual(write.call_args.kwargs["confirmed"], False)
    with self.assertRaises(PermissionError):  # too soon after the last write
      connection.command(self.request(sequence + 2, live.SETTINGS_WRITE, handle, data=bytes(4)))
    clock.return_value = 101.
    with self.assertRaises(PermissionError):  # a write carries its value
      connection.command(self.request(sequence + 2, live.SETTINGS_WRITE, handle))
    with self.assertRaises(PermissionError):  # only a write carries data
      connection.command(self.request(sequence + 2, live.SETTINGS_LIST, data=bytes(4)))
    clock.return_value = 102.
    reply = connection.command(self.request(sequence + 2, live.SETTINGS_WRITE_CONFIRMED, handle, data=bytes(4)))
    self.assertEqual(json.loads(self.decode(sequence + 2, reply)[2:]), {"rows": [[handle, 2, None]], "blocks": {"7": ["parked"]}})
    self.assertEqual(write.call_args.kwargs["confirmed"], True)
    sequence += 1
    clock.return_value = 103.
    write.side_effect = PermissionError(companion_settings.PARKED_REASON)
    reply = connection.command(self.request(sequence + 2, live.SETTINGS_WRITE, handle, data=bytes(4)))
    self.assertEqual(json.loads(self.decode(sequence + 2, reply)[2:]), {"error": companion_settings.PARKED_REASON})

  def read_document(self, connection, sequence, operation, argument=0):
    first = self.decode(sequence, connection.command(self.request(sequence, operation, argument)))
    total, body = int.from_bytes(first[:2], "big"), first[2:]
    while len(body) < total:
      sequence += 1
      body += self.decode(sequence, connection.command(self.request(sequence, live.SETTINGS_PAGE, len(body))))
    return json.loads(body), sequence

  def test_logs_read_while_driving_in_bluetooth_pages(self):
    from bluepilot.system.bluetooth import diagnostic_tools, log_sources

    self.assertEqual(live.LOG_READS, diagnostic_tools.READ_COMMANDS[:4])
    directory = self.enterContext(tempfile.TemporaryDirectory())
    connection = self.onroad_connection(directory)
    profile = json.loads(self.decode(1, connection.command(self.request(1, 0))))
    self.assertTrue(profile["logs"])

    class Reader:
      def __init__(self):
        self.closed = False

      def tail(self, count, budget):
        self.budget = budget
        return [[1.5, "I", f"line {n} " + "x" * 80] for n in range(count)]

      def follow(self, count, budget):
        return [[2., "W", "newer"]], False, 0

      def older(self, count, budget):
        return [[1., "E", "older"]], False

      def has_older(self):
        return True

      def close(self):
        self.closed = True

    reader = Reader()
    sources = [{"id": "swaglog", "label": "openpilot", "group": "openpilot", "follow": True, "open": lambda: reader}]
    self.enterContext(patch.object(log_sources, "discover", return_value=sources))
    self.enterContext(patch("openpilot.common.params.Params"))
    catalog, sequence = self.read_document(connection, 2, live.LOG_SOURCES)
    self.assertEqual(catalog, {"revision": 1, "sources": [{"id": "swaglog", "label": "openpilot", "group": "openpilot", "follow": True}]})
    page, sequence = self.read_document(connection, sequence + 1, live.LOG_OPEN, 0)
    self.assertEqual(reader.budget, diagnostic_tools.BLE_TAIL[1])
    self.assertEqual(len(page["lines"]), diagnostic_tools.BLE_TAIL[0])
    self.assertEqual((page["link"], page["older"]), ("ble", True))
    self.assertGreater(sequence, 6)
    page, sequence = self.read_document(connection, sequence + 1, live.LOG_FOLLOW)
    self.assertEqual(page["lines"], [[2., "W", "newer"]])
    page, sequence = self.read_document(connection, sequence + 1, live.LOG_OLDER)
    self.assertEqual(page["lines"], [[1., "E", "older"]])
    with self.assertRaises(PermissionError):  # only the open names a log
      connection.command(self.request(sequence + 1, live.LOG_FOLLOW, 1))
    connection.close()
    self.assertTrue(reader.closed)

  def test_logs_are_off_with_live_view_while_driving_off(self):
    directory = self.enterContext(tempfile.TemporaryDirectory())
    connection = self.onroad_connection(directory)
    (Path(directory) / "live-preview").write_text("0")
    self.assertFalse(json.loads(self.decode(1, connection.command(self.request(1, 0))))["logs"])
    for sequence, operation in enumerate(live.LOG_READS, 2):
      with self.assertRaises(PermissionError):
        connection.command(self.request(sequence, operation))

  def test_bounded_snapshot_preserves_source_ages_and_drops_invalid_fields(self):
    sm = messaging.SubMaster(live.SERVICES, frequency=10)
    car = messaging.new_message("carState", valid=True, logMonoTime=24_950_000_000)
    car.carState.vEgo = 12.5
    car.carState.vCruiseCluster = 84
    assist = messaging.new_message("selfdriveState", valid=True, logMonoTime=24_999_000_000)
    assist.selfdriveState.active = True
    radar = messaging.new_message("radarState", valid=True, logMonoTime=24_980_000_000)
    radar.radarState.leadOne.present = True
    radar.radarState.leadOne.dRel = 25.6
    radar.radarState.leadOne.yRel = 1.2
    ford = messaging.new_message("carStateBP", valid=False, logMonoTime=24_980_000_000)
    ford.carStateBP.hybridBattery.dataAvailable = True
    ford.carStateBP.hybridBattery.socActual = 42
    model = messaging.new_message("modelV2", valid=True, logMonoTime=24_710_000_000)
    model.modelV2.position.x = [0, 10, 35, 50]
    model.modelV2.position.y = [0, 1, 3, 4]
    lanes = model.modelV2.init("laneLines", 4)
    for i in (1, 2):
      lanes[i].x = [0, 80]
      lanes[i].y = [-100, -100]
    model.modelV2.laneLineProbs = [0, .1, .8, 0]
    sm.update_msgs(25., [msg.as_reader() for msg in (car, assist, model, radar, ford)])
    data = json.loads(live.snapshot(sm, 25_000, 5, True))
    self.assertEqual(data["c"], [50, 1250, 840])
    self.assertEqual(data["s"], [1, 2])
    self.assertEqual(data["l"], [20, 256, -120])
    self.assertEqual(data["r"], [290, [50, 100, 140, 180, 260, 367, None, None], None, [-10000] * 8])
    self.assertNotIn("b", data)
    self.assertEqual(json.loads(live.snapshot(sm, 26_000, 6, True)), {"v": 1, "q": 6, "t": 26_000, "m": True})

  def test_sampling_starts_only_for_the_viewer_and_stops_when_idle(self):
    with (patch.object(pairing, "onroad", return_value=True),
          patch.object(bond, "phones", return_value=(self.identity,)),
          patch.object(live.setup, "live_preview_enabled", return_value=True),
          patch.object(messaging, "SubMaster") as subscribe,
          patch("openpilot.common.params.Params"),
          patch.object(live, "snapshot", return_value=b"{}"),
          patch.object(live.time, "monotonic", return_value=100.) as clock):
      connection, _ = live.reconnect(self.identity, self.challenge, self.proof())
      connection.command(self.request(1, 0))
      subscribe.assert_not_called()
      self.assertEqual(self.decode(2, connection.command(self.request(2, 1))), b"{}")
      subscribe.return_value.update.assert_called_once_with(0)
      with self.assertRaises(PermissionError):
        connection.command(self.request(3, 1))
      clock.return_value = 101.1
      connection.release_idle_streams()
      self.assertIsNone(connection._streams)
      connection.command(self.request(3, 1))
      self.assertEqual(subscribe.call_count, 2)

  def test_camera_grant_and_stop_are_scoped_to_the_live_bond(self):
    with (patch.object(pairing, "onroad", return_value=True) as onroad,
          patch.object(live.setup, "camera_preview_enabled", return_value=True) as preview,
          patch.object(bond, "phones", return_value=(self.identity,)),
          patch("bluepilot.backend.network.utils.get_wifi_ip", return_value="192.168.1.21"),
          patch("bluepilot.system.bluetooth.media.MediaServer") as media):
      media.return_value.origin = "http://192.168.1.21:22000"
      connection, _ = live.reconnect(self.identity, self.challenge, self.proof())
      grant = json.loads(self.decode(1, connection.command(self.request(1, 2))))
      self.assertEqual(grant["address"], media.return_value.origin)
      self.assertEqual(grant["key"], media.call_args.kwargs["camera"].key.hex())
      self.assertEqual(grant["proofKey"], media.call_args.kwargs["proof_key"].hex())
      self.assertNotEqual(grant["key"], grant["proofKey"])
      preview.return_value = False
      self.assertFalse(media.call_args.args[1]())
      self.assertEqual(self.decode(2, connection.command(self.request(2, 3))), b"")
      media.return_value.close.assert_called_once()
      onroad.return_value = False
      with self.assertRaises(PermissionError):
        connection.command(self.request(3, 2))
      media.assert_called_once()

  def test_wide_and_cabin_cameras_run_the_livestream_encoder_while_driving(self):
    from bluepilot.system.bluetooth import camera, parked_cameras

    with (patch.object(pairing, "onroad", return_value=True),
          patch.object(live.setup, "camera_preview_enabled", return_value=True),
          patch.object(bond, "phones", return_value=(self.identity,)),
          patch("bluepilot.backend.network.utils.get_wifi_ip", return_value="192.168.1.21"),
          patch.object(parked_cameras, "request", return_value=True) as asked,
          patch.object(parked_cameras, "stop") as stop,
          patch("bluepilot.system.bluetooth.media.MediaServer") as media):
      media.return_value.origin = "http://192.168.1.21:22000"
      connection, _ = live.reconnect(self.identity, self.challenge, self.proof())

      def reply(sequence, operation, argument=0):
        return self.decode(sequence, connection.command(self.request(sequence, operation, argument)))

      # The road camera is the stream the comma records anyway: no encoder to keep running.
      road = json.loads(reply(1, live.CAMERA_START, 0))
      self.assertEqual(road["camera"], "road")
      self.assertEqual(media.call_args.kwargs["camera"].topic, camera.ROAD_TOPIC)
      asked.assert_not_called()
      # Cabin and wide ask for the livestream encoder, outside the parked time limit.
      cabin = json.loads(reply(2, live.CAMERA_START, 2))
      self.assertEqual(cabin["camera"], "driver")
      self.assertEqual(media.call_args.kwargs["camera"].topic, parked_cameras.TOPICS["driver"])
      asked.assert_called_with(limited=False)
      self.assertEqual(json.loads(reply(3, live.CAMERA_START, 1))["camera"], "wide")
      self.assertEqual(media.call_count, 3)
      # Stopping one leaves the encoder for the other; stopping all releases it.
      self.assertEqual(reply(4, live.CAMERA_STOP, 2), b"")
      stop.assert_not_called()
      self.assertEqual(reply(5, live.CAMERA_STOP, live.ALL_CAMERAS), b"")
      stop.assert_called()
      with self.assertRaises(PermissionError):
        connection.command(self.request(6, live.CAMERA_START, 3))

  def test_screen_mirror_opens_on_shared_wifi_for_the_live_bond_only(self):
    with (patch.object(pairing, "onroad", return_value=True) as onroad,
          patch.object(live.setup, "camera_preview_enabled", return_value=False),
          patch.object(bond, "phones", return_value=(self.identity,)),
          patch("bluepilot.backend.network.utils.get_wifi_ip", return_value="192.168.1.21") as address,
          patch("bluepilot.system.bluetooth.media.MediaServer") as media,
          patch.object(live.setup, "live_preview_enabled", return_value=True),
          patch("bluepilot.system.bluetooth.screen.ScreenGrant") as grant):
      media.return_value.origin = "http://192.168.1.21:22000"
      media.return_value.proof_key = bytes(32)
      grant.return_value.credentials.return_value = {"token": "aa", "key": "bb"}
      connection, _ = live.reconnect(self.identity, self.challenge, self.proof())
      reply = json.loads(self.decode(1, connection.command(self.request(1, live.SCREEN_START))))
      self.assertEqual(reply, {"address": media.return_value.origin, "proofKey": "00" * 32, "token": "aa", "key": "bb"})
      self.assertTrue(media.call_args.kwargs["screen_only"])
      self.assertTrue(media.call_args.args[1]())
      # A second start renews the same listener and grant.
      self.assertEqual(json.loads(self.decode(2, connection.command(self.request(2, live.SCREEN_START)))), reply)
      media.assert_called_once()
      self.assertEqual(self.decode(3, connection.command(self.request(3, live.SCREEN_STOP))), b"")
      media.return_value.close.assert_called_once()
      grant.return_value.close.assert_called_once()
      address.return_value = "8.8.8.8"
      self.assertEqual(json.loads(self.decode(4, connection.command(self.request(4, live.SCREEN_START))))["code"],
                       "wifi_unavailable")
      onroad.return_value = False
      self.assertFalse(grant.call_args.args[0]())
      with self.assertRaises(PermissionError):
        connection.command(self.request(5, live.SCREEN_START))

  def test_hotspot_request_remains_pollable_while_bluetooth_keeps_responding(self):
    with (patch.object(pairing, "onroad", return_value=True),
          patch.object(live.setup, "live_preview_enabled", return_value=True),
          patch.object(live.setup, "camera_preview_enabled", return_value=True),
          patch.object(bond, "phones", return_value=(self.identity,)),
          patch("bluepilot.system.bluetooth.hotspot.HotspotWorker") as worker):
      worker.return_value.cancelled = False
      worker.return_value.finished = False
      worker.return_value.result = {"pending": True}
      connection, _ = live.reconnect(self.identity, self.challenge, self.proof())

      def reply(sequence, operation):
        return self.decode(sequence, connection.command(self.request(sequence, operation)))

      self.assertEqual(json.loads(reply(1, 4)), {"pending": True})
      self.assertTrue(json.loads(reply(2, 0))["cameraPreview"])
      worker.return_value.result = {"address": "http://172.29.165.1:8089", "cameraKey": "ab" * 32}
      self.assertEqual(json.loads(reply(3, 4)), worker.return_value.result)
      self.assertEqual(reply(4, 3), b"")
      worker.return_value.cancel.assert_called_once()
      worker.return_value.cancelled = True
      self.assertEqual(json.loads(reply(5, 4)), {"pending": True})
      worker.assert_called_once()

  def test_phone_hotspot_join_and_refusing_the_comma_hotspot_once_one_is_saved(self):
    with (patch.object(pairing, "onroad", return_value=True),
          patch.object(live.setup, "camera_preview_enabled", return_value=True),
          patch.object(bond, "phones", return_value=(self.identity,)),
          patch.object(live.link_log, "note"),
          patch.object(live.setup, "live_preview_enabled", return_value=True),
          patch.object(live.phone_hotspot, "configured", return_value=True),
          patch.object(live.phone_hotspot, "JOINER") as joiner,
          patch("bluepilot.backend.network.utils.get_wifi_ip", return_value=None),
          patch("bluepilot.system.bluetooth.hotspot.HotspotWorker") as worker):
      joiner.request.return_value = {"state": "joining"}
      connection, _ = live.reconnect(self.identity, self.challenge, self.proof())

      def reply(sequence, operation):
        return json.loads(self.decode(sequence, connection.command(self.request(sequence, operation))))

      self.assertEqual(reply(1, live.PHONE_HOTSPOT_JOIN), {"state": "joining"})
      joiner.request.assert_called_with("phone", connection._live_authorized)
      self.assertEqual(reply(2, live.CAMERA_HOTSPOT)["code"], "phone_hotspot")
      worker.assert_not_called()
      # A shared-Wi-Fi probe cannot imply permission to switch to the saved hotspot.
      self.assertEqual(reply(3, live.CAMERA_START)["code"], "wifi_unavailable")
      joiner.request.assert_called_once_with("phone", connection._live_authorized)
      with self.assertRaises(PermissionError):
        connection.command(self.request(4, live.PHONE_HOTSPOT_JOIN, 1))

  def test_definition_page_requires_the_extra_offset_word(self):
    connection = self.onroad_connection(self.enterContext(tempfile.TemporaryDirectory()))
    with self.assertRaises(PermissionError):
      connection.command(self.request(1, 17, 39))
    with patch.object(connection._discovery, "definitions", return_value=b"page") as lookup:
      reply = connection.command(self.request(2, 17, 39, data=struct.pack(">I", 484)))
      self.assertEqual(self.decode(2, reply), b"page")
      lookup.assert_called_once_with(39, 484)

  def test_passive_command_accepts_only_the_six_byte_header_for_its_own_operation(self):
    connection = self.onroad_connection(self.enterContext(tempfile.TemporaryDirectory()))
    can = live.can_discovery
    for op, length in ((can.PASSIVE, 0), (can.PASSIVE, 4), (can.PASSIVE, 7), (can.PREPARE, 6), (can.RECHECK, 6)):
      with self.assertRaises(PermissionError):
        connection.command(self.request(1, op, 31, data=bytes(length)))
    header = bytes.fromhex("010000045603")
    with patch.object(connection._discovery, "command", return_value=b"checking") as check:
      reply = connection.command(self.request(1, can.PASSIVE, 31, data=header))
      self.assertEqual(self.decode(1, reply), b"checking")
      check.assert_called_once_with(can.PASSIVE, 31, header)
    connection.close()

  def test_event_request_needs_a_complete_reference_set_and_its_own_operation(self):
    connection = self.onroad_connection(self.enterContext(tempfile.TemporaryDirectory()))
    can = live.can_discovery
    data = bytes.fromhex("010000045603 0000010101 0000010202 0000010304")
    for op, length in ((can.PASSIVE_EVENT, 0), (can.PASSIVE_EVENT, 6), (can.PASSIVE_EVENT, 20),
                       (can.PREPARE_EVENTS, 21), (can.PASSIVE, 21), (can.RECHECK, 21)):
      with self.assertRaises(PermissionError):
        connection.command(self.request(1, op, 32, data=bytes(length)))
    with patch.object(connection._discovery, "command", return_value=b"checking") as check:
      reply = connection.command(self.request(1, can.PASSIVE_EVENT, 32, data=data))
      self.assertEqual(self.decode(1, reply), b"checking")
      check.assert_called_once_with(can.PASSIVE_EVENT, 32, data)
    connection.close()

  def test_discovery_is_scoped_to_the_live_session_and_revoked_with_permission(self):
    directory = self.enterContext(tempfile.TemporaryDirectory())
    connection = self.onroad_connection(directory)
    can = live.can_discovery

    def reply(sequence, operation, argument=0):
      return json.loads(self.decode(sequence, connection.command(self.request(sequence, operation, argument))))

    profile = reply(1, 0)
    self.assertEqual(profile["canDiscovery"], 1)
    self.assertEqual(profile["canDefinitions"], 1)
    self.assertEqual(profile["canTrace"], 1)
    self.assertEqual(profile["canReplay"], 1)
    self.assertEqual(profile["canPassive"], 1)
    self.assertEqual(profile["canEvents"], 1)
    with patch.object(can.Capture, "_listen") as listen:
      self.assertEqual(reply(2, can.PREPARE, 34)["phase"], "checking")
      worker = connection._discovery.capture
      self.assertIsNotNone(worker)
      worker.thread.join(1)
      listen.assert_called_once()
    (Path(directory) / "live-preview").unlink()
    disabled = reply(3, 0)
    self.assertNotIn("canDiscovery", disabled)
    self.assertNotIn("canDefinitions", disabled)
    self.assertNotIn("canTrace", disabled)
    self.assertNotIn("canReplay", disabled)
    self.assertNotIn("canPassive", disabled)
    self.assertNotIn("canEvents", disabled)
    for seq, op in enumerate((can.BEGIN, can.POLL, can.PREPARE), 4):
      self.assertEqual(reply(seq, op, 34)["error"], "disabled")
    self.assertEqual(reply(7, can.STOP, 34)["phase"], "stopped")
    with self.assertRaises(PermissionError):
      connection.command(self.request(7, can.PREPARE, 34))
    with self.assertRaises(PermissionError):
      connection.command(self.request(8, can.PREPARE, 34, data=bytes(4)))
    connection.close()
    self.assertIsNone(connection._discovery.capture)

  def test_bookmark_asks_the_comma_ui_once_per_press(self):
    with (patch.object(pairing, "onroad", return_value=True),
          patch.object(bond, "phones", return_value=(self.identity,)),
          patch.object(live.link_log, "note"),
          patch.object(live.setup, "live_preview_enabled", return_value=True),
          patch.object(live.phone_bookmark, "request", return_value=True) as request,
          patch.object(live.time, "monotonic", side_effect=lambda: clock[0])):
      clock = [100.]
      connection, _ = live.reconnect(self.identity, self.challenge, self.proof())

      def reply(sequence, at):
        clock[0] = at
        return json.loads(self.decode(sequence, connection.command(self.request(sequence, live.BOOKMARK))))

      self.assertEqual(reply(1, 100.), {"ok": True})
      self.assertEqual(reply(2, 100.5)["code"], "too_soon")
      self.assertEqual(reply(3, 103.), {"ok": True})
      self.assertEqual(request.call_count, 2)
      with self.assertRaises(PermissionError):
        connection.command(self.request(4, live.BOOKMARK, 1))  # takes no argument

  def test_camera_preview_requires_local_opt_in_separately_from_the_live_link(self):
    with (patch.object(pairing, "onroad", return_value=True),
          patch.object(live.setup, "camera_preview_enabled", return_value=False),
          patch.object(bond, "phones", return_value=(self.identity,)),
          patch("bluepilot.system.bluetooth.media.MediaServer") as media,
          patch("bluepilot.system.bluetooth.hotspot.HotspotWorker") as worker):
      connection, _ = live.reconnect(self.identity, self.challenge, self.proof())
      for sequence, operation in enumerate((2, 4), 1):
        reply = self.decode(sequence, connection.command(self.request(sequence, operation)))
        self.assertEqual(json.loads(reply)["code"], "camera_disabled")
      self.assertFalse(json.loads(self.decode(3, connection.command(self.request(3, 0))))["cameraPreview"])
      media.assert_not_called()
      worker.assert_not_called()
