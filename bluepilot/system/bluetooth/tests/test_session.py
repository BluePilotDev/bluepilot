import ast
from contextlib import nullcontext
import hmac
from http.client import HTTPConnection
import json
import os
from types import SimpleNamespace
import struct
import tempfile
import time
from threading import Event
import unittest
from pathlib import Path
from unittest.mock import Mock, call, patch
from uuid import uuid4

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system import recording_retention
from bluepilot.system.bluetooth import bond, first_boot, links, session
# Loaded before any test patches media.MediaServer: a module first imported under that patch keeps the mock.
from bluepilot.system.bluetooth import hotspot
from bluepilot.system.companion_tailnet import tailnet
from openpilot.system.loggerd import deleter
from openpilot.common.version import terms_version, terms_version_sp, training_version


class TestBluetoothSession(unittest.TestCase):
  def setUp(self):
    self.secret = bytes(range(32))
    self.nonce = bytes(range(8))
    self.params = Mock()
    self.params.get_bool.side_effect = lambda key: key in ("IsOffroad", "BPAnimateSteeringWheel")
    self.connection = session.Session(self.secret, self.nonce, self.params)
    self.parked = patch("bluepilot.system.bluetooth.pairing.parked", return_value=True)
    self.parked.start()
    self.addCleanup(self.parked.stop)
    state = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(session.route_power, "_beat", session.route_power.StreamingBeat(str(state / "routes"))))
    self.enterContext(patch.dict(os.environ, {"BP_COMPANION_LINKS": str(state / "links.json")}))
    # the open sessions live in the links module, not the file: start each test without the last one's
    self.enterContext(patch.dict(links._open, clear=True))
    self.enterContext(patch.object(session.pairing.setup, "STATE", state))
    self.enterContext(patch.object(session.pairing, "LOCK", state / "pairing.lock"))

  def request(self, sequence, operation, argument, fragment=b""):
    body = struct.pack(">II", sequence, (operation << 24) | argument) + fragment
    key = hmac.digest(self.secret, session.COMMAND_KEY + self.nonce, "sha256")
    return body + hmac.digest(key, body, "sha256")[:12]

  def decode(self, sequence, response):
    key = hmac.digest(self.secret, session.RESPONSE_KEY + self.nonce, "sha256")
    return AESGCM(key).decrypt(sequence.to_bytes(12, "big"), response, session.RESPONSE_AAD)

  def test_pairing_before_training_keeps_other_companion_operations_locked(self):
    current = {"HasAcceptedTerms": terms_version, "HasAcceptedTermsSP": terms_version_sp}
    self.params.get.side_effect = current.get
    first_boot.limit_until_trained()
    self.assertEqual(self.decode(0, self.connection.hello())[1:], bytes([session.PHONE_NAME_CAPABILITY, session.RETIRE_CAPABILITY]))
    self.assertEqual(self.decode(1, self.connection.command(self.request(1, 0, 0))), self.connection.settings())
    for operation in (1, 4, 8, session.WIFI, session.SCREEN_GRANT):
      with self.subTest(operation=operation), self.assertRaisesRegex(PermissionError, "Finish setup"):
        self.connection.command(self.request(2, operation, 0))
    current["CompletedTrainingVersion"] = training_version
    self.assertFalse(first_boot.restricted(self.params))

  def document(self, sequence, operation, argument):
    first = self.decode(sequence, self.connection.command(self.request(sequence, operation, argument)))
    size = int.from_bytes(first[:2], "big")
    body = first[2:]
    while len(body) < size:
      sequence += 1
      page = self.connection.command(self.request(sequence, 11, len(body)))
      self.assertLessEqual(len(page), 512)
      body += self.decode(sequence, page)
    self.assertEqual(len(body), size)
    return sequence + 1, json.loads(body)

  def test_writable_terminal_is_limited_to_a_paired_offroad_local_session(self):
    from bluepilot.system.bluetooth import terminal

    self.enterContext(patch.object(terminal, "available", return_value=True))
    self.enterContext(patch.object(bond, "trusted", return_value=True))
    self.assertEqual((terminal.OPEN_WRITABLE, session.WRITABLE_TERMINAL_CAPABILITY), (135, 4))
    request = self.request(1, 135, terminal.PTY_MODE | 24 << 12 | 80)
    self.assertFalse(self.decode(0, self.connection.hello())[4] & 4)
    with self.assertRaises(PermissionError):
      self.connection.command(request)
    self.connection._trusted = SimpleNamespace(id="demo")
    self.connection.tailnet_host = "remote"
    self.assertFalse(self.decode(0, self.connection.hello())[4] & 4)
    with self.assertRaises(PermissionError):
      self.connection.command(request)
    self.connection.tailnet_host = None
    with patch.object(self.params, "get_bool", return_value=False), self.assertRaises(PermissionError):
      self.connection.command(request)
    self.assertTrue(self.decode(0, self.connection.hello())[4] & 4)
    with patch.object(terminal, "Terminal") as service:
      service.return_value.command.return_value = bytes([terminal.WAITING])
      self.assertEqual(self.decode(1, self.connection.command(request)), bytes([terminal.WAITING]))
      service.return_value.command.assert_called_once_with(135, terminal.PTY_MODE | 24 << 12 | 80, b"")

  def test_map_copy_requires_local_parked_wifi_before_and_after_each_read(self):
    from bluepilot.system.bluetooth import map_tiles

    trusted = self.enterContext(patch.object(bond, "trusted", return_value=True))
    copy = self.enterContext(patch.object(map_tiles, "Copy"))
    request = self.request(1, session.MAP_TILES, 0)
    with self.assertRaises(PermissionError):
      self.connection.command(request)
    self.connection._trusted = SimpleNamespace()
    with self.assertRaises(PermissionError):
      self.connection.command(request)
    self.connection.over_wifi = True
    self.connection.tailnet_host = "remote"
    # the fourth capability byte goes to every session, without the map bit from afar
    self.assertEqual(self.decode(0, self.connection.hello())[4:], bytes([session.STEERING_DATABASE_CAPABILITY]))
    with self.assertRaises(PermissionError):
      self.connection.command(request)
    self.connection.tailnet_host = None
    with patch.object(self.params, "get_bool", return_value=False), self.assertRaises(PermissionError):
      self.connection.command(request)
    with self.assertRaises(ValueError):
      self.connection.command(self.request(1, session.MAP_TILES, 0, b"file"))
    copy.assert_not_called()
    block = bytes(map_tiles.MAX_REPLY)
    copy.return_value.read.return_value = block
    self.assertEqual(self.decode(1, self.connection.command(request)), block)
    with self.assertRaises(ValueError):
      self.connection.reply(block)
    with patch.object(self.params, "get_bool", side_effect=[True, False]), self.assertRaises(PermissionError):
      self.connection.command(self.request(2, session.MAP_TILES, 1))
    self.assertIsNone(self.connection._map_copy)
    trusted.side_effect = [True, True, False]
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(3, session.MAP_TILES, 0))
    self.assertIsNone(self.connection._map_copy)

  def arm_settings(self, sequence, revision, accepted=True):
    reply = self.connection.command(self.request(sequence, 60, revision))
    self.assertEqual(self.decode(sequence, reply), bytes([accepted]))
    return sequence + 1

  def recording_sources(self, connection, tracks):
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch("bluepilot.backend.config.ROUTES_DIR", root))
    for number, cameras in tracks.items():
      path = root / f"recording--{number}"
      path.mkdir()
      connection._active_clips[number] = path, cameras
    return connection._active_clips

  def test_local_definition_lookup_is_paired_parked_and_not_remote(self):
    self.assertTrue(session.MORE_CAPABILITIES & 128)
    self.assertNotIn(session.CAN_DEFINITIONS, session.REMOTE_COMMANDS)
    fragment = struct.pack(">IB", 0x1fffffff, 64) + b"ford"

    def query(data=fragment):
      return self.connection.command(self.request(1, session.CAN_DEFINITIONS, 0, data))

    with self.assertRaises(PermissionError):
      query()
    self.connection._trusted = SimpleNamespace()
    self.enterContext(patch.object(bond, "trusted", return_value=True))
    with patch.object(self.params, "get_bool", return_value=False), self.assertRaises(PermissionError):
      query()
    for invalid in (b"", fragment[:-1], bytes(5), bytes([255]) * 5):
      with self.assertRaises(ValueError):
        query(invalid)
    with patch.object(self.connection._can_definitions, "page", return_value=b"test") as page:
      self.assertEqual(self.decode(1, query()), b"test")
      page.assert_called_once_with(0x1fffffff, 0, "ford", frozenset({(0x1fffffff, 64)}))

  def test_only_paired_parked_route_commands_and_their_pages_request_full_power(self):
    activity = self.enterContext(patch.object(session.route_power, "note"))
    self.enterContext(patch.object(self.connection, "_route_page", return_value=b""))
    self.connection.command(self.request(1, 4, 0))  # valid initial session, not enrolled
    self.connection._trusted = SimpleNamespace()
    self.enterContext(patch.object(bond, "trusted", return_value=True))
    signed = self.request(2, 9, 0)
    with self.assertRaises(PermissionError):
      self.connection.command(signed[:-1] + bytes([signed[-1] ^ 1]))
    self.connection.command(self.request(2, 0, 0))
    activity.assert_not_called()
    with patch.object(self.connection, "_route_index", side_effect=lambda _: self.connection._start_document({"route": "sample"})):
      self.connection.command(self.request(3, 9, 0))
    self.connection.command(self.request(4, 0, 0))  # a ping between pages keeps the current document
    self.connection.command(self.request(5, 11, 1))
    self.assertEqual(activity.call_count, 2)
    with patch("bluepilot.system.bluetooth.diagnostics.device_status", return_value={"state": "idle"}):
      self.connection.command(self.request(6, 8, 0))
    self.connection.command(self.request(7, 11, 1))
    with patch("bluepilot.backend.companion_exports.list_exports", return_value={"jobs": []}):
      self.connection.command(self.request(8, 43, 0))
    self.connection.command(self.request(9, 11, 1))
    with patch.object(session.pairing, "parked", return_value=False), self.assertRaises(PermissionError):
      self.connection.command(self.request(10, session.ROUTE_PART, 0))
    self.assertEqual(activity.call_count, 2)

  def test_authentication_settings_and_replay(self):
    original = self.connection.reply(self.connection.settings())
    self.assertEqual(self.decode(0, original), bytes([5]))
    self.assertEqual(original.hex(), "df28a1093d030d057dfe97831c57e3ac88")
    self.assertEqual(self.decode(0, self.connection.hello()), bytes([5, session.PARKED_CAPABILITIES, session.EXTENDED_CAPABILITIES, session.MORE_CAPABILITIES,
                                                                     session.STEERING_DATABASE_CAPABILITY]))
    command = self.request(1, 1, 0)
    self.connection.command(command)
    self.params.put_bool.assert_called_once_with("BPHideOnroadBorder", True, block=True)
    with self.assertRaises(PermissionError):
      self.connection.command(command)
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(2, 1, 0)[:-1] + b"\0")
    self.params.get_bool.side_effect = lambda key: False
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(3, 1, 0))
    self.assertEqual(self.params.put_bool.call_count, 1)

  def test_routes_fit_a_gatt_attribute_and_continue_from_the_offset(self):
    routes = [{"baseName": f"2026-11-21--08-12-0{index}", "timestamp": "2026-11-21T08:12:00",
               "segments": 3, "cameras": {"lq", "front"}} for index in range(8)]
    with patch("bluepilot.backend.companion.recording_index", return_value=routes) as index:
      reply = self.connection.command(self.request(1, 4, 0))
      self.assertLessEqual(len(reply), 512)
      first = json.loads(self.decode(1, reply))
      self.assertTrue(first["routes"])
      self.assertIsNotNone(first["nextOffset"])
      reply = self.connection.command(self.request(2, 4, first["nextOffset"]))
      self.assertLessEqual(len(reply), 512)
      second = json.loads(self.decode(2, reply))
      self.assertEqual(second["routes"][0]["baseName"], routes[first["nextOffset"]]["baseName"])
      index.assert_called_once()

  def test_route_search_finds_older_records_and_keeps_handles_stable_across_filters(self):
    from bluepilot.backend.companion_catalog import SEARCH_HANDLE_BASE

    trusted = bond.Bond(uuid4(), self.secret)
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
    recent = [{"baseName": f"2026-12-08--14-24-{index:02}", "timestamp": f"2026-12-08T14:24:{index:02}",
               "segments": 3, "cameras": {"front"}} for index in reversed(range(42))]
    old = {"baseName": "2026-11-04--07-30-00", "timestamp": "2026-11-04T07:30:00", "segments": 2, "cameras": {"wide"}}
    attached = {"baseName": "2026-12-09--07-15-00", "timestamp": "2026-12-09T07:15:00",
                "segments": 1, "cameras": {"wide"}, "storage": "external"}
    query_key = hmac.digest(self.secret, session.ROUTE_QUERY_KEY + self.nonce, "sha256")
    cipher = AESGCM(query_key)
    sequence = 0

    def command(operation, argument, fragment=b""):
      nonlocal sequence
      sequence += 1
      request = self.request(sequence, operation, argument, fragment)
      return self.decode(sequence, self.connection.command(request))

    def search(query, chunk_size):
      request = json.dumps(query).encode()
      sealed = cipher.encrypt((sequence + 1).to_bytes(12, "big"), request, session.ROUTE_QUERY_AAD)
      self.assertNotIn(request, sealed)
      reply = command(48, len(sealed), sealed[:chunk_size])
      for offset in range(chunk_size, len(sealed), chunk_size or 3):
        self.assertEqual(reply, b"")
        chunk = sealed[offset:offset + (chunk_size or 3)]
        if chunk_size:
          reply = command(49, 0, chunk)
        else:
          reply = command(49, int.from_bytes(chunk.ljust(3, b"\0"), "big"))
      return json.loads(reply)

    with (patch.object(bond, "phones", return_value=(trusted,)),
          patch("bluepilot.backend.companion.recording_index",
                side_effect=[[*recent, old], [old, *recent], [attached, *recent], [attached, *recent, old]]),
          patch("bluepilot.backend.companion.route_thumbnail", return_value=b"preview") as thumbnail):
      page = json.loads(command(4, 0))
      self.assertTrue(page["search"])
      self.assertNotIn(old["baseName"], [row["baseName"] for row in page["routes"]])
      first = search({"text": "Nov 4", "camera": "wide"}, 0)
      self.assertEqual(first["total"], 1)
      older = first["routes"][0]
      self.assertEqual(older["catalogIndex"], SEARCH_HANDLE_BASE + len(recent))
      self.assertEqual(older["baseName"], old["baseName"])
      self.assertEqual(search({"names": [old["baseName"]], "text": "2026-11-04"}, 17)["routes"], [older])
      self.assertEqual(search({"text": "2026-04-11"}, 100)["total"], 0)
      first = search({"camera": "front", "oldest": True}, 100)
      second = search({"camera": "front", "oldest": True, "offset": first["nextOffset"]}, 100)
      self.assertEqual(first["total"], len(recent))
      self.assertEqual([row["timestamp"] for row in first["routes"] + second["routes"]],
                       [row["timestamp"] for row in list(reversed(recent))[:len(first["routes"]) + len(second["routes"])]])
      command(4, 0)
      self.assertEqual(json.loads(command(28, older["catalogIndex"])[2:])["route"], old["baseName"])
      self.assertEqual(thumbnail.call_args.args[1], old["baseName"])
      self.assertEqual(command(62, 0), b"")
      external = search({"camera": "wide"}, 0)["routes"]
      self.assertEqual([row["baseName"] for row in external], [attached["baseName"]])
      self.assertNotEqual(external[0]["catalogIndex"], older["catalogIndex"])
      self.assertEqual(search({"names": [old["baseName"]]}, 0)["total"], 0)
      with self.assertRaises(ValueError):
        command(28, older["catalogIndex"])
      self.assertEqual(json.loads(command(28, 0)[2:])["route"], old["baseName"])
      self.assertEqual(command(62, 0), b"")
      order = search({"names": [attached["baseName"], old["baseName"]], "oldest": True}, 0)["routes"]
      self.assertEqual([row["catalogIndex"] for row in order], [older["catalogIndex"], external[0]["catalogIndex"]])

  def test_software_tools_are_local_paired_and_confirmed_in_the_same_session(self):
    tools = session.software_tools
    assert isinstance(self.params, Mock)
    self.assertEqual(session.MORE_CAPABILITIES & 32, 32)
    for operation in tools.COMMANDS:
      self.assertFalse(session.remote_allowed(operation, 0))
      with self.assertRaises(PermissionError):
        self.connection.command(self.request(1, operation, 0))
    self.params.get.side_effect = {"GitBranch": "bp-dev", "UpdaterState": "idle"}.get
    self.connection._trusted = Mock()
    with patch.object(bond, "trusted", return_value=True), patch.object(tools.software_repair, "busy", return_value=False):
      n, listing = self.document(1, tools.TOOLS, 0)
      self.assertEqual(listing["revision"], 1)
      n, plan = self.document(n, tools.ARM, tools.ACTIONS.index("uninstall"))
      self.params.put_bool.assert_not_called()
      n, reply = self.document(n, tools.CONFIRM, plan["token"])
      self.assertTrue(reply["accepted"])
      self.params.put_bool.assert_called_once_with("DoUninstall", True, block=True)
      self.assertRegex(self.document(n, tools.CONFIRM, plan["token"])[1]["error"], "Confirmation expired")

  def test_mount_level_is_for_a_paired_parked_phone_and_releases_on_close(self):
    self.assertTrue(self.decode(0, self.connection.hello())[3] & session.MOUNT_LEVEL_CAPABILITY)
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(1, session.MOUNT_LEVEL, 0))
    self.connection._trusted = Mock()
    self.connection._level = Mock()
    self.connection._level.sample.return_value = b"\x00\x64\xff\x9c"
    with patch.object(bond, "trusted", return_value=True):
      response = self.connection.command(self.request(2, session.MOUNT_LEVEL, 0))
      self.assertEqual(self.decode(2, response), struct.pack(">hh", 100, -100))
      self.connection.command(self.request(3, session.MOUNT_LEVEL, 1))
      self.connection._level.close.assert_called_once()
      with patch.object(session.pairing, "parked", return_value=False), self.assertRaises(PermissionError):
        self.connection.command(self.request(4, session.MOUNT_LEVEL, 0))
      self.connection._level.sample.assert_called_once()
      self.connection.close()
      self.assertEqual(self.connection._level.close.call_count, 2)

  def test_remote_access_is_set_up_by_a_paired_parked_phone(self):
    self.assertTrue(self.decode(0, self.connection.hello())[3] & session.TAILNET_CAPABILITY)
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(1, session.TAILNET, 0))
    self.connection._trusted = Mock()
    shm = self.enterContext(tempfile.TemporaryDirectory())
    with patch.dict(os.environ, {"BP_COMPANION_TAILNET_SHM": shm, "BP_COMPANION_TAILNET_DIR": shm}), patch.object(bond, "trusted", return_value=True):
      sequence, status = self.document(2, session.TAILNET, 0)
      refused = status.pop("remoteRefused")
      self.assertEqual(status, {"enabled": False, "signOutPending": False, "state": tailnet.STOPPED, "port": tailnet.PORT,
                                "remoteSettings": False, "signedIn": False})
      from bluepilot.backend import companion_settings
      self.assertEqual(refused, sorted(companion_settings.handle_for(key) for key in ("SshEnabled", "GithubUsername",
                                                                                      "EnableCopyparty", "EnableGithubRunner")))
      self.params.put_bool.assert_not_called()
      sequence, _ = self.document(sequence, session.TAILNET, 1)
      self.assertEqual(self.params.put_bool.call_args_list, [call(tailnet.PARAM, True)])
      sequence, _ = self.document(sequence, session.TAILNET, 2)
      self.assertEqual(self.params.put_bool.call_args_list[-1], call(tailnet.PARAM, False))
      sequence, _ = self.document(sequence, session.TAILNET, 3)
      self.assertEqual(self.params.put_bool.call_args_list[-2:], [call(tailnet.PARAM, False), call(tailnet.SIGN_OUT, True)])
      with self.assertRaises(ValueError):
        self.connection.command(self.request(sequence, session.TAILNET, 4))
      with patch.object(session.pairing, "parked", return_value=False), self.assertRaises(PermissionError):
        self.connection.command(self.request(sequence + 1, session.TAILNET, 0))

  def test_remote_access_media_listens_on_loopback_and_gives_the_tailnet_address(self):
    identity = bond.Bond(uuid4(), self.secret)
    connection = session.Session(self.secret, self.nonce, self.params, trusted=identity)
    connection.tailnet_host = "100.101.102.103"
    self.addCleanup(connection.close)
    with (patch.object(bond, "phones", return_value=(identity,)),
          patch("bluepilot.backend.network.utils.get_wifi_ip", return_value="192.168.1.20"),
          patch("bluepilot.system.bluetooth.parked_cameras.request") as asked):
      origin, proof_key = connection._download_peer()
      self.assertTrue(origin.startswith("http://100.101.102.103:"), origin)
      host, port = connection._lan_media.server_address
      self.assertEqual(host, "127.0.0.1")
      client = HTTPConnection(host, port, timeout=2)
      self.addCleanup(client.close)
      nonce = bytes(range(16))
      client.request("GET", f"/api/companion/proof?nonce={nonce.hex()}")
      self.assertEqual(json.load(client.getresponse()), {"proof": hmac.digest(proof_key, nonce, "sha256").hex()})
      # neither the comma's hotspot nor live video reaches a phone that is elsewhere
      self.assertEqual(json.loads(connection._start_hotspot())["code"], "remote_access")
      self.assertIsNone(connection._hotspot)
      self.assertEqual(connection._start_parked_camera("road")["code"], "remote_access")
      asked.assert_not_called()
      # the screen mirror is look-only from afar
      grant = connection._screen_grant()
      self.assertTrue(grant["address"].startswith("http://100.101.102.103:"), grant)
      self.assertIsNone(connection._screen.touch)

  def test_remote_access_sessions_send_only_the_remote_commands(self):
    self.connection.tailnet_host = "100.101.102.103"
    self.connection._trusted = Mock()
    locked = [(1, 0), (6, 0), (7, 0), (13, 2), (20, 0), (23, 0), (24, 1), (25, 0), (26, 0), (27, 2), (60, 1), (68, 0),
              (session.SETTINGS_WRITE, 0), (session.SETTINGS_RESTORE, 0), (86, 0), (87, 0), (89, 0), (session.MAPS_SELECT, 0),
              (session.MAPS_REQUEST, 1), (session.SUBMODULE_SYNC, 0), (session.CAMERA_START, 0), (session.PHONE_HOTSPOT, 1),
              (session.PHONE_HOTSPOT, 4), (session.PHONE_HOTSPOT, 5),
              (session.PHONE_HOTSPOT_SAVE, 0), (session.WIFI, 1), (session.WIFI_CHANGE, 0), (session.WIFI_RESULT, 0),
              (session.REPLAY_START, 0), (session.MOUNT_LEVEL, 0), (200, 0)]
    with patch.object(bond, "trusted", return_value=True):
      for sequence, (operation, argument) in enumerate(locked, 1):
        with self.subTest(operation=operation, argument=argument), self.assertRaisesRegex(PermissionError, "near the comma"):
          self.connection.command(self.request(sequence, operation, argument))
      # reading still works, and the refusals left the session open
      shm = self.enterContext(tempfile.TemporaryDirectory())
      with patch.dict(os.environ, {"BP_COMPANION_TAILNET_SHM": shm, "BP_COMPANION_TAILNET_DIR": shm}):
        _, status = self.document(len(locked) + 1, session.TAILNET, 0)
      self.assertEqual(status["port"], tailnet.PORT)
    for operation, argument in ((4, 0), (8, 0), (11, 2), (14, 1), (44, 3), (66, 1), (session.SCREEN_GRANT, 0), (80, 0),
                                (88, 0), (0, 0), (27, 0), (session.PHONE_HOTSPOT, 0), (session.WIFI, 0)):
      self.assertTrue(session.remote_allowed(operation, argument), (operation, argument))

  def test_remote_lists_match_the_app(self):
    # bluepilot-companion keeps the same lists (src/comma/remoteAccess.ts, checked in remoteAccess.test.ts) so it grays
    # out what the comma refuses from afar: change both together.
    self.assertEqual(sorted(session.REMOTE_COMMANDS), [
      4, 8, 9, 10, 11, 12, 14, 15, 16, 17, 19, 21, 22, 28, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 48, 49, 50,
      51, 52, 53, 54, 56, 61, 62, 63, 64, 65, 66, 67, 72, 80, 81, 82, 83, 84, 85, 88, 96, 99, 100, 101, 103, 105, 119,
      120, 129, 130, 134])
    self.assertEqual({operation: list(arguments) for operation, arguments in session.REMOTE_ARGUMENTS.items()},
                     {0: [0], 24: [0], 27: [0, 1], 55: [0, 1], 107: [0, 2], 110: [0]})
    self.assertEqual(sorted(session.REMOTE_SETTINGS_COMMANDS), [1, 2, 3, 13, 60, 73, 74, 75, 76])

  def test_steering_database_is_a_paired_read_that_changes_nothing(self):
    from bluepilot.system.bluetooth import steering_database

    self.assertEqual((session.STEERING_DATABASE, session.STEERING_DATABASE_CAPABILITY), (134, 2))
    self.assertTrue(self.decode(0, self.connection.hello())[4] & session.STEERING_DATABASE_CAPABILITY)
    shown = {"revision": 1, "recorded": False, "level": "Not read"}
    with patch.object(steering_database, "snapshot", return_value=shown) as snapshot, patch.object(bond, "trusted", return_value=True):
      with self.assertRaisesRegex(PermissionError, "Pair before"):
        self.connection.command(self.request(1, session.STEERING_DATABASE, 0))
      snapshot.assert_not_called()
      self.connection._trusted = Mock()
      with self.assertRaisesRegex(ValueError, "Unknown Bluetooth command"):
        self.connection.command(self.request(1, session.STEERING_DATABASE, 1))
      with self.assertRaisesRegex(ValueError, "Unexpected Bluetooth command data"):
        self.connection.command(self.request(1, session.STEERING_DATABASE, 0, b"data"))
      sequence, document = self.document(1, session.STEERING_DATABASE, 0)
      self.assertEqual(document, shown)
      snapshot.assert_called_once_with(self.params)
      # a remote access session reads it too, as it reads Device health
      self.connection.tailnet_host = "100.101.102.103"
      self.assertTrue(session.remote_allowed(session.STEERING_DATABASE, 0))
      self.assertEqual(self.document(sequence, session.STEERING_DATABASE, 0)[1], shown)
    self.params.put.assert_not_called()
    self.params.put_bool.assert_not_called()
    self.params.remove.assert_not_called()

  def test_steering_database_is_refused_once_the_comma_drives(self):
    self.connection._trusted = Mock()
    with patch.object(bond, "trusted", return_value=True), patch("bluepilot.system.bluetooth.pairing.parked", return_value=False), \
         self.assertRaisesRegex(PermissionError, "session unavailable"):
      self.connection.command(self.request(1, session.STEERING_DATABASE, 0))

  def test_settings_changes_from_afar_follow_the_commas_own_switch(self):
    self.connection.tailnet_host = "100.101.102.103"
    writes = [1, 13, 60, *session.SETTINGS_WRITES]
    for operation in writes:
      self.assertFalse(self.connection._remote_allowed(operation, 0), operation)
    self.params.get_bool.side_effect = lambda key: key in ("IsOffroad", tailnet.REMOTE_SETTINGS)
    for operation in writes:
      self.assertTrue(self.connection._remote_allowed(operation, 0), operation)
    # the switch opens settings and nothing else
    for operation in (7, 20, 23, 26, 68, 86, 89, session.CAMERA_START, session.MOUNT_LEVEL, session.WIFI_CHANGE):
      self.assertFalse(self.connection._remote_allowed(operation, 0), operation)

  def test_the_commas_page_sees_which_phone_is_connected_and_how(self):
    from bluepilot.system.bluetooth import links

    identity = bond.Bond(uuid4(), self.secret, id="phone-a")
    connection = session.Session(self.secret, self.nonce, self.params, trusted=identity)
    remote = session.Session(self.secret, self.nonce, self.params, trusted=identity)
    remote.tailnet_host = "100.101.102.103"
    with patch.object(bond, "trusted", return_value=True):
      connection.command(self.request(1, 0, 0))
      self.assertEqual(links.read(), [{"phone": "phone-a", "via": links.BLUETOOTH}])
      remote.command(self.request(1, 0, 0))
      self.assertEqual(sorted(link["via"] for link in links.read()), [links.BLUETOOTH, links.TAILSCALE])
      connection.close()
      self.assertEqual(links.read(), [{"phone": "phone-a", "via": links.TAILSCALE}])
      # a session the phone stopped using drops out once it would have closed
      self.assertEqual(links.read(now=time.monotonic() + links.IDLE_SECONDS + links.REFRESH_SECONDS + 1), [])
      remote.close()
      self.assertEqual(links.read(), [])

  def test_route_refresh_requires_a_parked_bond(self):
    with patch("bluepilot.backend.companion.recording_index", return_value=[]) as scan:
      with self.assertRaises(PermissionError):
        self.connection.command(self.request(1, 62, 0))
      trusted = bond.Bond(uuid4(), self.secret)
      self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
      with patch.object(bond, "phones", return_value=(trusted,)):
        with patch.object(session.pairing, "parked", return_value=False), self.assertRaises(PermissionError):
          self.connection.command(self.request(1, 62, 0))
        scan.assert_not_called()
        self.assertEqual(self.decode(1, self.connection.command(self.request(1, 62, 0))), b"")
        scan.assert_called_once()

  def test_route_search_denies_enrollment_and_invalid_ciphertext(self):
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(1, 48, 17, bytes(17)))
    trusted = bond.Bond(uuid4(), self.secret)
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
    with patch.object(bond, "phones", return_value=(trusted,)):
      with self.assertRaisesRegex(ValueError, "authentication"):
        self.connection.command(self.request(1, 48, 17, bytes(17)))
      with self.assertRaisesRegex(ValueError, "before continuing"):
        self.connection.command(self.request(2, 49, 0))
      with self.assertRaisesRegex(ValueError, "Unexpected"):
        self.connection.command(self.request(3, 4, 0, b"extra"))

  def test_phone_hotspot_picker_only_works_for_a_paired_phone_while_parked(self):
    trusted = bond.Bond(uuid4(), self.secret)
    with (patch.object(bond, "phones", return_value=(trusted,)),
          patch("bluepilot.system.bluetooth.phone_hotspot.nearby", return_value={"names": ["Test"]}) as nearby,
          patch("bluepilot.system.bluetooth.phone_hotspot.request_scan", return_value={"requested": True}) as scan):
      for argument in (2, 3):
        with self.assertRaises(PermissionError):
          self.connection.command(self.request(1, session.PHONE_HOTSPOT, argument))
      self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
      with patch.object(session.pairing, "parked", return_value=False):
        for argument in (2, 3):
          with self.assertRaises(PermissionError):
            self.connection.command(self.request(1, session.PHONE_HOTSPOT, argument))
      nearby.assert_not_called()
      scan.assert_not_called()
      self.assertEqual(self.document(1, session.PHONE_HOTSPOT, 3)[1], {"requested": True})
      self.assertEqual(self.document(2, session.PHONE_HOTSPOT, 2)[1], {"names": ["Test"]})

  def test_phone_hotspot_trial_needs_a_paired_phone_over_bluetooth(self):
    trusted = bond.Bond(uuid4(), self.secret)
    with (patch.object(bond, "phones", return_value=(trusted,)),
          patch("bluepilot.system.bluetooth.phone_hotspot.TRIAL") as trial):
      trial.step.return_value = {"state": "joining"}
      trial.end.return_value = {"restored": True}
      for argument in (4, 5):
        with self.assertRaises(PermissionError):
          self.connection.command(self.request(1, session.PHONE_HOTSPOT, argument))
      self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
      self.connection.over_wifi = True
      self.assertEqual(self.document(1, session.PHONE_HOTSPOT, 4)[1]["code"], "bluetooth_only")
      self.assertEqual(self.document(2, session.PHONE_HOTSPOT, 5)[1]["code"], "bluetooth_only")
      trial.step.assert_not_called()
      trial.end.assert_not_called()
      self.connection.over_wifi = False
      self.assertEqual(self.document(3, session.PHONE_HOTSPOT, 4)[1], {"state": "joining"})
      self.assertEqual(trial.step.call_args.args, (self.connection.credential_valid,))
      self.assertEqual(self.document(4, session.PHONE_HOTSPOT, 5)[1], {"restored": True})
      trial.end.assert_called_once()
      with patch.object(session.pairing, "parked", return_value=False), self.assertRaises(PermissionError):
        self.connection.command(self.request(5, session.PHONE_HOTSPOT, 4))
      self.assertEqual(trial.step.call_count, 1)

  def test_phone_hotspot_save_is_sealed_and_reads_back_without_the_password(self):
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(1, session.PHONE_HOTSPOT, 0))
    trusted = bond.Bond(uuid4(), self.secret)
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
    cipher = AESGCM(hmac.digest(self.secret, session.PHONE_HOTSPOT_KEY + self.nonce, "sha256"))
    sequence = 0

    def command(operation, argument, fragment=b""):
      nonlocal sequence
      sequence += 1
      return self.decode(sequence, self.connection.command(self.request(sequence, operation, argument, fragment)))

    def save(value, chunk_size):
      plain = json.dumps(value).encode()
      sealed = cipher.encrypt((sequence + 1).to_bytes(12, "big"), plain, session.PHONE_HOTSPOT_AAD)
      self.assertNotIn(b"correct horse", sealed)
      reply = command(session.PHONE_HOTSPOT_SAVE, len(sealed), sealed[:chunk_size])
      for offset in range(chunk_size, len(sealed), chunk_size or 3):
        self.assertEqual(reply, b"")
        chunk = sealed[offset:offset + (chunk_size or 3)]
        reply = (command(session.PHONE_HOTSPOT_MORE, 0, chunk) if chunk_size else
                 command(session.PHONE_HOTSPOT_MORE, int.from_bytes(chunk.ljust(3, b"\0"), "big")))
      return json.loads(reply[2:])

    status = {"configured": True, "ssid": "Truck phone", "connected": False}
    with (patch.object(bond, "phones", return_value=(trusted,)),
          patch("bluepilot.system.bluetooth.phone_hotspot.save", return_value=status) as saved,
          patch("bluepilot.system.bluetooth.phone_hotspot.status", return_value=status),
          patch("bluepilot.system.bluetooth.phone_hotspot.forget", return_value={"configured": False}) as forgot):
      for chunk_size in (40, 0):
        self.assertEqual(save({"ssid": "Truck phone", "password": "correct horse"}, chunk_size), status)
        saved.assert_called_with("Truck phone", "correct horse")
      saved.side_effect = ValueError("The hotspot password must be 8 to 63 characters")
      self.assertEqual(save({"ssid": "Truck phone", "password": "short"}, 40), {"error": str(saved.side_effect)})
      with self.assertRaisesRegex(ValueError, "Invalid hotspot"):
        save({"ssid": "Truck phone"}, 40)
      sequence += 1
      _, value = self.document(sequence, session.PHONE_HOTSPOT, 0)
      self.assertEqual(value, {**status, "picker": True, "trial": True})
      _, value = self.document(sequence + 1, session.PHONE_HOTSPOT, 1)
      self.assertEqual(value, {"configured": False})
      forgot.assert_called_once()
      with self.assertRaisesRegex(ValueError, "authentication"):
        self.connection.command(self.request(sequence + 2, session.PHONE_HOTSPOT_SAVE, 17, bytes(17)))
      with self.assertRaisesRegex(ValueError, "Invalid hotspot size"):
        self.connection.command(self.request(sequence + 3, session.PHONE_HOTSPOT_SAVE, session.MAX_PHONE_HOTSPOT + 1))
    self.assertTrue(session.EXTENDED_CAPABILITIES & session.PHONE_HOTSPOT_CAPABILITY)

  def test_saved_pairing_survives_and_rejects_a_replayed_challenge(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      (root / "IsOffroad").write_text("1")
      with (patch.object(bond, "BOND_FILE", root / "bond.json"),
            patch.object(bond.setup, "STATE", root),
            patch.object(session.pairing, "PARAMS", root),
            patch.object(session.pairing, "LOCK", root / "pairing.lock"),
            patch("openpilot.common.params.Params", return_value=self.params)):
        saved = bond.enroll(uuid4())
        self.assertEqual(bond.phones(), (saved,))
        self.assertEqual((root / f"bond-{saved.id}.json").stat().st_mode & 0o777, 0o600)
        challenge = bytes(range(16))
        tag = hmac.digest(saved.secret, session.RECONNECT_REQUEST + challenge + self.nonce, "sha256")[:12]
        connection, reply = session.reconnect(saved, challenge, self.nonce + tag)
        key = hmac.digest(saved.secret, session.RESPONSE_KEY + challenge + self.nonce, "sha256")
        self.assertEqual(AESGCM(key).decrypt(bytes(12), reply, session.RESPONSE_AAD),
                         bytes([5, session.PARKED_CAPABILITIES, session.EXTENDED_CAPABILITIES, session.MORE_CAPABILITIES,
                                session.STEERING_DATABASE_CAPABILITY]))
        with self.assertRaises(PermissionError):
          session.reconnect(saved, bytes(16), self.nonce + tag)
        with patch.object(session.pairing, "parked", return_value=False):
          bond.revoke()
        self.assertFalse(connection.credential_valid())
        with self.assertRaises(PermissionError):
          session.reconnect(saved, challenge, self.nonce + tag)

  def test_route_documents_preserve_clip_numbers_and_limit_access_to_the_selected_route(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      route = "2026-11-21--08-12-00"
      for number in (0, 2):
        clip = root / f"{route}--{number}"
        clip.mkdir()
        (clip / "qcamera.ts").touch()
      (root / f"{route}--3").symlink_to(clip, target_is_directory=True)
      telemetry = {"duration": 21.7, "events": [], "points": [{"time": second, "speedMps": 13.5} for second in range(22)]}
      with (patch("bluepilot.backend.config.ROUTES_DIR", directory),
            patch("bluepilot.backend.companion.cached_route_summary", return_value={"distance": "1.4 mi"}),
            patch("bluepilot.backend.companion.clip_telemetry", return_value=telemetry) as read):
        self.connection.command(self.request(1, 4, 0))
        sequence, overview = self.document(2, 9, 0)
        self.assertEqual(overview["clips"], [{"number": 0, "cameras": ["lq"]}, {"number": 2, "cameras": ["lq"]}])
        self.assertEqual(overview["details"]["distance"], "1.4 mi")
        self.assertTrue(overview["activityTimeline"])
        self.assertTrue(overview["routeMetrics"])
        with self.assertRaises(ValueError):
          self.connection.command(self.request(sequence, 10, 3 << 2))
        sequence, decoded = self.document(sequence, 10, 2 << 2)
        self.assertEqual(decoded, telemetry)
        read.assert_called_once_with(clip, "lq")
        self.assertNotIn("clipThumbnails", overview)
        with self.assertRaises(PermissionError):
          self.connection.command(self.request(sequence, 72, 2))
        credential = bond.Bond(uuid4(), self.secret)
        self.connection._trusted = credential
        with (patch.object(bond, "phones", return_value=(credential,)),
              patch("bluepilot.backend.companion.clip_thumbnail", return_value=b"frame") as thumbnail):
          sequence, bonded_overview = self.document(sequence, 9, 0)
          self.assertTrue(bonded_overview["clipThumbnails"])
          with self.assertRaises(ValueError):
            self.connection.command(self.request(sequence, 72, 3))
          sequence, preview = self.document(sequence, 72, 2)
          self.assertEqual(preview, {"route": route, "clip": 2, "jpeg": "ZnJhbWU="})
          thumbnail.assert_called_once_with(clip)
        self.connection._trusted = None
        with self.assertRaises(ValueError):
          self.connection.command(self.request(sequence, 11, 0))
        with patch("bluepilot.system.bluetooth.pairing.parked", return_value=False), self.assertRaises(PermissionError):
          self.connection.command(self.request(sequence, 8, 0))

  def test_only_a_paired_phone_gets_the_drives_comma_connect_page(self):
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    route = "0000002a--e1f5b2d4c3"
    (root / f"{route}--0").mkdir()
    values = {"DongleId": "0123456789abcdef", "PrimeType": 0}
    with patch("bluepilot.backend.config.ROUTES_DIR", str(root)), patch.object(self.params, "get", side_effect=values.get):
      self.connection.command(self.request(1, 4, 0))
      sequence, overview = self.document(2, 9, 0)
      self.assertNotIn("connect", overview)
      credential = bond.Bond(uuid4(), self.secret)
      self.connection._trusted = credential
      with patch.object(bond, "phones", return_value=(credential,)):
        sequence, overview = self.document(sequence, 9, 0)
        self.assertEqual(overview["connect"], f"https://connect.comma.ai/0123456789abcdef/{route}")
        values["PrimeType"] = -1
        _, overview = self.document(sequence, 9, 0)
        self.assertNotIn("connect", overview)

  def test_recording_priority_uses_the_parked_bonds_selected_drive(self):
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    keep, other = "2026-12-01--12-00-00", "2026-12-01--13-00-00"
    segments = [f"{keep}--0", f"{keep}--3", f"{other}--0"]
    for name in segments:
      (root / name).mkdir()
    with (patch("bluepilot.backend.config.ROUTES_DIR", str(root)),
          patch.object(recording_retention, "MARKERS", root / "priority"),
          patch.object(deleter, "has_preserve_xattr", return_value=False)):
      self.connection.command(self.request(1, 4, 0))
      keep_index = next(index for index, route in enumerate(self.connection._routes) if route["baseName"] == keep)
      other_index = 1 - keep_index
      sequence, overview = self.document(2, 9, keep_index)
      self.assertNotIn("keepLonger", overview)
      with self.assertRaises(PermissionError):
        self.connection.command(self.request(sequence, 50, keep_index))
      credential = bond.Bond(uuid4(), self.secret)
      self.connection._trusted = credential
      with patch.object(bond, "phones", return_value=(credential,)):
        with self.assertRaises(ValueError):
          self.connection.command(self.request(sequence, 50, other_index))
        with patch.object(self.params, "get_bool", return_value=False, side_effect=None), self.assertRaises(PermissionError):
          self.connection.command(self.request(sequence, 50, keep_index))
        for operation, expected in ((50, True), (50, True), (51, False), (51, False)):
          response = self.connection.command(self.request(sequence, operation, keep_index))
          self.assertEqual(json.loads(self.decode(sequence, response)), {"route": keep, "keepLonger": expected})
          sequence, overview = self.document(sequence + 1, 9, keep_index)
          self.assertIs(overview["keepLonger"], expected)
          self.assertEqual(deleter.get_preserved_segments(segments), set(segments[:2]) if expected else set())
        with self.assertRaises(ValueError):
          recording_retention.prioritize("../other", True)

  def test_catalog_and_selected_drive_follow_recordings_on_mounted_external_storage(self):
    from bluepilot.backend import companion

    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    internal, external = root / "internal", root / "external"
    split, archived = "2026-12-01--12-00-00", "2026-11-01--08-00-00"
    first, second = internal / f"{split}--0", external / f"{split}--1"
    for path in (first, second, external / f"{split}--0", external / f"{archived}--0"):
      path.mkdir(parents=True)
      (path / "qcamera.ts").write_bytes(b"recording")
    (external / f"{split}--0" / "dcamera.hevc").write_bytes(b"duplicate")
    (external / "outside--0").symlink_to(first, target_is_directory=True)
    trusted = bond.Bond(uuid4(), self.secret)
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
    with (patch("bluepilot.backend.config.ROUTES_DIR", internal),
          patch.object(companion, "external_recording_root", return_value=external) as mounted,
          patch.object(bond, "phones", return_value=(trusted,)),
          patch.object(companion, "clip_telemetry", return_value={"duration": 10}) as telemetry,
          patch.object(self.connection, "_download_peer", return_value=("http://192.168.0.54:8089", None)),
          patch("bluepilot.backend.companion_download.grant_clip", return_value={"token": "example"}) as grant):
      catalog = json.loads(self.decode(1, self.connection.command(self.request(1, 4, 0))))["routes"]
      self.assertEqual([(row["baseName"], row["segments"], row["storage"]) for row in catalog],
                       [(split, 2, "mixed"), (archived, 1, "external")])
      self.assertEqual(catalog[0]["cameras"], ["lq"])
      sequence, overview = self.document(2, 9, 0)
      self.assertEqual([part["number"] for part in overview["clips"]], [0, 1])
      sequence, _ = self.document(sequence, 10, 4)
      telemetry.assert_called_once_with(second, "lq")
      self.connection.command(self.request(sequence, 14, 1))
      grant.assert_called_once_with(second, trusted, None, None)
      mounted.return_value = None
      with self.assertRaises(ValueError):
        self.connection.command(self.request(sequence + 1, 14, 1))
      sequence, overview = self.document(sequence + 1, 9, 0)
      self.assertEqual([part["number"] for part in overview["clips"]], [0])

  def test_recording_storage_is_bound_to_the_open_parked_route(self):
    from bluepilot.backend import companion

    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    route, other = "2026-12-01--12-00-00", "2026-11-01--08-00-00"
    for name in (route, other):
      path = root / f"{name}--0"
      path.mkdir()
      (path / "qcamera.ts").write_bytes(b"fixture")
    with (patch("bluepilot.backend.config.ROUTES_DIR", root), patch.object(companion, "external_recording_root", return_value=None)):
      self.connection.command(self.request(1, 4, 0))
      sequence, overview = self.document(2, 9, 0)
      self.assertNotIn("storageReview", overview)
      with self.assertRaises(PermissionError):
        self.connection.command(self.request(sequence, 65, 0))
      trusted = bond.Bond(uuid4(), self.secret)
      self.connection._trusted = trusted
      with patch.object(bond, "phones", return_value=(trusted,)):
        sequence, overview = self.document(sequence, 9, 0)
        self.assertTrue(overview["storageReview"])
        with self.assertRaises(ValueError):
          self.connection.command(self.request(sequence, 65, 1))
        sequence, report = self.document(sequence, 65, 0)
        if report.get("pending"):
          self.connection._route_storage_job[1].result(timeout=2)
          sequence, report = self.document(sequence, 65, 0)
        self.assertEqual(report, {"route": route, "segments": 1, "missing": 0, "partial": False, "sources": [
          {"source": "internal", "copies": 1, "bytes": 7, "locked": 0},
        ]})
        with patch.object(self.params, "get_bool", side_effect=None, return_value=False), self.assertRaises(PermissionError):
          self.connection.command(self.request(sequence, 65, 0))

  def test_route_timeline_pages_use_only_the_selected_recording(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      for number in (0, 1, 2, 4, 5, 6, 7):
        (root / f"recording--{number}").mkdir()
      (root / "another--0").mkdir()
      unblock = Event()
      self.addCleanup(unblock.set)

      def read_timing(*_):
        unblock.wait(5)
        return {"startMs": 1000, "endMs": 2000}

      with (patch("bluepilot.backend.config.ROUTES_DIR", directory),
            patch("bluepilot.backend.companion.cached_route_summary", return_value={}),
            patch("bluepilot.backend.companion.clip_timing", side_effect=read_timing) as timing):
        with self.assertRaises(ValueError):
          self.connection.command(self.request(1, 33, 0))
        self.connection.command(self.request(1, 4, 0))
        index = next(index for index, item in enumerate(self.connection._routes) if item["baseName"] == "recording")
        sequence, overview = self.document(2, 9, index)
        self.assertTrue(overview["timeline"])
        sequence, pending = self.document(sequence, 33, 0)
        self.assertEqual(pending, {"route": "recording", "clips": [], "nextOffset": 0, "pending": True})
        self.assertEqual(self.decode(sequence, self.connection.command(self.request(sequence, 0, 0))), b"\x05")
        sequence += 1
        unblock.set()
        self.connection._timeline_job[2].result(timeout=2)
        sequence, first = self.document(sequence, 33, 0)
        self.assertEqual(first["route"], "recording")
        self.assertEqual([item["number"] for item in first["clips"]], [0, 1, 2, 4, 5, 6])
        sequence, last = self.document(sequence, 33, first["nextOffset"])
        if last.get("pending"):
          self.connection._timeline_job[2].result(timeout=2)
          sequence, last = self.document(sequence, 33, first["nextOffset"])
        self.assertIsNone(last["nextOffset"])
        self.assertEqual(last["clips"], [{"number": 7, "startMs": 1000, "endMs": 2000}])
        with self.assertRaises(ValueError):
          self.connection.command(self.request(sequence, 33, 7))
      self.assertEqual([call.args[0].name for call in timing.call_args_list], [f"recording--{number}" for number in (0, 1, 2, 4, 5, 6, 7)])

  def test_hotspot_requires_a_parked_bond_and_closes_on_command(self):
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(1, 26, 0))
    identity = bond.Bond(uuid4(), self.secret)
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=identity)
    self.params.get.return_value = None
    with (patch.object(bond, "phones", return_value=(identity,)),
          patch("bluepilot.system.bluetooth.software.snapshot", return_value={"busy": False}),
          patch("bluepilot.system.bluetooth.hotspot.Hotspot") as lease):
      lease.return_value.credentials.return_value = {"ssid": "test", "address": "http://172.29.165.1:8089"}
      lease.return_value.expired = False
      self.assertEqual(json.loads(self.decode(1, self.connection.command(self.request(1, 26, 0)))),
                       lease.return_value.credentials.return_value)
      self.connection.command(self.request(2, 26, 0))
      lease.return_value.start.assert_called_once()
      self.assertEqual(self.decode(3, self.connection.command(self.request(3, 27, 0))), b"")
      lease.return_value.close.assert_called_once()
      with patch.object(session.pairing, "parked", return_value=False), self.assertRaises(PermissionError):
        self.connection.command(self.request(4, 26, 0))

  def test_parked_hotspot_can_be_cancelled_while_networkmanager_is_blocked(self):
    identity = bond.Bond(uuid4(), self.secret)
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=identity)
    self.params.get.return_value = None
    entered = Event()
    resumed = Event()

    def command(sequence, operation, argument=0):
      return self.decode(sequence, self.connection.command(self.request(sequence, operation, argument)))

    def activate():
      entered.set()
      resumed.wait(3)

    with (patch.object(bond, "phones", return_value=(identity,)),
          patch("bluepilot.system.bluetooth.software.snapshot", return_value={"busy": False}),
          patch("bluepilot.system.bluetooth.hotspot.Hotspot") as lease):
      lease.return_value.start.side_effect = activate
      lease.return_value.origin = None
      try:
        self.assertEqual(json.loads(command(1, 26, 1)), {"pending": True})
        self.assertTrue(entered.wait(2))
        self.assertEqual(command(2, 0), self.connection.settings())
        self.assertEqual(json.loads(command(3, 27, 1)), {"pending": True})
        worker = self.connection._hotspot
        self.assertTrue(worker.cancelled)
        self.assertFalse(lease.call_args.args[0]())
        self.assertEqual(json.loads(command(4, 26, 1)), {"pending": True})
        self.assertEqual(self.connection._download_peer(), (None, None))
        lease.assert_called_once()
      finally:
        resumed.set()
        self.connection.close()
      self.assertEqual(json.loads(command(5, 27, 1)), {})
      lease.return_value.close.assert_called_once()

  def test_hotspot_video_grant_carries_the_active_network_proof(self):
    identity = bond.Bond(uuid4(), self.secret)
    connection = session.Session(self.secret, self.nonce, self.params, trusted=identity)
    self.addCleanup(connection.close)
    self.params.get.return_value = None
    self.recording_sources(connection, {0: ["lq"]})
    with (patch.object(bond, "phones", return_value=(identity,)),
          patch.object(hotspot.Hotspot, "start", hotspot.Hotspot._serve),
          patch.multiple(hotspot, ADDRESS="127.0.0.1", PORT=0),
          patch("bluepilot.system.bluetooth.software.snapshot", return_value={"busy": False}),
          patch("bluepilot.backend.companion_download.grant_clip", return_value={"token": "grant", "key": "key"})):
      lease = json.loads(self.decode(1, connection.command(self.request(1, 26, 0))))
      value = json.loads(self.decode(2, connection.command(self.request(2, 14, 0))))
      self.assertEqual(value["address"], lease["address"])
      self.assertEqual(value["proofKey"], lease["key"])
      client = HTTPConnection(value["address"].removeprefix("http://"), timeout=2)
      self.addCleanup(client.close)
      nonce = bytes(range(16))
      client.request("GET", f"/api/companion/proof?nonce={nonce.hex()}")
      response = client.getresponse()
      self.assertEqual(response.status, 200)
      self.assertEqual(json.load(response)["proof"], hmac.digest(bytes.fromhex(value["proofKey"]), nonce, "sha256").hex())

  def test_shared_wifi_media_listener_is_tied_to_the_paired_session(self):
    identity = bond.Bond(uuid4(), self.secret)
    connection = session.Session(self.secret, self.nonce, self.params, trusted=identity)
    self.addCleanup(connection.close)
    self.recording_sources(connection, {0: ["lq"]})
    with (patch.object(bond, "phones", return_value=(identity,)) as saved,
          patch("bluepilot.backend.network.utils.get_wifi_ip", return_value="127.0.0.1"),
          patch("bluepilot.backend.companion_download.grant_clip", return_value={"token": "grant", "key": "key"})):
      value = json.loads(self.decode(1, connection.command(self.request(1, 14, 0))))
      origin = value["address"].removeprefix("http://")
      client = HTTPConnection(origin, timeout=2)
      self.addCleanup(client.close)
      nonce = bytes(range(16))
      path = f"/api/companion/proof?nonce={nonce.hex()}"
      client.request("GET", path)
      response = client.getresponse()
      self.assertEqual(response.status, 200)
      proof = hmac.digest(bytes.fromhex(value["proofKey"]), nonce, "sha256").hex()
      self.assertEqual(json.load(response), {"proof": proof})
      client.request("GET", "/api/companion/download")
      response = client.getresponse()
      self.assertEqual(response.status, 403)
      response.read()
      saved.return_value = ()
      client.request("GET", path)
      response = client.getresponse()
      self.assertEqual(response.status, 403)
      response.read()
      self.assertTrue(connection.network_expired())
      connection.close_expired_networks()
      self.assertIsNone(connection._lan_media)

  def test_trim_range_binds_to_one_clip_and_is_consumed_on_authorization(self):
    self.connection._active_clips = {2: (Path("recording--2"), ["lq"])}
    with patch.object(self.connection, "_download", return_value=b'{}') as download:
      with self.assertRaises(ValueError):
        self.connection.command(self.request(1, 15, (3 << 9) | 12))
      self.assertEqual(self.decode(1, self.connection.command(self.request(1, 15, (2 << 9) | 12))), b'')
      self.connection.command(self.request(2, 16, 24))
      download.assert_called_once_with(2, (12, 24))
      with self.assertRaises(ValueError):
        self.connection.command(self.request(3, 16, 30))

  def test_preview_authorization_requires_a_paired_session_and_recorded_camera(self):
    from bluepilot.backend.companion_download import CameraPreview

    source, _ = self.recording_sources(self.connection, {2: ["lq", "wide"]})[2]
    with self.assertRaises(ValueError):
      self.connection.command(self.request(1, 54, (2 << 2) | 2))
    credential = bond.Bond(uuid4(), self.secret)
    self.connection._trusted = credential
    with (patch.object(bond, "phones", return_value=(credential,)),
          patch("bluepilot.backend.companion_download.full_resolution_available", return_value=True),
          patch("bluepilot.backend.companion_download.grant_clip", return_value={"camera": "wide"}) as grant,
          patch.object(self.connection, "_download_peer", return_value=("http://192.168.0.54:8089", None)) as peer):
      with self.assertRaises(ValueError):
        self.connection.command(self.request(1, 54, (2 << 2) | 3))
      self.connection.command(self.request(1, 54, (2 << 2) | 2))
      peer.assert_called_once_with()
      grant.assert_called_once_with(source, credential, CameraPreview("wide"), None)

  def test_route_log_metadata_and_grants_are_bound_to_the_parked_paired_selection(self):
    source, _ = self.recording_sources(self.connection, {2: ["lq"]})[2]
    self.connection._active_route = "recording"
    (source / "qlog.zst").write_bytes(b"compact log")
    (source / "rlog.bz2").write_bytes(b"full log")
    self.params.get_bool.side_effect = lambda key: key == "IsOffroad"
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(1, 64, 2))
    credential = bond.Bond(uuid4(), self.secret)
    self.connection._trusted = credential
    with (patch.object(bond, "phones", return_value=(credential,)),
          patch.object(self.connection, "_download_peer", return_value=("http://192.168.0.54:8089", bytes(32))) as peer,
          patch("bluepilot.backend.companion_download.grant_clip", return_value={"token": "example"}) as grant):
      sequence, logs = self.document(1, 64, 2)
      self.assertEqual(logs, {"route": "recording", "clip": 2,
                              "files": {"qlog": {"name": "qlog.zst", "bytes": 11}, "rlog": {"name": "rlog.bz2", "bytes": 8}}})
      with self.assertRaises(ValueError):
        self.connection.command(self.request(sequence, 63, 12))
      sequence, reply = self.document(sequence, 63, 5)
      self.assertEqual((reply["route"], reply["clip"], reply["proofKey"]), ("recording", 2, "00" * 32))
      self.assertEqual(grant.call_args.args[2].name, "rlog.bz2")
      peer.assert_called_once_with()
      with patch.object(session.pairing, "parked", return_value=False), self.assertRaises(PermissionError):
        self.connection.command(self.request(sequence, 63, 5))

  def test_whole_route_pages_and_grants_use_only_the_open_parked_recording(self):
    sources = self.recording_sources(self.connection, {2 * n: [] for n in range(13)})
    self.connection._active_route = "recording"
    directory = sources[24][0]
    for name in ("fcamera.hevc", "ecamera.hevc", "dcamera.hevc", "qcamera.ts", "qlog.zst", "rlog.bz2", "ignore"):
      (directory / name).write_bytes(b"original")
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(1, session.ROUTE_FILES, 0))
    credential = bond.Bond(uuid4(), self.secret)
    self.connection._trusted = credential
    with (patch.object(bond, "phones", return_value=(credential,)),
          patch.object(self.connection, "_download_peer", return_value=("http://192.168.0.54:8089", bytes(32))) as peer,
          patch("bluepilot.backend.companion_download.grant_clip", return_value={"token": "example"}) as grant):
      sequence, page = self.document(1, session.ROUTE_FILES, 0)
      self.assertEqual((page["route"], page["nextOffset"], len(page["segments"])), ("recording", 12, 12))
      sequence, page = self.document(sequence, session.ROUTE_FILES, 12)
      self.assertIsNone(page["nextOffset"])
      files = page["segments"][0]["files"]
      self.assertEqual([f["name"] for f in files], ["qcamera.ts", "fcamera.hevc", "ecamera.hevc", "dcamera.hevc", "qlog.zst", "rlog.bz2"])
      selector = (12 << 12) | (3 << 8)
      sequence, reply = self.document(sequence, session.ROUTE_PART, selector)
      self.assertEqual((reply["clip"], reply["file"], reply["part"]), (24, files[3], 0))
      self.assertEqual(grant.call_args.args[0], directory)
      self.assertEqual(grant.call_args.args[2].name, "dcamera.hevc")
      sequence, changed = self.document(sequence, session.ROUTE_PART, selector + 1)
      self.assertEqual(changed, {"error": "Recording changed"})
      peer.assert_called_once_with()
      with self.assertRaises(ValueError):
        self.connection.command(self.request(sequence, session.ROUTE_PART, 13 << 12))
      with patch.object(session.pairing, "parked", return_value=False), self.assertRaises(PermissionError):
        self.connection.command(self.request(sequence, session.ROUTE_PART, selector))

  def test_overlay_trim_keeps_its_own_mode_and_recorded_range(self):
    self.connection._active_clips = {2: (Path("recording--2"), ["lq"])}
    with patch.object(self.connection, "_download", return_value=b'{}') as download:
      self.connection.command(self.request(1, 15, (2 << 9) | 12))
      self.connection.command(self.request(2, 32, 24))
      download.assert_called_once_with(2, (12, 24), "imperial")
      with self.assertRaises(ValueError):
        self.connection.command(self.request(3, 32, 30))

  def test_span_uses_separate_endpoints_and_consumes_the_start_once(self):
    from bluepilot.backend.companion_download import ClipSpan

    bounds = ClipSpan((("recording--2", 1100, 1200), ("recording--3", 0, 100)))
    self.recording_sources(self.connection, {2: ["lq"], 3: ["lq"]})
    with (patch.object(self.connection, "_media_authorized", return_value=True),
          patch("bluepilot.backend.companion_download.span_for_recording", return_value=bounds) as plan,
          patch.object(self.connection, "_download", return_value=b'{}') as download):
      self.connection.command(self.request(1, 34, (2 << 11) | 1100))
      self.connection.command(self.request(2, 36, (3 << 11) | 100))
      plan.assert_called_once_with(self.connection._active_clips, 2, 1100, 3, 100, "lq")
      download.assert_called_once_with(2, bounds, "imperial")
      with self.assertRaises(ValueError):
        self.connection.command(self.request(3, 35, (3 << 11) | 100))

  def test_original_camera_span_is_selected_by_the_start_command(self):
    from bluepilot.backend.companion_download import ClipSpan

    bounds = ClipSpan((("recording--2", 1100, 1200), ("recording--3", 0, 100)), "wide")
    self.recording_sources(self.connection, {2: ["wide"], 3: ["wide"]})
    with (patch.object(self.connection, "_media_authorized", return_value=True),
          patch("bluepilot.backend.companion_download.full_resolution_available", return_value=True),
          patch("bluepilot.backend.companion_download.span_for_recording", return_value=bounds) as plan,
          patch.object(self.connection, "_download", return_value=b'{}') as download):
      self.connection.command(self.request(1, 38, (2 << 11) | 1100))
      with self.assertRaises(ValueError):
        self.connection.command(self.request(2, 36, (3 << 11) | 100))
      self.connection.command(self.request(2, 38, (2 << 11) | 1100))
      self.connection.command(self.request(3, 35, (3 << 11) | 100))
      plan.assert_called_once_with(self.connection._active_clips, 2, 1100, 3, 100, "wide")
      download.assert_called_once_with(2, bounds, None)

  def test_diagnostics_only_return_allowlisted_journal_fields(self):
    output = "\n".join([
      json.dumps({"_SYSTEMD_UNIT": "bluepilot-companion-ble.service", "PRIORITY": "3",
                  "__REALTIME_TIMESTAMP": "123000000", "MESSAGE": "private route or token"}),
      json.dumps({"_SYSTEMD_UNIT": "unrelated.service", "PRIORITY": "4", "__REALTIME_TIMESTAMP": "123000000"}),
      json.dumps({"_SYSTEMD_UNIT": "bluetooth.service", "PRIORITY": "3", "__REALTIME_TIMESTAMP": "124000000",
                  "MESSAGE": "Failed to add advertisement with private adapter information"}),
      "{",
      json.dumps({"_SYSTEMD_UNIT": "bluepilot-companion-ble.service", "PRIORITY": "3",
                  "__REALTIME_TIMESTAMP": "126000000", "MESSAGE": "different private route or token"}),
      json.dumps({"_SYSTEMD_UNIT": "bluetooth.service", "PRIORITY": "3", "__REALTIME_TIMESTAMP": "127000000",
                  "MESSAGE": "Failed to add advertisement again"}),
      json.dumps({"_SYSTEMD_UNIT": "bluetooth.service", "PRIORITY": "4", "__REALTIME_TIMESTAMP": "128000000",
                  "MESSAGE": "src/plugin.c:plugin_init() System does not support bap plugin"}),
      json.dumps({"_SYSTEMD_UNIT": "bluetooth.service", "PRIORITY": "3", "__REALTIME_TIMESTAMP": "129000000",
                  "MESSAGE": "sap-server: Operation not permitted (1)"}),
      json.dumps({"_SYSTEMD_UNIT": "bluetooth.service", "PRIORITY": "3", "__REALTIME_TIMESTAMP": "129000000",
                  "MESSAGE": "profiles/audio/avrcp.c:avrcp_target_server_probe() Unable to register AVRCP target service record"}),
      json.dumps({"_SYSTEMD_UNIT": "bluetooth.service", "PRIORITY": "3", "__REALTIME_TIMESTAMP": "129000000",
                  "MESSAGE": "audio-avrcp-target: Operation not permitted (1)"}),
    ])
    with (patch("bluepilot.system.bluetooth.diagnostics.subprocess.check_output", return_value=output),
          patch("bluepilot.system.bluetooth.diagnostics.shutil.disk_usage") as disk):
      disk.return_value.total = 100_000
      disk.return_value.free = 50_000
      _, value = self.document(1, 8, 0)
    self.assertEqual(value["storage"]["free"], 50_000)
    self.assertEqual(value["warnings"], [
      {"time": 126, "level": "error", "component": "companion", "count": 2},
      {"time": 127, "level": "error", "component": "radio", "reason": "advertising_failed", "count": 2},
    ])

  def test_support_details_require_a_bond_and_exclude_raw_probe_and_journal_data(self):
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(1, 53, 0))
    credential = bond.Bond(uuid4(), self.secret)
    self.connection._trusted = credential
    log_root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    (log_root / "swaglog.0000000001").write_text("\n".join(json.dumps({
      "msg": "JetLink: engine build failed for private hostname", "level": "ERROR", "created": time,
    }) for time in (1796679600, 1796679610)))
    self.params.get.side_effect = {
      "Offroad_ChestnutPcieUnavailable": {"extra": "Chestnut power lost. Check the 12V connection, then restart the car.",
                                       "text": "private user content"},
    }.get
    journal = "\n".join(json.dumps({"_SYSTEMD_UNIT": "bluetooth.service", "PRIORITY": "3",
                                    "__REALTIME_TIMESTAMP": str(n * 1_000_000), "MESSAGE": "private value"}) for n in range(1, 21))
    units = "\n".join(("Id=bluepilot-companion-ble.service", "ActiveState=active", "Result=success",
                      "NRestarts=2", "Description=private name", "", "Id=NetworkManager.service", "ActiveState=private state"))
    with (patch.object(bond, "phones", return_value=(credential,)),
          patch("bluepilot.system.bluetooth.big_model.Paths.swaglog_root", return_value=log_root),
          patch("bluepilot.system.bluetooth.diagnostics._probe",
                side_effect=[units, "b true", "y 1", "GENERAL.STATE:100 (private Wi-Fi)\nWIFI-PROPERTIES.AP:yes"]),
          patch("bluepilot.system.bluetooth.wifi_readback.power_save", return_value=False),
          patch("bluepilot.system.bluetooth.diagnostics.subprocess.check_output", return_value=journal)):
      _, data = self.document(1, 53, 0)
    self.assertEqual(data["services"]["companion"], {"state": "active", "result": "success", "restarts": 2})
    self.assertEqual(data["services"]["network"]["state"], "unknown")
    self.assertEqual(data["bluetooth"], {"powered": True, "advertisements": 1})
    self.assertEqual(data["wifi"]["state"], "connected")
    self.assertTrue(data["wifi"]["hotspotSupported"])
    self.assertIs(data["wifi"]["powerSave"], False)
    self.assertEqual([row["time"] for row in data["events"]], list(range(9, 21)))
    self.assertEqual(data["accelerator"], {
      "logAvailable": True,
      "jetlink": {"alerts": [], "recent": [{"code": "ENGINE_BUILD", "severity": "error", "timestamp": 1796679610, "count": 2}]},
      "chestnut": {"alerts": [{"code": "POWER_LOST", "severity": "error"}], "recent": []},
    })
    self.assertNotIn("private", json.dumps(data))

  def test_display_settings_respect_device_support_and_recheck_parked_state(self):
    with patch("bluepilot.system.bluetooth.setup.read", return_value="comma tizi\x00"):
      values = self.decode(1, self.connection.command(self.request(1, 12, 0)))
      self.assertEqual(values, b"\x1f\x05")
      self.connection.command(self.request(2, 13, 9))
      self.params.put_bool.assert_called_once_with("BPLaneChangeAnimation", True, block=True)
    with patch("bluepilot.system.bluetooth.setup.read", return_value="comma mici\x00"), self.assertRaises(PermissionError):
      self.connection.command(self.request(3, 13, 9))


  def settings_session(self, values=None, model="comma tizi", **caps):
    from bluepilot.backend import companion_settings
    from bluepilot.backend.tests.settings_params import FORD_CAPABILITIES, SettingsParams

    self.params = SettingsParams(values)
    trusted = bond.Bond(uuid4(), self.secret)
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
    self.enterContext(patch("bluepilot.system.bluetooth.setup.read", return_value=model + "\0"))
    self.enterContext(patch.object(bond, "phones", return_value=(trusted,)))
    capabilities = {**FORD_CAPABILITIES, "device_type": companion_settings.DEVICE_TYPES[model], **caps}
    self.enterContext(patch.object(companion_settings, "capabilities", return_value=capabilities))
    return companion_settings

  def write_setting(self, sequence, revision, handle, value, operation=73):
    sequence = self.arm_settings(sequence, revision)
    return self.document_with(sequence, operation, handle, value.to_bytes(4, "big", signed=True))

  def document_with(self, sequence, operation, argument, fragment):
    first = self.decode(sequence, self.connection.command(self.request(sequence, operation, argument, fragment)))
    size = int.from_bytes(first[:2], "big")
    body = first[2:]
    while len(body) < size:
      sequence += 1
      body += self.decode(sequence, self.connection.command(self.request(sequence, 11, len(body))))
    return sequence + 1, json.loads(body)

  def test_settings_catalog_pages_the_panel_index_and_each_panel(self):
    settings = self.settings_session({"Mads": False})
    sequence, index = self.document(1, 17, 0)
    self.assertEqual(index["revision"], 2)
    self.assertTrue(index["compactWrites"])
    self.assertGreater(index["writeRevision"], 0)
    ids = [panel["id"] for panel in index["panels"]]
    self.assertEqual(ids[:3], ["steering", "cruise", "display"])
    self.assertIn("vehicle", ids)
    panels = []
    for number in range(1, len(ids) + 1):
      sequence, panel = self.document(sequence, 17, number)
      self.assertEqual(panel["panel"], ids[number - 1])
      panels.append(panel)
    handles = [item["handle"] for panel in panels for section in panel["sections"]
               for item in [*section["items"], *(entry for sub in section.get("subPanels", []) for entry in sub["items"])]]
    self.assertEqual(len(handles), sum(panel["count"] for panel in index["panels"]))
    self.assertEqual(len(set(handles)), len(handles))
    self.assertIn(settings.handle_for("Mads"), handles)
    with self.assertRaises(ValueError):
      self.connection.command(self.request(sequence, 17, len(ids) + 1))
    sequence, state = self.document(sequence + 1, 61, 0)
    self.assertGreater(state["writeRevision"], index["writeRevision"])
    self.assertEqual({row[0] for row in state["values"]}, set(handles))
    self.assertIn([settings.handle_for("MadsMainCruiseAllowed"), True, "Turn on Enable Modular Assistive Driving System (MADS) first.", 1],
                  state["values"])
    self.assertEqual(state["blocks"][str(settings.handle_for("MadsMainCruiseAllowed"))], ["setting", settings.handle_for("Mads")])

  def test_settings_write_requires_an_armed_readback_and_returns_values(self):
    settings = self.settings_session({"IsLdwEnabled": False})
    handle = settings.handle_for("IsLdwEnabled")
    sequence, index = self.document(1, 17, 0)
    with self.assertRaises(ValueError):  # the value travels in a 4-byte fragment
      self.connection.command(self.request(sequence, 73, handle))
    sequence, refusal = self.document_with(sequence + 1, 73, handle, (1).to_bytes(4, "big"))
    self.assertIsNone(refusal)  # not armed
    self.assertEqual(self.params.writes, [])
    sequence, state = self.write_setting(sequence, index["writeRevision"], handle, 1)
    self.assertIn([handle, True, None], state["values"])
    self.assertEqual(self.params.values["IsLdwEnabled"], True)
    self.params.values["IsLdwEnabled"] = False  # changed on the comma since the readback
    sequence, refusal = self.write_setting(sequence, state["writeRevision"], handle, 1)
    self.assertIsNone(refusal)
    self.assertEqual(self.params.values["IsLdwEnabled"], False)

  def test_a_phone_reads_again_after_another_phone_writes(self):
    settings = self.settings_session({"IsLdwEnabled": False, "LongitudinalPersonality": 1})
    first, first_secret = self.connection, self.secret
    other = bond.Bond(first.phone.service, bytes(range(1, 33)))
    second = session.Session(other.secret, self.nonce, self.params, trusted=other)
    self.enterContext(patch.object(bond, "phones", return_value=(first.phone, other)))

    def as_phone(connection, secret):
      self.connection, self.secret = connection, secret

    sequence, read = self.document(1, 61, 0)
    as_phone(second, other.secret)
    other_sequence, other_read = self.document(1, 61, 0)
    other_sequence, other_state = self.write_setting(other_sequence, other_read["writeRevision"],
                                                     settings.handle_for("LongitudinalPersonality"), 2)
    self.assertEqual(self.params.values["LongitudinalPersonality"], 2)

    # The first phone's read predates that write: its write of another, unchanged setting is refused, not applied
    as_phone(first, first_secret)
    handle = settings.handle_for("IsLdwEnabled")
    sequence, refusal = self.write_setting(sequence, read["writeRevision"], handle, 1)
    self.assertIsNone(refusal)
    self.assertEqual(self.params.values["IsLdwEnabled"], False)
    # Read again, it writes, and that write makes the second phone's read stale in turn
    sequence, read = self.document(sequence, 61, 0)
    sequence, state = self.write_setting(sequence, read["writeRevision"], handle, 1)
    self.assertIn([handle, True, None], state["values"])
    as_phone(second, other.secret)
    other_sequence, refusal = self.write_setting(other_sequence, other_state["writeRevision"],
                                                 settings.handle_for("LongitudinalPersonality"), 0)
    self.assertIsNone(refusal)
    self.assertEqual(self.params.values["LongitudinalPersonality"], 2)

  def test_settings_writes_are_checked_again_on_the_comma(self):
    settings = self.settings_session({"BlinkerPauseLateralControl": 0}, torque_allowed=False)
    sequence, state = self.document(1, 61, 0)
    for key, value, error in (("EnforceTorqueControl", 1, PermissionError), ("BlinkerLateralReengageDelay", 3, PermissionError),
                              ("LongitudinalPersonality", 9, ValueError), ("SshEnabled", 1, PermissionError),
                              ("Blendful", 1, PermissionError)):
      with self.subTest(key=key), self.assertRaises(error):
        sequence = self.arm_settings(sequence, state["writeRevision"])
        self.connection.command(self.request(sequence, 73, settings.handle_for(key), value.to_bytes(4, "big")))
      sequence += 1
    self.assertEqual(self.params.writes, [])
    sequence, state = self.write_setting(sequence, state["writeRevision"], settings.handle_for("BlinkerLateralReengageDelay"), 3, 74)
    self.assertEqual(self.params.values["BlinkerLateralReengageDelay"], 3)
    self.assertEqual(self.params.values["BlinkerPauseLateralControl"], 0)
    self.params.values["IsOffroad"] = False
    writes = list(self.params.writes)
    # Driver monitoring never changes while driving: its state now says to park, so the comma refuses the write.
    _, result = self.write_setting(sequence, state["writeRevision"], settings.handle_for("AlwaysOnDM"), 1)
    self.assertIsNone(result)
    self.assertEqual(self.params.writes, writes)

  def test_settings_from_afar_change_settings_but_never_who_can_reach_the_comma(self):
    settings = self.settings_session()
    self.connection.tailnet_host = "100.101.102.103"
    apn = settings.handle_for("GsmApn")
    sequence, state = self.document(1, 61, 0)
    with self.assertRaisesRegex(PermissionError, "near the comma"):  # off: reading only
      self.connection.command(self.request(sequence, 60, state["writeRevision"]))
    self.params.values[tailnet.REMOTE_SETTINGS] = True
    sequence = self.arm_settings(sequence + 1, state["writeRevision"])
    sequence, state = self.document_with(sequence, 76, apn, b"internet")
    self.assertEqual(self.params.values["GsmApn"], "internet")
    for key in ("SshEnabled", "GithubUsername"):
      with self.subTest(key=key), self.assertRaisesRegex(PermissionError, "near the comma"):
        sequence = self.arm_settings(sequence, state["writeRevision"])
        self.connection.command(self.request(sequence, 76 if key == "GithubUsername" else 73, settings.handle_for(key),
                                             b"someone" if key == "GithubUsername" else (1).to_bytes(4, "big")))
      sequence += 1
    self.assertNotIn("GithubUsername", self.params.values)

  def test_settings_writes_need_a_bond_and_a_parked_comma(self):
    settings = self.settings_session()
    self.connection = session.Session(self.secret, self.nonce, self.params)
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(1, 73, settings.handle_for("IsLdwEnabled"), (1).to_bytes(4, "big")))
    self.assertEqual(self.params.writes, [])

  def test_settings_custom_path_color(self):
    settings = self.settings_session()
    handle = settings.handle_for("CustomModelPathColor")
    sequence, state = self.document(1, 61, 0)
    with self.assertRaises(ValueError):
      sequence = self.arm_settings(sequence, state["writeRevision"])
      self.connection.command(self.request(sequence, 75, handle, (0x3C3C3C).to_bytes(4, "big")))
    sequence, state = self.write_setting(sequence + 1, state["writeRevision"], handle, 0x48BEF1, 75)
    self.assertIn([handle, "#48BEF1", None], state["values"])

  def test_settings_typed_values(self):
    settings = self.settings_session()
    handle = settings.handle_for("GsmApn")
    sequence, state = self.document(1, 61, 0)
    with self.assertRaises(ValueError):  # longer than one command carries
      sequence = self.arm_settings(sequence, state["writeRevision"])
      self.connection.command(self.request(sequence, 76, handle, b"x" * (settings.MAX_TEXT_BYTES + 1)))
    sequence = self.arm_settings(sequence + 1, state["writeRevision"])
    sequence, state = self.document_with(sequence, 76, handle, b"internet")
    self.assertIn([handle, "internet", None], state["values"])
    self.assertEqual(self.params.values["GsmApn"], "internet")
    sequence = self.arm_settings(sequence, state["writeRevision"])
    with self.assertRaises(ValueError):
      self.connection.command(self.request(sequence, 76, handle, b"two\nlines"))
    self.assertEqual(self.params.values["GsmApn"], "internet")

  def test_software_requests_require_a_bond_and_use_typed_actions(self):
    trusted = bond.Bond(uuid4(), self.secret)
    with (patch("bluepilot.system.bluetooth.pairing.pairing_lock", side_effect=nullcontext),
          patch.object(bond, "phones", return_value=(trusted,)),
          patch("bluepilot.system.bluetooth.software.request_update") as request):
      with self.assertRaises(PermissionError):
        self.connection.command(self.request(1, 20, 0))
      request.assert_not_called()

      self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
      self.assertEqual(self.decode(1, self.connection.command(self.request(1, 20, 0))), b"")
      with self.assertRaises(ValueError):
        self.connection.command(self.request(2, 20, 2))
      self.assertEqual(self.decode(2, self.connection.command(self.request(2, 20, 1))), b"")
      self.assertEqual([call.args for call in request.call_args_list], [(self.params, 0, trusted.service), (self.params, 1, trusted.service)])

  def test_map_commands_use_numbers_no_other_command_claims(self):
    from bluepilot.system.bluetooth import diagnostic_tools, terminal

    claimed = {*terminal.COMMANDS, *diagnostic_tools.COMMANDS, *session.SPAN_CAMERAS, *session.SETTINGS_READS, *session.SETTINGS_WRITES,
               *session.MODEL_COMMANDS, session.PHONE_NAME, session.SUBMODULES, session.SUBMODULE_SYNC, session.ACCELERATOR_OVERVIEW,
               session.ONROAD_EXPORT}
    self.assertFalse(claimed & {session.MAPS, session.MAPS_SELECT, session.MAPS_REQUEST})

  def test_repair_commands_use_numbers_no_other_command_claims(self):
    from bluepilot.system.bluetooth import diagnostic_tools, repairs, terminal

    claimed = {*terminal.COMMANDS, *diagnostic_tools.COMMANDS, *session.SPAN_CAMERAS, *session.SETTINGS_READS, *session.SETTINGS_WRITES,
               *session.MODEL_COMMANDS, session.PHONE_NAME, session.SUBMODULES, session.SUBMODULE_SYNC, session.ACCELERATOR_OVERVIEW,
               session.ONROAD_EXPORT, session.MAPS, session.MAPS_SELECT, session.MAPS_REQUEST, *session.FRAGMENT_OPERATIONS}
    self.assertFalse(claimed & set(repairs.COMMANDS))
    self.assertTrue(session.EXTENDED_CAPABILITIES & session.REPAIRS_CAPABILITY)

  def test_screen_grant_shares_the_media_listener_and_ends_with_the_session(self):
    with patch.object(self.connection, "_media_authorized", return_value=True), \
         patch.object(self.connection, "_download_peer", return_value=("http://192.168.1.21:22000", bytes(32))):
      sequence, grant = self.document(1, session.SCREEN_GRANT, 0)
      self.assertEqual((grant["address"], grant["proofKey"]), ("http://192.168.1.21:22000", "00" * 32))
      self.assertEqual(len(bytes.fromhex(grant["token"])), 32)
      _, again = self.document(sequence, session.SCREEN_GRANT, 0)
      self.assertEqual(again["token"], grant["token"])
    from bluepilot.system.bluetooth import screen
    self.assertIn(bytes.fromhex(grant["token"]), screen._GRANTS)
    self.connection.close()
    self.assertNotIn(bytes.fromhex(grant["token"]), screen._GRANTS)
    self.assertTrue(session.EXTENDED_CAPABILITIES & session.SCREEN_CAPABILITY)

  def test_retired_command_is_not_advertised_or_served_to_a_paired_phone(self):
    extended = self.decode(0, self.connection.hello())[2]
    self.assertEqual(extended & 32, 0)
    # Older clients still use the same two high bits for pairing retirement and phone hotspots.
    self.assertEqual((session.RETIRE_CAPABILITY, session.PHONE_HOTSPOT_CAPABILITY), (64, 128))
    self.assertEqual(extended & (64 | 128), 64 | 128)
    self.assertNotIn(106, session.REMOTE_COMMANDS)
    trusted = bond.Bond(uuid4(), self.secret)
    self.connection._trusted = trusted
    with (patch.object(bond, "phones", return_value=(trusted,)),
          patch.object(self.connection, "_media_authorized", return_value=True),
          patch.object(self.connection, "_download_peer") as peer):
      for argument in (0, 1):
        with self.subTest(argument=argument), self.assertRaisesRegex(ValueError, "Unknown Bluetooth command"):
          self.connection.command(self.request(argument + 1, 106, argument))
      peer.assert_not_called()

  def test_retired_archive_is_unavailable_on_an_active_media_listener(self):
    from bluepilot.system.bluetooth.media import MediaServer

    server = MediaServer(("127.0.0.1", 0), lambda: True, 10, bytes(32))
    self.addCleanup(server.close)
    client = HTTPConnection(*server.server_address, timeout=2)
    self.addCleanup(client.close)
    client.request("GET", "/api/companion/web/bundle.zip")
    response = client.getresponse()
    self.assertEqual(response.status, 404)
    self.assertEqual(json.loads(response.read()), {"error": "Unavailable"})

  def test_parked_cameras_need_the_paired_phone_and_shared_wifi_not_the_driving_switch(self):
    from bluepilot.system.bluetooth import camera, parked_cameras

    with (patch.object(self.connection, "_media_authorized", return_value=True) as paired,
          patch.object(session.setup, "camera_preview_enabled", return_value=False),
          patch("bluepilot.backend.network.utils.get_wifi_ip", return_value="8.8.8.8") as address,
          patch.object(parked_cameras, "request", return_value=True) as asked,
          patch.object(parked_cameras, "stop") as stop,
          patch("bluepilot.system.bluetooth.media.MediaServer") as media):
      media.return_value.origin = "http://192.168.1.21:22000"
      # "Cameras in live view" (camera_preview_enabled) is off: it is the driving opt-in only.
      sequence, reply = self.document(1, session.CAMERA_START, 0)
      self.assertEqual(reply["code"], "wifi_unavailable")
      asked.assert_not_called()
      address.return_value = "192.168.1.21"
      sequence, reply = self.document(sequence, session.CAMERA_START, 2)
      grant = media.call_args.kwargs["camera"]
      self.assertEqual(reply, {"address": media.return_value.origin, "key": grant.key.hex(), "camera": "driver"})
      self.assertIsInstance(grant, camera.CameraGrant)
      self.assertEqual(grant.topic, parked_cameras.TOPICS["driver"])
      self.assertTrue(media.call_args.args[1]())
      paired.return_value = False
      self.assertFalse(media.call_args.args[1]())
      paired.return_value = True
      asked.return_value = False
      sequence, reply = self.document(sequence, session.CAMERA_START, 1)
      self.assertEqual(reply["code"], "camera_time_limit")
      asked.return_value = True
      address.return_value = None
      self.connection._hotspot = SimpleNamespace(finished=False, origin="http://172.29.165.1:8089", close=lambda: None)
      sequence, reply = self.document(sequence, session.CAMERA_START, 0)
      self.assertEqual(reply["camera"], "road")
      self.assertEqual(media.call_args.args[0], (hotspot.ADDRESS, 0))
      self.assertEqual(self.decode(sequence, self.connection.command(self.request(sequence, session.CAMERA_STOP, 255))), b"")
      media.return_value.close.assert_called()
      stop.assert_called()
      with self.assertRaises(ValueError):
        self.connection.command(self.request(sequence + 1, session.CAMERA_START, 3))
    self.assertTrue(session.EXTENDED_CAPABILITIES & session.PARKED_CAMERAS_CAPABILITY)
    self.assertTrue(session.EXTENDED_CAPABILITIES & session.LIVE_CAMERAS_CAPABILITY)

  def test_replay_is_bound_to_a_parked_route_and_never_requests_a_live_camera(self):
    with self.assertRaises(PermissionError):
      self.connection._start_replay(2)
    self.connection._active_route = "recording"
    tracks = self.recording_sources(self.connection, {2: ["lq"], 4: ["lq"], 5: ["driver"]})
    (tracks[2][0] / "rlog.zst").write_bytes(b"test")
    with (patch.object(self.connection, "_media_authorized", return_value=True) as allowed,
          patch("bluepilot.backend.network.utils.get_wifi_ip", return_value="192.168.1.21"),
          patch("bluepilot.system.bluetooth.parked_cameras.request") as request,
          patch("bluepilot.system.bluetooth.media.MediaServer") as media):
      media.return_value.origin = "http://192.168.1.21:22000"
      with self.assertRaises(ValueError):
        self.connection._start_replay(4)
      seq, reply = self.document(1, session.REPLAY_START, 2)
      self.assertEqual((reply["route"], reply["clips"]), ("recording", [2]))
      grant = media.call_args.kwargs["camera"]
      media.return_value.camera = grant
      request.assert_not_called()
      assert isinstance(self.params, Mock)
      self.assertNotIn("put_bool", [call[0] for call in self.params.mock_calls])
      self.connection.command(self.request(seq, session.REPLAY_SEEK, 300))
      self.assertEqual(grant.replay.commands.get_nowait(), (True, 300))
      allowed.return_value = False
      self.assertFalse(grant._authorized())
      self.connection.close()
      media.return_value.close.assert_called_once()
      grant.close()

  def test_no_two_command_branches_claim_one_operation(self):
    # Walks command()'s elif chain and evaluates every operation number each branch names. A number two branches name
    # reaches only the first, as phone name, submodules and sync once did behind the settings writes on 73 to 76.
    tree = ast.parse(Path(session.__file__).read_text())
    method = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == "command"
                  and any(isinstance(child, ast.If) and "operation == 0" in ast.unparse(child.test) for child in node.body))
    branch = next(child for child in method.body if isinstance(child, ast.If) and "operation == 0" in ast.unparse(child.test))
    namespace = vars(session)

    def value(node):
      return eval(compile(ast.Expression(node), "session.py", "eval"), namespace)

    def operations(test):
      named = set()
      for node in ast.walk(test):
        if not isinstance(node, ast.Compare):
          continue
        if isinstance(node.left, ast.Name) and node.left.id == "operation":
          if isinstance(node.ops[0], ast.Eq):
            named.add(value(node.comparators[0]))
          elif isinstance(node.ops[0], ast.In):
            named.update(value(node.comparators[0]))
        elif (len(node.comparators) == 2 and isinstance(node.comparators[0], ast.Name) and node.comparators[0].id == "operation"
              and all(isinstance(op, ast.LtE) for op in node.ops)):
          named.update(range(value(node.left), value(node.comparators[1]) + 1))
      return named

    claims = {}
    while branch is not None:
      for operation in operations(branch.test):
        claims.setdefault(operation, []).append(ast.unparse(branch.test))
      branch = branch.orelse[0] if len(branch.orelse) == 1 and isinstance(branch.orelse[0], ast.If) else None
    shared = {operation: tests for operation, tests in claims.items() if len(tests) > 1}
    # 27 is split by its argument: 0 closes the session, 1 stops the hotspot.
    self.assertEqual(set(shared), {27}, shared)
    for operation in (session.ONROAD_EXPORT, session.SUBMODULES, session.SUBMODULE_SYNC, session.PHONE_NAME, *session.SETTINGS_WRITES):
      self.assertIn(operation, claims)
    self.assertTrue(all(0 <= operation < 256 for operation in claims))

  def test_phone_name_reaches_the_bond(self):
    trusted = bond.Bond(uuid4(), self.secret)
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
    with (patch.object(bond, "phones", return_value=(trusted,)),
          patch.object(bond, "set_phone_name") as set_phone_name):
      self.assertEqual(self.decode(1, self.connection.command(self.request(1, session.PHONE_NAME, 0, b"Pixel"))), b"")
    set_phone_name.assert_called_once_with(trusted, b"Pixel")

  def test_submodule_listing_and_sync_reach_the_software_helpers(self):
    trusted = bond.Bond(uuid4(), self.secret)
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
    listing = {"submodules": [{"path": "panda", "state": "pinned"}]}
    with (patch("bluepilot.system.bluetooth.pairing.pairing_lock", side_effect=nullcontext),
          patch.object(bond, "phones", return_value=(trusted,)),
          patch("bluepilot.system.bluetooth.software.submodule_listing", return_value=listing),
          patch("bluepilot.system.bluetooth.software.sync_submodules") as sync):
      sequence, document = self.document(1, session.SUBMODULES, 0)
      self.assertEqual(document, listing)
      self.assertEqual(self.decode(sequence, self.connection.command(self.request(sequence, session.SUBMODULE_SYNC, 2))), b"")
    sync.assert_called_once_with(self.params, 2)

  def test_onroad_export_reaches_the_export_queue_and_settings_writes_do_not(self):
    from bluepilot.backend.companion_download import ClipSpan

    bounds = ClipSpan((("recording--2", 1100, 1200), ("recording--3", 0, 100)))
    self.recording_sources(self.connection, {2: ["lq"], 3: ["lq"]})
    with (patch.object(self.connection, "_media_authorized", return_value=True),
          patch("bluepilot.backend.companion_download.span_for_recording", return_value=bounds),
          patch("bluepilot.backend.companion_exports.submit", return_value={"id": 7}) as submit):
      self.connection.command(self.request(1, 40, 7))
      self.connection.command(self.request(2, 34, (2 << 11) | 1100))
      # A settings write between the span's start and end leaves the span armed and queues nothing.
      with self.assertRaises(ValueError):
        self.connection.command(self.request(3, session.SETTINGS_WRITE, 1))
      submit.assert_not_called()
      self.assertIsNotNone(self.connection._span_start)
      reply = self.connection.command(self.request(3, session.ONROAD_EXPORT, (3 << 11) | 100))
    self.assertEqual(json.loads(self.decode(3, reply)), {"id": 7})
    submit.assert_called_once()
    self.assertEqual(submit.call_args.args[:2], (7, bounds))
    self.assertEqual(submit.call_args.kwargs, {"render": "onroad"})

  def test_repair_commands_require_a_bond(self):
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(1, 89, 0))

  def test_map_commands_require_a_bond_and_carry_the_region(self):
    trusted = bond.Bond(uuid4(), self.secret)
    region = b'{"country":"DE","countryTitle":"Germany"}'
    with (patch("bluepilot.system.bluetooth.pairing.pairing_lock", side_effect=nullcontext),
          patch.object(bond, "phones", return_value=(trusted,)),
          patch("bluepilot.system.bluetooth.maps.snapshot", return_value={"revision": 1, "country": None}),
          patch("bluepilot.system.bluetooth.maps.select", return_value=0) as select,
          patch("bluepilot.system.bluetooth.maps.request", return_value=2) as request):
      for operation, argument, fragment in ((session.MAPS, 0, b""), (session.MAPS_SELECT, 0, region), (session.MAPS_REQUEST, 1, b"")):
        with self.subTest(operation=operation), self.assertRaises(PermissionError):
          self.connection.command(self.request(1, operation, argument, fragment))
      select.assert_not_called()
      request.assert_not_called()

      self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
      seq, status = self.document(1, session.MAPS, 0)
      self.assertEqual(status, {"revision": 1, "country": None})
      self.assertEqual(self.decode(seq, self.connection.command(self.request(seq, session.MAPS_SELECT, 0, region))), bytes([0]))
      select.assert_called_once_with(self.params, region)
      self.assertEqual(self.decode(seq + 1, self.connection.command(self.request(seq + 1, session.MAPS_REQUEST, 1))), bytes([2]))
      request.assert_called_once_with(self.params, 1)
      for operation, argument, fragment in ((session.MAPS_REQUEST, 2, b""), (session.MAPS_REQUEST, 0, b"x"), (session.MAPS, 1, b"")):
        with self.subTest(operation=operation, argument=argument), self.assertRaises(ValueError):
          self.connection.command(self.request(seq + 2, operation, argument, fragment))

  def test_export_acknowledgements_are_scoped_to_a_fresh_queue_read(self):
    trusted = bond.Bond(uuid4(), self.secret)
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
    job = {"id": 271, "created": 1_796_729_318.125, "state": "ready"}
    with (patch.object(bond, "phones", return_value=(trusted,)),
          patch("bluepilot.backend.companion_exports.list_exports", side_effect=lambda _: {"revision": 1, "jobs": [dict(job)]}),
          patch("bluepilot.backend.companion_exports.finish") as finish):
      seq, first = self.document(1, 43, 0)
      seq, second = self.document(seq, 43, 0)
      with self.assertRaises(ValueError):
        self.connection.command(self.request(seq, 56, first["jobs"][0]["receipt"]))
      receipt = second["jobs"][0]["receipt"]
      self.assertNotEqual(receipt, first["jobs"][0]["receipt"])
      self.assertEqual(self.decode(seq, self.connection.command(self.request(seq, 56, receipt))), b"")
      finish.assert_called_once_with(job["id"], trusted, saved=True, expected_created=job["created"])
      self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
      with self.assertRaises(ValueError):
        self.connection.command(self.request(1, 56, receipt))

  def test_accelerator_overview_requires_a_parked_bond_and_limits_the_document(self):
    command = self.request(1, session.ACCELERATOR_OVERVIEW, 0)
    with self.assertRaises(PermissionError):
      self.connection.command(command)
    credential = bond.Bond(uuid4(), self.secret)
    self.connection._trusted = credential
    with (patch.object(bond, "phones", return_value=(credential,)),
          patch("bluepilot.system.bluetooth.accelerator.OverviewReader") as reader):
      view = {"revision": 1, "source": "none"}
      reader.return_value.snapshot.return_value = view
      sequence, snapshot = self.document(1, session.ACCELERATOR_OVERVIEW, 0)
      self.assertEqual(snapshot, view)
      reader.return_value.snapshot.return_value = {"large": "x" * 2048}
      with self.assertRaisesRegex(ValueError, "transfer limit"):
        self.connection.command(self.request(sequence, session.ACCELERATOR_OVERVIEW, 0))
      reader.assert_called_once_with(self.params)

  def test_accelerator_logs_require_a_parked_valid_bond_and_use_document_pages(self):
    data = {"revision": 1, "jetlink": {"entries": [{"message": "Engine build failed."} for _ in range(30)]}}
    with (patch("bluepilot.system.bluetooth.big_model.snapshot", return_value=data) as snapshot,
          patch.object(bond, "trusted", return_value=True) as trusted):
      with self.assertRaises(PermissionError):
        self.connection.command(self.request(1, 21, 0))
      self.connection._trusted = bond.Bond(uuid4(), self.secret)
      with patch.object(session.pairing, "parked", side_effect=(True, False)), self.assertRaises(PermissionError):
        self.connection.command(self.request(1, 21, 0))
      with self.assertRaises(ValueError):
        self.connection.command(self.request(1, 11, 494))
      with self.assertRaises(ValueError):
        self.connection.command(self.request(1, 21, 1))
      sequence, result = self.document(1, 21, 0)
      self.assertGreater(sequence, 2)
      self.assertEqual(result, data)
      self.assertEqual(snapshot.call_count, 2)
      trusted.return_value = False
      with self.assertRaises(PermissionError):
        self.connection.command(self.request(sequence, 11, 494))

  def test_models_commands_require_a_current_bond_and_parked_writes(self):
    trusted = bond.Bond(uuid4(), self.secret)
    with (patch.object(bond, "phones", return_value=(trusted,)),
          patch.object(session.pairing, "pairing_lock", side_effect=nullcontext),
          patch("bluepilot.system.bluetooth.models.ModelCatalog") as provider):
      for operation in (22, 23, 24, 25, session.MODEL_SIZES):
        with self.assertRaises(PermissionError):
          self.connection.command(self.request(1, operation, 0))
      provider.assert_not_called()
      model_catalog = provider.return_value
      model_catalog.page.return_value = {"revision": 1, "slot": "big", "items": []}
      model_catalog.status.return_value = {"revision": 1, "slots": {}}
      self.connection = session.Session(self.secret, self.nonce, self.params, trusted=trusted)
      sequence, page = self.document(1, 22, 7)
      self.assertEqual(page["slot"], "big")
      model_catalog.page.assert_called_once_with("chestnut", 3)
      sequence, status = self.document(sequence, 24, 0)
      self.assertEqual(status["revision"], 1)

      def select(handle, can_write):
        if not can_write():
          raise PermissionError
        self.assertEqual(handle, 19)

      model_catalog.select.side_effect = select
      self.params.get_bool.side_effect = lambda key: False
      self.assertTrue(session.MORE_CAPABILITIES & 64)
      self.assertNotIn(session.MODEL_SIZES, session.REMOTE_COMMANDS)
      with self.assertRaises(PermissionError):
        self.connection.command(self.request(sequence, session.MODEL_SIZES, 0))
      model_catalog.sizes.assert_not_called()
      with self.assertRaises(PermissionError):
        self.connection.command(self.request(sequence, 23, 19))
      self.params.get_bool.side_effect = lambda key: key == "IsOffroad"
      model_catalog.sizes.return_value = {"revision": 1, "slot": "big", "items": [], "pending": False}
      sequence, result = self.document(sequence, session.MODEL_SIZES, 1)
      self.assertEqual(result, model_catalog.sizes.return_value)
      model_catalog.sizes.assert_called_once_with("chestnut")
      self.assertEqual(self.decode(sequence, self.connection.command(self.request(sequence, 23, 19))), b"")
      sequence += 1
      self.assertEqual(self.decode(sequence, self.connection.command(self.request(sequence, 25, 1))), b"")
      model_catalog.refresh.assert_called_once()
      with self.assertRaises(PermissionError):
        self.connection.command(self.request(sequence + 1, 25, 1))


class TestCommandNumbers(unittest.TestCase):
  def test_command_groups_do_not_share_operation_numbers(self):
    # Settings, models, terminal and diagnostics were built in parallel; a shared number would reach the wrong handler.
    from bluepilot.system.bluetooth import diagnostic_tools, terminal
    groups = {
      "settings": session.SETTINGS_WRITES, "models": session.MODEL_COMMANDS,
      "terminal": terminal.COMMANDS, "diagnostics": diagnostic_tools.COMMANDS,
      "map tiles": (session.MAP_TILES,), "steering database": (session.STEERING_DATABASE,),
    }
    seen = {}
    for name, operations in groups.items():
      for operation in operations:
        self.assertNotIn(operation, seen, f"op {operation} is used by both {seen.get(operation)} and {name}")
        seen[operation] = name
