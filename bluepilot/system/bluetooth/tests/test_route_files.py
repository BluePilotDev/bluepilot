import json
import struct
import hmac
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
from uuid import uuid4

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.backend import companion_route_files as files
from bluepilot.system import recording_retention
from bluepilot.system.bluetooth import bond, pairing, session, setup


class Handler:
  def __init__(self, token):
    self.headers = {"Authorization": f"Bearer {token}"}
    self.status = None
    self.sent = b""
    self.wfile = SimpleNamespace(write=lambda data: setattr(self, "sent", self.sent + data))

  def send_json_response(self, data, status=200):
    self.status = status
    self.sent = json.dumps(data).encode()

  def send_response(self, status):
    self.status = status

  def send_header(self, *_):
    pass

  def end_headers(self):
    pass


class TestPinnedRouteFiles(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.routes = self.root / "realdata"
    self.routes.mkdir()
    self.enterContext(patch.object(setup, "STATE", self.root))
    self.enterContext(patch.object(bond, "BOND_FILE", self.root / "bond.json"))
    self.enterContext(patch.object(pairing, "PARAMS", self.root))
    self.enterContext(patch.object(pairing, "LOCK", self.root / "pairing.lock"))
    self.enterContext(patch.object(files, "ROUTES_DIR", self.routes))
    self.enterContext(patch.object(files, "external_recording_root", return_value=None))
    self.enterContext(patch.object(recording_retention, "MARKERS", self.root / "retained"))
    self.enterContext(patch.object(files, "CHUNK_BYTES", 8))
    self.enterContext(patch.dict(files._grants, clear=True))
    self.parked = self.enterContext(patch.object(pairing, "parked", return_value=True))
    (self.root / "IsOffroad").write_text("1")
    self.identity = bond.enroll(uuid4())
    for number in (0, 1):
      segment = self.routes / f"0000001a--8f8f8f8f8f--{number}"
      segment.mkdir()
      (segment / "fcamera.hevc").write_bytes(bytes(range(20 + number)))
      (segment / "rlog.zst").write_bytes(b"full log")
      (segment / "qcamera.ts").write_bytes(b"lq")
      (segment / "thumbnail.jpg").write_bytes(b"not a recording")
    unpinned = self.routes / "0000001b--0123456789--0"
    unpinned.mkdir()
    (unpinned / "fcamera.hevc").write_bytes(b"left out")

  def test_lists_only_pinned_recordings_and_their_raw_files(self):
    self.assertEqual(files.pinned_files(), [])
    recording_retention.prioritize("0000001a--8f8f8f8f8f", True)
    listed = [file.wire() for file in files.pinned_files()]
    self.assertEqual(listed, [
      ["0000001a--8f8f8f8f8f--0", "fcamera.hevc", 20], ["0000001a--8f8f8f8f8f--0", "qcamera.ts", 2],
      ["0000001a--8f8f8f8f8f--0", "rlog.zst", 8],
      ["0000001a--8f8f8f8f8f--1", "fcamera.hevc", 21], ["0000001a--8f8f8f8f8f--1", "qcamera.ts", 2],
      ["0000001a--8f8f8f8f8f--1", "rlog.zst", 8],
    ])
    with patch.object(files, "PAGE_FILES", 4):
      first = files.listing_page(files.pinned_files(), 0)
      self.assertEqual((len(first["files"]), first["nextOffset"], first["total"]), (4, 4, 6))
      self.assertIsNone(files.listing_page(files.pinned_files(), 4)["nextOffset"])
      with self.assertRaises(ValueError):
        files.listing_page(files.pinned_files(), 7)

  def test_chunks_are_sealed_to_their_place_and_the_whole_file_comes_back(self):
    activity = self.enterContext(patch.object(files.route_power, "note"))
    rejected = Handler("invalid")
    files.send_route_file(rejected, "chunk=0")
    self.assertEqual(rejected.status, 403)
    activity.assert_not_called()
    recording_retention.prioritize("0000001a--8f8f8f8f8f", True)
    file = files.pinned_files()[0]
    grant = files.grant_file(file, self.identity)
    self.assertEqual((grant["bytes"], grant["chunkBytes"]), (20, 8))
    key = bytes.fromhex(grant["key"])
    received = b""
    for index in range(3):
      handler = Handler(grant["token"])
      files.send_route_file(handler, f"chunk={index}")
      self.assertEqual(activity.call_count, index + 1)
      self.assertEqual(handler.status, 200)
      sealed = handler.sent
      received += AESGCM(key).decrypt(sealed[:12], sealed[12:], files.chunk_aad(file, index))
      with self.assertRaises(InvalidTag):
        AESGCM(key).decrypt(sealed[:12], sealed[12:], files.chunk_aad(file, (index + 1) % 3))
    self.assertEqual(received, bytes(range(20)))
    for query in ("chunk=3", "chunk=-1", "chunk=01", "", "chunk=1&chunk=2"):
      handler = Handler(grant["token"])
      files.send_route_file(handler, query)
      self.assertTrue(handler.status in (400, 409), handler.status)

  def test_grants_end_when_parked_ends_the_pairing_goes_or_the_file_changes(self):
    recording_retention.prioritize("0000001a--8f8f8f8f8f", True)
    file = files.pinned_files()[0]
    other = bond.Bond(uuid4(), bytes(32))
    with self.assertRaises(PermissionError):
      files.grant_file(file, other)
    grant = files.grant_file(file, self.identity)
    handler = Handler("A" * 43)
    files.send_route_file(handler, "chunk=0")
    self.assertEqual(handler.status, 403)
    self.parked.return_value = False
    handler = Handler(grant["token"])
    files.send_route_file(handler, "chunk=0")
    self.assertEqual(handler.status, 403)
    self.parked.return_value = True
    # Refused once while driving, the grant is gone.
    files.send_route_file(handler, "chunk=0")
    self.assertEqual(handler.status, 403)
    grant = files.grant_file(file, self.identity)
    (self.routes / file.segment / file.name).write_bytes(b"replaced with other bytes")
    handler = Handler(grant["token"])
    files.send_route_file(handler, "chunk=0")
    self.assertEqual(handler.status, 404)
    recording_retention.prioritize("0000001a--8f8f8f8f8f", False)
    with self.assertRaises(ValueError):
      files.grant_file(files.RouteFile(file.segment, "rlog.zst", file.signature), self.identity)

  def test_an_idle_grant_expires(self):
    recording_retention.prioritize("0000001a--8f8f8f8f8f", True)
    grant = files.grant_file(files.pinned_files()[0], self.identity)
    with patch.object(time, "monotonic", return_value=time.monotonic() + files.IDLE_SECONDS + 1):
      handler = Handler(grant["token"])
      files.send_route_file(handler, "chunk=0")
    self.assertEqual(handler.status, 403)


class TestPinnedFileCommands(unittest.TestCase):
  def setUp(self):
    self.secret = bytes(range(32))
    self.nonce = bytes(range(8))
    self.params = Mock()
    self.params.get_bool.side_effect = lambda key: key == "IsOffroad"
    self.credential = bond.Bond(uuid4(), self.secret)
    self.connection = session.Session(self.secret, self.nonce, self.params, trusted=self.credential)
    self.enterContext(patch("bluepilot.system.bluetooth.pairing.parked", return_value=True))
    self.enterContext(patch.object(bond, "phones", return_value=(self.credential,)))
    state = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(session.pairing.setup, "STATE", state))
    self.enterContext(patch.object(session.pairing, "LOCK", state / "pairing.lock"))
    signature = (1, 2, 20, 3)
    self.listed = [files.RouteFile(f"0000001a--8f8f8f8f8f--{number}", "fcamera.hevc", signature) for number in range(3)]

  def request(self, sequence, operation, argument):
    body = struct.pack(">II", sequence, (operation << 24) | argument)
    key = hmac.digest(self.secret, session.COMMAND_KEY + self.nonce, "sha256")
    return body + hmac.digest(key, body, "sha256")[:12]

  def document(self, sequence, operation, argument):
    key = hmac.digest(self.secret, session.RESPONSE_KEY + self.nonce, "sha256")
    first = AESGCM(key).decrypt(sequence.to_bytes(12, "big"), self.connection.command(self.request(sequence, operation, argument)),
                                session.RESPONSE_AAD)
    size = int.from_bytes(first[:2], "big")
    body = first[2:]
    while len(body) < size:
      sequence += 1
      page = self.connection.command(self.request(sequence, 11, len(body)))
      body += AESGCM(key).decrypt(sequence.to_bytes(12, "big"), page, session.RESPONSE_AAD)
    return sequence + 1, json.loads(body)

  def test_capability_and_remote_sessions(self):
    self.assertTrue(session.MORE_CAPABILITIES & session.PINNED_FILES_CAPABILITY)
    self.assertNotIn(session.PINNED_FILES, session.REMOTE_COMMANDS)
    self.assertNotIn(session.PINNED_FILE, session.REMOTE_COMMANDS)

  def test_listing_and_grants_follow_the_listing_the_phone_saw(self):
    with (patch("bluepilot.backend.companion_route_files.pinned_files", return_value=self.listed) as scan,
          patch.object(files.RouteFile, "current", lambda file: file),
          patch.object(self.connection, "_download_peer", return_value=("http://192.168.0.54:8089", bytes(32))),
          patch("bluepilot.backend.companion_route_files.grant_file", return_value={"token": "example"}) as grant):
      sequence, page = self.document(1, session.PINNED_FILES, 0)
      self.assertEqual(page["files"][1], ["0000001a--8f8f8f8f8f--1", "fcamera.hevc", 20])
      self.assertEqual((page["first"], page["total"], page["nextOffset"]), (0, 3, None))
      sequence, reply = self.document(sequence, session.PINNED_FILE, 2)
      self.assertEqual((reply["address"], reply["proofKey"], reply["token"]), ("http://192.168.0.54:8089", "00" * 32, "example"))
      self.assertEqual(grant.call_args.args, (self.listed[2], self.credential))
      with self.assertRaises(ValueError):
        self.connection.command(self.request(sequence, session.PINNED_FILE, 3))
      scan.assert_called_once_with()

  def test_a_changed_file_or_driving_refuses_the_grant(self):
    with (patch("bluepilot.backend.companion_route_files.pinned_files", return_value=self.listed),
          patch.object(files.RouteFile, "current", lambda file: None)):
      sequence, _ = self.document(1, session.PINNED_FILES, 0)
      with self.assertRaises(ValueError):
        self.connection.command(self.request(sequence, session.PINNED_FILE, 0))
    self.params.get_bool.side_effect = lambda key: False
    with self.assertRaises(PermissionError):
      self.connection.command(self.request(sequence + 1, session.PINNED_FILES, 0))


if __name__ == "__main__":
  unittest.main()
