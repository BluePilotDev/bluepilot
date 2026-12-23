import hmac
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system import recording_cleanup
from bluepilot.system.bluetooth import bond, session


class TestRecordingRemovalSession(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.route = "2026-01-01--12-00-00"
    self.clip = self.root / f"{self.route}--0"
    self.clip.mkdir()
    (self.clip / "qlog").write_bytes(b"fixture")
    self.params = Mock()
    self.params.get_bool.return_value = True
    secret, nonce = bytes(range(32)), bytes(range(8))
    self.trusted = bond.Bond(uuid4(), secret)
    self.connection = session.Session(secret, nonce, self.params, trusted=self.trusted)
    self.connection._routes = [{"baseName": self.route}, {"baseName": "another-drive"}]
    self.connection._active_route = self.route
    self.connection._active_clips = {0: (self.clip, ["lq"])}
    self.sequence = 0
    self.key = hmac.digest(secret, session.COMMAND_KEY + nonce, "sha256")
    self.cipher = AESGCM(hmac.digest(secret, session.RESPONSE_KEY + nonce, "sha256"))
    self.enterContext(patch("bluepilot.backend.config.ROUTES_DIR", self.root))
    self.enterContext(patch("bluepilot.backend.companion.external_recording_root", return_value=None))
    self.enterContext(patch.object(session.pairing, "parked", return_value=True))
    self.enterContext(patch.object(bond, "phones", return_value=(self.trusted,)))
    self.enterContext(patch.object(recording_cleanup, "_lock_path", return_value=self.root / "mutation.lock"))
    self.addCleanup(self.connection.close)

  def invoke(self, operation, argument):
    self.sequence += 1
    body = struct.pack(">II", self.sequence, operation << 24 | argument)
    reply = self.connection.command(body + hmac.digest(self.key, body, "sha256")[:12])
    data = self.cipher.decrypt(self.sequence.to_bytes(12, "big"), reply, session.RESPONSE_AAD)
    return json.loads(data[2:])

  def review(self):
    reply = self.invoke(66, 0)
    if reply.get("pending"):
      self.connection._removal_review_job[1].result(timeout=2)
      reply = self.invoke(66, 0)
    return reply

  def confirm(self, token):
    reply = self.invoke(67, token)
    if reply.get("pending"):
      self.connection._pending_removal.future.result(timeout=2)
      reply = self.invoke(67, token)
    return reply

  def test_review_alone_never_mutates_and_replayed_confirmation_only_reads_the_receipt(self):
    with self.assertRaises(ValueError):
      self.invoke(66, 1)
    review = self.review()
    self.assertEqual((review["route"], review["segments"], review["copies"], review["bytes"]), (self.route, 1, 1, 7))
    self.assertTrue(self.clip.is_dir())
    with self.assertRaises(ValueError):
      self.invoke(67, review["token"] + 1)
    receipt = self.confirm(review["token"])
    self.assertEqual(receipt, {"route": self.route, "removed": 1, "reviewed": 1})
    self.clip.mkdir()
    self.assertEqual(self.confirm(review["token"]), receipt)
    self.assertTrue(self.clip.is_dir())

  def test_expiry_and_ignition_change_both_refuse_to_start_removal(self):
    review = self.review()
    self.params.get_bool.return_value = False
    with self.assertRaises(PermissionError):
      self.invoke(67, review["token"])
    self.params.get_bool.return_value = True
    self.connection._pending_removal.expires = 0
    self.assertIn("expired", self.confirm(review["token"])["error"])
    self.assertTrue(self.clip.is_dir())

  def test_closing_the_route_invalidates_the_pending_confirmation(self):
    review = self.review()
    self.connection.close()
    with self.assertRaises(ValueError):
      self.invoke(67, review["token"])
    self.assertTrue(self.clip.is_dir())
