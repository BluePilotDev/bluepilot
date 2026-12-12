import base64
import hmac
import http.client
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system.bluetooth import bond, lan, session


class TestCompanionWifiSession(unittest.TestCase):
  def setUp(self):
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    (root / "IsOffroad").write_text("1")
    self.params = Mock()
    self.params.get_bool.side_effect = lambda key: key == "IsOffroad"
    self.enterContext(patch.object(bond, "BOND_FILE", root / "bond.json"))
    self.enterContext(patch.object(bond.setup, "STATE", root))
    self.enterContext(patch.object(session.pairing, "PARAMS", root))
    self.enterContext(patch.object(session.pairing, "LOCK", root / "pairing.lock"))
    self.enterContext(patch.object(session.pairing, "parked", return_value=True))
    self.enterContext(patch("openpilot.common.params.Params", return_value=self.params))
    self.enterContext(patch.object(lan, "OPEN_INTERVAL", 0))
    with patch.object(session.pairing, "parked", return_value=False):
      self.saved = bond.enroll(uuid4())
    self.server = lan.SessionServer(("127.0.0.1", 0), self.saved)
    self.addCleanup(self.server.close)

  def call(self, method, path, body=None):
    connection = http.client.HTTPConnection(*self.server.server_address, timeout=5)
    try:
      connection.request(method, path, None if body is None else base64.b64encode(body))
      response = connection.getresponse()
      return response.status, base64.b64decode(response.read())
    finally:
      connection.close()

  def open(self, nonce=bytes(range(8)), secret=None):
    status, reply = self.call("GET", "/api/companion/session/challenge")
    self.assertEqual(status, 200)
    handle, challenge = reply[:16], reply[16:]
    tag = hmac.digest(secret or self.saved.secret, session.RECONNECT_REQUEST + challenge + nonce, "sha256")[:12]
    status, reply = self.call("POST", "/api/companion/session/open", handle + nonce + tag)
    return status, reply, challenge + nonce

  def test_the_saved_phone_opens_a_session_and_sends_sealed_commands(self):
    status, reply, transcript = self.open()
    self.assertEqual(status, 200)
    token, hello = reply[:16], reply[16:]
    response_key = hmac.digest(self.saved.secret, session.RESPONSE_KEY + transcript, "sha256")
    self.assertEqual(AESGCM(response_key).decrypt(bytes(12), hello, session.RESPONSE_AAD)[-2:],
                     bytes([session.PARKED_CAPABILITIES, session.EXTENDED_CAPABILITIES]))

    body = struct.pack(">II", 1, 0)
    command_key = hmac.digest(self.saved.secret, session.COMMAND_KEY + transcript, "sha256")
    request = body + hmac.digest(command_key, body, "sha256")[:12]
    status, reply = self.call("POST", "/api/companion/session/command", token + request)
    self.assertEqual(status, 200)
    self.assertEqual(len(AESGCM(response_key).decrypt((1).to_bytes(12, "big"), reply, session.RESPONSE_AAD)), 1)

    # The same command again is a replay, and a wrong handle reaches no session.
    self.assertEqual(self.call("POST", "/api/companion/session/command", token + request)[0], 403)
    self.assertEqual(self.call("POST", "/api/companion/session/command", bytes(16) + request)[0], 403)

  def test_a_wrong_secret_or_a_used_challenge_is_refused(self):
    self.assertEqual(self.open(secret=bytes(32))[0], 403)
    _, reply = self.call("GET", "/api/companion/session/challenge")
    handle, challenge = reply[:16], reply[16:]
    nonce = bytes(8)
    tag = hmac.digest(self.saved.secret, session.RECONNECT_REQUEST + challenge + nonce, "sha256")[:12]
    self.assertEqual(self.call("POST", "/api/companion/session/open", handle + nonce + tag)[0], 200)
    self.assertEqual(self.call("POST", "/api/companion/session/open", handle + nonce + tag)[0], 403)

  def test_nothing_is_offered_once_the_comma_is_driving_or_the_phone_is_forgotten(self):
    with patch.object(session.pairing, "parked", return_value=False):
      self.assertEqual(self.call("GET", "/api/companion/session/challenge")[0], 403)
    status, reply, _ = self.open()
    self.assertEqual(status, 200)
    with patch.object(session.pairing, "parked", return_value=False):
      self.server.maintain()
    body = struct.pack(">II", 1, 0)
    self.assertEqual(self.call("POST", "/api/companion/session/command", reply[:16] + body + bytes(12))[0], 403)
    with patch.object(session.pairing, "parked", return_value=False):
      bond.revoke()
    self.assertEqual(self.call("GET", "/api/companion/session/challenge")[0], 403)

  def test_the_announcement_tag_needs_the_bond_secret(self):
    nonce = bytes(range(8))
    tag = lan.announcement_tag(self.saved.secret, nonce)
    self.assertEqual(len(tag), 16)
    self.assertNotEqual(tag, lan.announcement_tag(bytes(32), nonce))
    self.assertNotEqual(tag, lan.announcement_tag(self.saved.secret, bytes(8)))


if __name__ == "__main__":
  unittest.main()
