import base64
import hmac
import http.client
import os
from pathlib import Path
import struct
import tempfile
import time
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system.bluetooth import bond, lan, links, session
from bluepilot.system.companion_tailnet import tailnet


class TestCompanionWifiSession(unittest.TestCase):
  def setUp(self):
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    (root / "IsOffroad").write_text("1")
    # No tailnet node unless a test writes its record
    self.enterContext(patch.dict(os.environ, {"BP_COMPANION_TAILNET_SHM": str(root / "tailnet"),
                                              "BP_COMPANION_LINKS": str(root / "links.json")}))
    # the open sessions live in the links module, not the file: start each test without the last one's
    self.enterContext(patch.dict(links._open, clear=True))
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
    self.server = lan.SessionServer(("127.0.0.1", 0), bond.phones())
    self.addCleanup(self.server.close)

  def second_phone(self):
    """Pairs another phone with the comma's service and serves both, as the announcer does once it sees the pairing."""
    other = bond.enroll(self.saved.service)
    self.server.close()
    self.server = lan.SessionServer(("127.0.0.1", 0), bond.phones())
    return other

  def call(self, method, path, body=None):
    connection = http.client.HTTPConnection(*self.server.server_address, timeout=5)
    try:
      connection.request(method, path, None if body is None else base64.b64encode(body))
      response = connection.getresponse()
      return response.status, base64.b64decode(response.read())
    finally:
      connection.close()

  def command(self, secret, token, transcript, sequence):
    body = struct.pack(">II", sequence, 0)
    command_key = hmac.digest(secret, session.COMMAND_KEY + transcript, "sha256")
    return self.call("POST", "/api/companion/session/command", token + body + hmac.digest(command_key, body, "sha256")[:12])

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
    self.assertEqual(AESGCM(response_key).decrypt(bytes(12), hello, session.RESPONSE_AAD)[1:],
                     bytes([session.PARKED_CAPABILITIES, session.EXTENDED_CAPABILITIES, session.MORE_CAPABILITIES,
                            session.MAP_TILES_CAPABILITY | session.STEERING_DATABASE_CAPABILITY]))
    # A session the Wi-Fi network carries cannot change the comma's Wi-Fi (wifi.py)
    self.assertTrue(all(opened.over_wifi for _, opened in self.server._sessions.values()))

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


  def test_each_paired_phone_holds_its_own_session(self):
    other = self.second_phone()
    status, first, first_transcript = self.open()
    self.assertEqual(status, 200)
    status, second, second_transcript = self.open(secret=other.secret)
    self.assertEqual(status, 200)
    # Each phone's session takes only its own sealed commands; opening the second left the first open
    self.assertEqual(self.command(self.saved.secret, first[:16], first_transcript, 1)[0], 200)
    self.assertEqual(self.command(other.secret, second[:16], second_transcript, 1)[0], 200)
    self.assertEqual(self.command(other.secret, first[:16], first_transcript, 2)[0], 403)
    # A phone's new session replaces only its own
    status, again, again_transcript = self.open(nonce=bytes(8))
    self.assertEqual(status, 200)
    self.assertEqual(self.command(self.saved.secret, first[:16], first_transcript, 3)[0], 403)
    self.assertEqual(self.command(self.saved.secret, again[:16], again_transcript, 1)[0], 200)
    self.assertEqual(self.command(other.secret, second[:16], second_transcript, 2)[0], 200)

  def test_forgetting_one_phone_ends_its_session_and_keeps_the_other(self):
    other = self.second_phone()
    _, first, first_transcript = self.open()
    _, second, second_transcript = self.open(secret=other.secret)
    bond.forget(other)
    self.server.maintain()
    self.assertEqual(self.command(other.secret, second[:16], second_transcript, 1)[0], 403)
    self.assertEqual(self.command(self.saved.secret, first[:16], first_transcript, 1)[0], 200)
    # The forgotten phone's proof opens nothing once the announcer serves the phones left
    self.server.close()
    self.server = lan.SessionServer(("127.0.0.1", 0), bond.phones())
    self.assertEqual(self.open(secret=other.secret)[0], 403)
    self.assertEqual(self.open()[0], 200)

  def test_each_phone_gets_its_own_announcement(self):
    other = self.second_phone()
    announcer = lan.Announcer()
    with (patch.object(lan, "wifi_address", return_value="127.0.0.1"),
          patch.object(lan.shutil, "which", return_value="/usr/bin/avahi-publish"),
          patch.object(lan.subprocess, "Popen") as publish):
      publish.return_value.poll.return_value = None
      announcer.update()
      try:
        self.assertEqual(publish.call_count, 2)
        names, tags = [], []
        for call in publish.call_args_list:
          command = call.args[0]
          names.append(command[2])
          txt = dict(item.split("=", 1) for item in command[5:])
          tags.append((bytes.fromhex(txt["n"]), txt["t"]))
        self.assertEqual(len(set(names)), 2)
        self.assertEqual(tags[0][1], lan.announcement_tag(self.saved.secret, tags[0][0]))
        self.assertEqual(tags[1][1], lan.announcement_tag(other.secret, tags[1][0]))
        # Forgetting a phone announces again for the phone left
        bond.forget(other)
        announcer.update()
        self.assertEqual(publish.call_count, 3)
        self.assertEqual(announcer.server.phones, (self.saved,))
      finally:
        announcer.stop()


class TestRemoteAccessListener(unittest.TestCase):
  """The listener for a phone on the owner's tailnet (bluepilot/system/companion_tailnet), beside the Wi-Fi one. It
  borrows the Wi-Fi session tests' setup and helpers without running their tests again."""

  TAILNET_IP = "100.101.102.103"
  call = TestCompanionWifiSession.call
  open = TestCompanionWifiSession.open

  def setUp(self):
    TestCompanionWifiSession.setUp(self)  # type: ignore[arg-type]
    self.enterContext(patch.object(lan.tailnet, "PORT", 0))  # any free port, as a test cannot count on one
    self.announcer = lan.Announcer()
    self.addCleanup(self.announcer.stop)

  def connect_node(self, state=tailnet.CONNECTED, heartbeat=None):
    tailnet.write_record({"state": state, "ip": self.TAILNET_IP, "heartbeat": time.monotonic() if heartbeat is None else heartbeat})

  def test_it_listens_on_loopback_while_the_node_is_connected(self):
    with patch.object(lan, "wifi_address", return_value=None):
      self.announcer.update()
      self.assertIsNone(self.announcer.tailnet_server)
      self.connect_node(tailnet.SIGN_IN)
      self.announcer.update()
      self.assertIsNone(self.announcer.tailnet_server)
      self.connect_node()
      self.announcer.update()
    server = self.announcer.tailnet_server
    self.assertIsNotNone(server)
    self.assertEqual((server.server_address[0], server.media_host), ("127.0.0.1", self.TAILNET_IP))
    self.assertIsNone(self.announcer.server)

    # its sessions are network sessions that hand out the tailnet address
    self.server = server
    status, _, _ = self.open()
    self.assertEqual(status, 200)
    opened = next(iter(server._sessions.values()))[1]
    self.assertEqual((opened.over_wifi, opened.tailnet_host), (True, self.TAILNET_IP))

    # a node whose process died, a drive, and a node that stopped each close it
    with patch.object(lan, "wifi_address", return_value=None):
      self.connect_node(heartbeat=time.monotonic() - tailnet.STALE_S - 1)
      self.announcer.update()
      self.assertIsNone(self.announcer.tailnet_server)
      self.connect_node()
      self.announcer.update()
      self.assertIsNotNone(self.announcer.tailnet_server)
      with patch.object(session.pairing, "parked", return_value=False):
        self.announcer.update()
      self.assertIsNone(self.announcer.tailnet_server)
      self.announcer.update()
      self.connect_node(tailnet.STOPPED)
      self.announcer.update()
      self.assertIsNone(self.announcer.tailnet_server)

  def test_the_wifi_listener_and_the_tailnet_listener_come_and_go_apart(self):
    self.connect_node()
    with (patch.object(lan, "wifi_address", return_value="127.0.0.1") as wifi,
          patch.object(lan.shutil, "which", return_value="/usr/bin/avahi-publish"),
          patch.object(lan.subprocess, "Popen") as publish):
      publish.return_value.poll.return_value = None
      self.announcer.update()
      remote = self.announcer.tailnet_server
      self.assertIsNotNone(self.announcer.server)
      self.assertIsNotNone(remote)
      # only the Wi-Fi listener is announced
      self.assertEqual(publish.call_count, 1)
      wifi.return_value = None
      self.announcer.update()
      self.assertIsNone(self.announcer.server)
      self.assertIs(self.announcer.tailnet_server, remote)
      wifi.return_value = "127.0.0.1"
      self.announcer.update()
      self.connect_node(tailnet.STOPPED)
      self.announcer.update()
      self.assertIsNotNone(self.announcer.server)
      self.assertIsNone(self.announcer.tailnet_server)


if __name__ == "__main__":
  unittest.main()
