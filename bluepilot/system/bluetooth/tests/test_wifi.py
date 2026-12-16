import hmac
import json
from pathlib import Path
import struct
import tempfile
from threading import Lock
import time
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system import wifi_networks
from bluepilot.system.bluetooth import bond, link_log, phone_hotspot, session, wifi
from bluepilot.system.tests.test_wifi_networks import FakeNM

PHONE = "a" * 16


class Params:
  def __init__(self, **values):
    self.values = dict(values)

  def get(self, key):
    return self.values.get(key)

  def put(self, key, value):
    self.values[key] = value


class WifiState(unittest.TestCase):
  def setUp(self):
    self.state = Path(self.enterContext(tempfile.TemporaryDirectory()))
    boot = self.state / "boot_id"
    boot.write_text("boot")
    self.enterContext(patch.object(wifi.setup, "STATE", self.state))
    self.enterContext(patch.object(wifi.setup, "BOOT_ID", boot))
    self.enterContext(patch.object(wifi.pairing, "LOCK", self.state / "pairing.lock"))
    self.enterContext(patch.object(link_log, "PATH", self.state / "companion-link.log"))
    self.enterContext(patch.object(phone_hotspot, "STATE_FILE", self.state / "phone-hotspot"))
    self.parked = self.enterContext(patch.object(wifi.pairing, "parked", return_value=True))
    self.nm = FakeNM()
    self.started = []
    self.lease = Lock()
    self.requests = wifi.Requests(self.nm, sleep=self.nm.sleep, address=lambda: "192.168.1.20", lease=self.lease,
                                  start=lambda target, *args: self.started.append((target, args)))

  def run_change(self):
    target, args = self.started.pop()
    target(*args)


class TestWifiRequests(WifiState):
  def test_a_join_waits_for_the_screen_and_never_writes_the_password(self):
    self.nm.see("Home", 80)
    params = Params()
    reply = self.requests.submit(PHONE, {"action": "connect", "ssid": "Home", "password": "correct horse"}, params)
    self.assertEqual(reply["state"], "waiting")
    self.assertLessEqual(reply["seconds"], wifi.APPROVAL_SECONDS)
    for path in self.state.iterdir():
      self.assertNotIn(b"correct horse", path.read_bytes(), path.name)
    request = wifi.pending_request()
    self.assertEqual({key: request[key] for key in ("action", "ssid", "phone")}, {"action": "connect", "ssid": "Home", "phone": PHONE})
    self.assertEqual(self.nm.connections, {})  # nothing happens before the answer

    self.assertFalse(wifi.answer("0" * 32, "allow"))
    self.assertFalse(wifi.answer(request["key"], "maybe"))
    self.assertTrue(wifi.answer(request["key"], "allow"))
    self.assertIsNone(wifi.pending_request())
    self.run_change()
    result = self.requests.result(PHONE, reply["token"])
    self.assertEqual(result, {"token": reply["token"], "state": "done", "action": "connect", "ssid": "Home", "address": "192.168.1.20"})
    (entry,) = self.nm.connections.values()
    self.assertEqual(entry["settings"]["802-11-wireless-security"]["psk"], ("s", "correct horse"))
    self.assertEqual(wifi_networks.held(), "Home")
    self.assertFalse((self.state / "wifi-answer").exists())
    self.assertEqual(self.requests.result("b" * 16, reply["token"])["code"], "unknown")  # another phone's change
    log = (self.state / "companion-link.log").read_text()
    self.assertNotIn("Home", log)

  def test_declined_expired_and_cancelled_changes_do_nothing(self):
    keep = self.nm.add("Cabin")
    params = Params()

    reply = self.requests.submit(PHONE, {"action": "forget", "ssid": "Cabin"}, params)
    self.assertTrue(wifi.answer(wifi.pending_request()["key"], "deny"))
    self.run_change()
    self.assertEqual(self.requests.result(PHONE, reply["token"])["state"], "denied")

    reply = self.requests.submit(PHONE, {"action": "forget", "ssid": "Cabin"}, params)
    self.assertEqual(self.requests.submit(PHONE, {"action": "forget", "ssid": "Cabin"}, params)["code"], "busy")
    with patch.object(wifi.time, "monotonic", return_value=time.monotonic() + wifi.APPROVAL_SECONDS + 1):
      self.assertIsNone(wifi.pending_request())  # the screen stops asking
    self.requests._clock = lambda: time.monotonic() + wifi.APPROVAL_SECONDS + 1
    self.run_change()
    self.assertEqual(self.requests.result(PHONE, reply["token"])["state"], "expired")
    self.assertFalse((self.state / "wifi-request").exists())

    self.requests._clock = time.monotonic
    reply = self.requests.submit(PHONE, {"action": "forget", "ssid": "Cabin"}, params)
    key = wifi.pending_request()["key"]
    self.assertEqual(self.requests.cancel(PHONE, reply["token"])["state"], "cancelled")
    self.assertIsNone(wifi.pending_request())
    self.assertFalse(wifi.answer(key, "allow"))
    self.run_change()
    self.assertEqual(self.requests.result(PHONE, reply["token"])["state"], "cancelled")

    reply = self.requests.submit(PHONE, {"action": "forget", "ssid": "Cabin"}, params)
    self.parked.return_value = False
    self.assertIsNone(wifi.pending_request())
    self.run_change()
    self.assertEqual(self.requests.result(PHONE, reply["token"])["state"], "expired")
    self.assertEqual(list(self.nm.connections), [keep])

  def test_a_failed_join_reports_why(self):
    self.nm.see("Home", 80)
    self.nm.join = "auth"
    reply = self.requests.submit(PHONE, {"action": "connect", "ssid": "Home", "password": "wrong password"}, Params())
    wifi.answer(wifi.pending_request()["key"], "allow")
    self.run_change()
    result = self.requests.result(PHONE, reply["token"])
    self.assertEqual((result["state"], result["reason"]), ("failed", "wrong_password"))
    self.assertIsNone(wifi_networks.held())

    self.nm.join = "ok"
    with self.lease:  # the comma's media hotspot holds wlan0
      reply = self.requests.submit(PHONE, {"action": "connect", "ssid": "Home", "password": "correct horse"}, Params())
      wifi.answer(wifi.pending_request()["key"], "allow")
      self.run_change()
    self.assertEqual(self.requests.result(PHONE, reply["token"])["reason"], "busy")

  def test_forget_tidies_the_preferred_network_and_the_phone_hotspot(self):
    self.nm.add("Truck phone", identifier=phone_hotspot.CONNECTION_ID)
    phone_hotspot.STATE_FILE.write_text("Truck phone")
    params = Params(WifiFavoriteSSID="Truck phone")
    self.assertEqual(self.requests.submit(PHONE, {"action": "connect", "ssid": "Truck phone", "password": "correct horse"}, params)["code"],
                     "phone_hotspot")
    self.requests.submit(PHONE, {"action": "forget", "ssid": "Truck phone"}, params)
    wifi.answer(wifi.pending_request()["key"], "allow")
    self.run_change()
    self.assertEqual(self.nm.connections, {})
    self.assertFalse(phone_hotspot.STATE_FILE.exists())
    self.assertEqual(params.values["WifiFavoriteSSID"], "")

  def test_order_makes_the_first_network_preferred(self):
    home, cabin = self.nm.add("Home"), self.nm.add("Cabin")
    wifi_networks.hold("Cabin")
    params = Params(WifiFavoriteSSID="Home")
    self.requests.submit(PHONE, {"action": "order", "ssids": ["Cabin", "Home"]}, params)
    self.assertEqual(wifi.pending_request()["count"], 2)
    wifi.answer(wifi.pending_request()["key"], "allow")
    self.run_change()
    priority = {path: self.nm.connections[path]["settings"]["connection"]["autoconnect-priority"][1] for path in (home, cabin)}
    self.assertEqual(priority, {cabin: 2, home: 1})
    self.assertEqual(params.values["WifiFavoriteSSID"], "Cabin")
    self.assertIsNone(wifi_networks.held())

  def test_read_lists_networks_scans_and_carries_this_phones_change(self):
    self.nm._activate(self.nm.add("Home"))
    self.nm.see("Home", 70)
    document = self.requests.read(PHONE, Params(), scan=True)
    self.assertTrue(document["scanning"])
    self.assertEqual(document["current"]["address"], "192.168.1.20")
    self.assertIsNone(document["change"])
    self.nm.scans += 1  # the scan finished
    self.assertFalse(self.requests.read(PHONE, Params())["scanning"])
    reply = self.requests.submit(PHONE, {"action": "forget", "ssid": "Home"}, Params())
    self.assertEqual(self.requests.read(PHONE, Params())["change"]["token"], reply["token"])
    self.assertIsNone(self.requests.read("b" * 16, Params())["change"])

    def unreachable():
      raise OSError("no bus")
    self.assertEqual(wifi.Requests(unreachable).read(PHONE, Params()), {"error": "The comma could not read its Wi-Fi."})

  def test_parse_change_takes_only_known_shapes(self):
    for value in ({"action": "connect", "ssid": "Home", "password": "x", "extra": 1}, {"action": "connect", "ssid": ""},
                  {"action": "connect", "ssid": "Home", "hidden": "yes"}, {"action": "forget"},
                  {"action": "order", "ssids": []}, {"action": "order", "ssids": ["A", "A"]}, {"action": "reboot"}, ["connect"]):
      with self.assertRaises(ValueError, msg=value):
        wifi.parse_change(value)
    self.assertEqual(wifi.parse_change({"action": "connect", "ssid": "Home"}),
                     {"action": "connect", "ssid": "Home", "password": None, "hidden": False})


class TestWifiSession(WifiState):
  def setUp(self):
    super().setUp()
    self.secret, self.nonce = bytes(range(32)), bytes(range(8))
    self.trusted = bond.Bond(uuid4(), self.secret, id=PHONE)
    self.connection = session.Session(self.secret, self.nonce, Mock(), trusted=self.trusted)
    self.enterContext(patch.object(bond, "trusted", return_value=True))
    self.enterContext(patch.object(session.pairing, "parked", return_value=True))
    self.enterContext(patch.object(wifi, "REQUESTS", self.requests))
    self.sequence = 0

  def command(self, operation, argument, fragment=b""):
    self.sequence += 1
    body = struct.pack(">II", self.sequence, (operation << 24) | argument) + fragment
    key = hmac.digest(self.secret, session.COMMAND_KEY + self.nonce, "sha256")
    reply = self.connection.command(body + hmac.digest(key, body, "sha256")[:12])
    response = hmac.digest(self.secret, session.RESPONSE_KEY + self.nonce, "sha256")
    return AESGCM(response).decrypt(self.sequence.to_bytes(12, "big"), reply, session.RESPONSE_AAD)

  def document(self, first):
    size, body = int.from_bytes(first[:2], "big"), first[2:]
    while len(body) < size:
      body += self.command(11, len(body))
    return json.loads(body)

  def change(self, value, chunk_size=40):
    cipher = AESGCM(hmac.digest(self.secret, session.WIFI_KEY + self.nonce, "sha256"))
    sealed = cipher.encrypt((self.sequence + 1).to_bytes(12, "big"), json.dumps(value).encode(), session.WIFI_AAD)
    reply = self.command(session.WIFI_CHANGE, len(sealed), sealed[:chunk_size])
    for offset in range(chunk_size, len(sealed), chunk_size or 3):
      self.assertEqual(reply, b"")
      chunk = sealed[offset:offset + (chunk_size or 3)]
      reply = (self.command(session.WIFI_MORE, 0, chunk) if chunk_size else
               self.command(session.WIFI_MORE, int.from_bytes(chunk.ljust(3, b"\0"), "big")))
    return self.document(reply)

  def test_hello_offers_wifi(self):
    response = hmac.digest(self.secret, session.RESPONSE_KEY + self.nonce, "sha256")
    hello = AESGCM(response).decrypt(bytes(12), self.connection.hello(), session.RESPONSE_AAD)
    self.assertTrue(hello[3] & session.WIFI_CAPABILITY)

  def test_changes_go_over_bluetooth_sealed_and_read_back(self):
    self.nm.add("Cabin")
    self.nm.see("Cabin", 60)
    listing = self.document(self.command(session.WIFI, 1))
    self.assertEqual([row["ssid"] for row in listing["saved"]], ["Cabin"])
    for chunk_size in (40, 0):
      reply = self.change({"action": "forget", "ssid": "Cabin"}, chunk_size)
      self.assertEqual(reply["state"], "waiting")
      self.assertEqual(self.document(self.command(session.WIFI_CANCEL, reply["token"]))["state"], "cancelled")
    self.assertEqual(self.change({"action": "forget"})["code"], "invalid")
    reply = self.change({"action": "forget", "ssid": "Cabin"})
    wifi.answer(wifi.pending_request()["key"], "allow")
    self.started[-1][0](*self.started[-1][1])
    self.assertEqual(self.document(self.command(session.WIFI_RESULT, reply["token"]))["state"], "done")
    self.assertEqual(self.nm.connections, {})
    with self.assertRaisesRegex(ValueError, "Invalid Wi-Fi change size"):
      self.command(session.WIFI_CHANGE, session.MAX_WIFI_CHANGE + 1)
    with self.assertRaisesRegex(ValueError, "authentication"):
      self.command(session.WIFI_CHANGE, 17, bytes(17))

  def test_a_session_over_wifi_reads_but_cannot_change(self):
    self.connection.over_wifi = True
    self.assertIn("saved", self.document(self.command(session.WIFI, 0)))
    self.assertEqual(self.change({"action": "forget", "ssid": "Cabin"})["code"], "bluetooth_only")
    self.assertIsNone(wifi.pending_request())

  def test_a_pairing_session_cannot_reach_wifi(self):
    self.connection = session.Session(self.secret, self.nonce, Mock())
    with self.assertRaises(PermissionError):
      self.command(session.WIFI, 0)


if __name__ == "__main__":
  unittest.main()
