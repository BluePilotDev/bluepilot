import os
import tempfile
import time
import unittest
from unittest.mock import patch

from openpilot.bluepilot.system.bluetooth import bond, links
from openpilot.bluepilot.system.companion_tailnet import tailnet
from openpilot.selfdrive.ui.bp.lib import companion_status as status


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def put_bool(self, key, value):
    self.values[key] = value


def record(state, **extra):
  return {"state": state, "heartbeat": time.monotonic(), **extra}


class TestRemoteStatus(unittest.TestCase):
  def test_each_state_reads_as_a_few_words(self):
    on = FakeParams(**{tailnet.PARAM: True})
    cases = [
      (FakeParams(), {}, False, "Off", status.OFF),
      (on, record(tailnet.STARTING), False, "Starting", status.WARNING),
      (on, record(tailnet.SIGN_IN, auth_url="https://login.tailscale.com/a/x"), False, "Sign in needed", status.ACCENT),
      (on, record(tailnet.APPROVAL), True, "Waiting for approval", status.WARNING),
      (on, record(tailnet.CONNECTED, ip="100.101.102.103", hostname="bluepilot-x"), True, "Connected", status.GOOD),
      (on, record(tailnet.ERROR, error="no route"), False, "Error", status.DANGER),
      (on, {}, False, "Parked only", status.OFF),
      (FakeParams(**{tailnet.SIGN_OUT: True}), {}, True, "Signing out", status.WARNING),
    ]
    for params, rec, login, headline, tone in cases:
      with self.subTest(headline=headline):
        remote = status.remote(params, rec, has_login=login)
        self.assertEqual((remote.headline, remote.tone), (headline, tone))
        self.assertEqual(remote.short, remote.short.lower())
    connected = status.remote(on, cases[4][1], has_login=True)
    self.assertEqual(connected.address, "100.101.102.103")
    self.assertTrue("bluepilot-x" in connected.detail, connected.detail)
    self.assertEqual(status.remote(on, cases[2][1]).sign_in_url, "https://login.tailscale.com/a/x")
    self.assertEqual(status.remote(on, cases[5][1]).detail, "no route")

  def test_sign_out_needs_a_sign_in_to_forget(self):
    self.assertFalse(status.remote(FakeParams(), {}, has_login=False).can_sign_out)
    self.assertTrue(status.remote(FakeParams(), {}, has_login=True).can_sign_out)
    self.assertTrue(status.remote(FakeParams(**{tailnet.PARAM: True}), record(tailnet.SIGN_IN), has_login=False).can_sign_out)

  def test_a_grayed_switch_says_why(self):
    # each thing remote access waits for, in the order the owner meets it; nothing once all three hold
    cases = [
      (False, True, True, "car off to turn on"),
      (True, False, True, "turn on Bluetooth first"),
      (True, True, False, "pair a phone first"),
      (False, False, False, "car off to turn on"),
    ]
    for parked, bluetooth, paired, short in cases:
      with self.subTest(short=short, parked=parked, bluetooth=bluetooth, paired=paired), patch.object(bond, "paired", return_value=paired):
        blocked = status.remote_blocked(parked, bluetooth)
        self.assertIsNotNone(blocked)
        self.assertEqual(blocked[0] if blocked else None, short)
        self.assertTrue(blocked and blocked[1].endswith("."))
        self.assertFalse(status.can_change_remote(parked, bluetooth))
    with patch.object(bond, "paired", return_value=True):
      self.assertIsNone(status.remote_blocked(True, True))
      self.assertTrue(status.can_change_remote(True, True))

  def test_changes_set_the_params_the_node_reads(self):
    params = FakeParams()
    status.set_remote(params, True)
    status.set_remote_settings(params, True)
    self.assertTrue(params.values[tailnet.PARAM] and params.values[tailnet.REMOTE_SETTINGS])
    self.assertTrue(status.remote(params, {}, has_login=False).settings)
    status.sign_out(params)
    self.assertEqual((params.values[tailnet.PARAM], params.values[tailnet.SIGN_OUT]), (False, True))


class TestConnected(unittest.TestCase):
  def setUp(self):
    folder = self.enterContext(tempfile.TemporaryDirectory())
    self.enterContext(patch.dict(os.environ, {"BP_COMPANION_LINKS": os.path.join(folder, "links.json")}))
    self.phones = [bond.Phone("a" * 16, "Sam's iPhone", 1.0), bond.Phone("b" * 16, "", 2.0)]

  def test_lists_each_paired_phone_and_its_links(self):
    self.assertEqual(status.connected_summary(self.phones), "No phone connected")
    links.note(1, "a" * 16, links.TAILSCALE)
    links.note(2, "a" * 16, links.BLUETOOTH)
    links.note(3, "f" * 16, links.WIFI)  # forgotten since: not listed
    self.assertEqual(status.connected(self.phones), {"a" * 16: ["Bluetooth", "Tailscale"]})
    self.assertEqual(status.connected_summary(self.phones), "Sam's iPhone over Bluetooth + Tailscale")
    links.note(4, "b" * 16, links.WIFI)
    self.assertEqual(status.connected_summary(self.phones), "2 phones connected")
    for key in (1, 2):
      links.drop(key)
    self.assertEqual(status.connected_summary(self.phones), "Phone 2 over Wi-Fi")
    for key in (3, 4):
      links.drop(key)

  def test_no_file_means_nobody(self):
    self.assertEqual(links.read(), [])
    with open(links.path(), "w") as f:
      f.write("not json")
    self.assertEqual(links.read(), [])


if __name__ == "__main__":
  unittest.main()
