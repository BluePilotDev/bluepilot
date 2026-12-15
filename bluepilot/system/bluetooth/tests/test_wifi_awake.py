import os
import socket
import tempfile
import unittest
from threading import Thread
from unittest.mock import patch

from bluepilot.system.bluetooth import wifi_awake
from bluepilot.system.bluetooth.wifi_awake import REASSERT_SECONDS, WifiAwake, wpa_command


class TestWifiAwake(unittest.TestCase):
  def setUp(self):
    self.now = 100.
    self.sent = []
    self.notes = []
    self.answer = True
    self.awake = WifiAwake(send=self.send, clock=lambda: self.now, note=self.notes.append, background=False)

  def send(self, command):
    self.sent.append(command)
    return self.answer

  def test_a_grant_turns_power_save_off_until_it_ends(self):
    open_ = [True]
    self.awake.hold(lambda: open_[0])
    self.assertEqual(self.sent, ["SET ps 0"])
    self.assertTrue(self.awake.check())
    self.assertEqual(self.sent, ["SET ps 0"])  # said once, not every check
    open_[0] = False
    self.assertFalse(self.awake.check())
    self.assertEqual(self.sent, ["SET ps 0", "SET ps 1"])
    self.awake.check()
    self.assertEqual(self.sent, ["SET ps 0", "SET ps 1"])
    self.assertEqual(self.notes, ["Wi-Fi power save off for the camera", "Wi-Fi power save back on"])

  def test_off_is_said_again_while_held(self):
    # joining a network (the phone's hotspot) puts NetworkManager's power save back on
    self.awake.hold(lambda: True)
    self.now += REASSERT_SECONDS
    self.awake.check()
    self.assertEqual(self.sent, ["SET ps 0", "SET ps 0"])
    self.assertEqual(self.notes, ["Wi-Fi power save off for the camera"])

  def test_power_save_stays_off_until_the_last_grant_ends(self):
    first, second = [True], [True]
    self.awake.hold(lambda: first[0])
    self.awake.hold(lambda: second[0])
    first[0] = False
    self.assertTrue(self.awake.check())
    self.assertNotIn("SET ps 1", self.sent)
    second[0] = False
    self.assertFalse(self.awake.check())
    self.assertEqual(self.sent[-1], "SET ps 1")

  def test_a_refusal_puts_nothing_back_on_and_is_tried_again(self):
    self.answer = False
    open_ = [True]
    self.awake.hold(lambda: open_[0])
    self.now += REASSERT_SECONDS
    self.awake.check()
    self.assertEqual(self.sent, ["SET ps 0", "SET ps 0"])
    open_[0] = False
    self.awake.check()
    self.assertNotIn("SET ps 1", self.sent)  # it never went off
    self.assertEqual(self.notes, [])

  def test_on_its_own_power_save_goes_back_on_when_the_grant_ends_and_the_check_stops(self):
    awake = WifiAwake(send=self.send, note=self.notes.append)
    open_ = [True]
    with patch.object(wifi_awake, "CHECK_SECONDS", .01):
      awake.hold(lambda: open_[0])
      thread = awake._thread
      assert thread is not None
      open_[0] = False
      thread.join(timeout=2)
    self.assertFalse(thread.is_alive())
    self.assertEqual(self.sent, ["SET ps 0", "SET ps 1"])
    self.assertIsNone(awake._thread)

  def test_a_holder_that_fails_is_done(self):
    def broken():
      raise RuntimeError("gone")
    self.awake.hold(broken)
    self.assertFalse(self.awake.check())


class TestWpaCommand(unittest.TestCase):
  def test_ok_skips_unsolicited_events_and_anything_else_is_false(self):
    with tempfile.TemporaryDirectory() as folder:
      path = os.path.join(folder, "wlan0")
      server = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
      server.bind(path)

      def answer(*replies):
        data, peer = server.recvfrom(4096)
        self.assertEqual(data, b"SET ps 0")
        for reply in replies:
          server.sendto(reply, peer)

      try:
        for replies, expected in (((b"<3>CTRL-EVENT-SCAN-STARTED", b"OK\n"), True), ((b"FAIL\n",), False)):
          thread = Thread(target=answer, args=replies)
          thread.start()
          self.assertEqual(wpa_command("SET ps 0", path=path), expected)
          thread.join()
      finally:
        server.close()

  def test_no_socket_is_false(self):
    self.assertFalse(wpa_command("SET ps 0", path="/nonexistent/wlan0", timeout=.1))


if __name__ == "__main__":
  unittest.main()
