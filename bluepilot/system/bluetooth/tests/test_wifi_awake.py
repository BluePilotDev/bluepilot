import os
from pathlib import Path
import socket
import tempfile
import unittest
from threading import Thread
from unittest.mock import patch

from bluepilot.system.bluetooth import wifi_awake
from bluepilot.system.bluetooth.wifi_awake import REASSERT_SECONDS, CameraHolds, WifiPower, poll_wifi_power, wpa_command


class TestWifiAwake(unittest.TestCase):
  def setUp(self):
    self.now = 100.
    self.sent = []
    self.notes = []
    self.answer = True
    self.power = WifiPower(send=self.send, clock=lambda: self.now, note=self.notes.append)
    self.awake = CameraHolds(lambda held: self.power.update(False, held), background=False)

  def test_reassociation_policy_and_readback_are_independent(self):
    from bluepilot.system.bluetooth import diagnostics
    with (patch.object(diagnostics.setup, "read", return_value="0"), patch.object(wifi_awake, "companion_paired", return_value=True),
          patch.object(wifi_awake, "bp_view_streaming", return_value=False),
          patch("bluepilot.system.bluetooth.wifi_readback.power_save", side_effect=[True, False, None])):
      self.power.update(True, False)
      self.now += 301
      self.assertEqual(diagnostics.wifi_power_report(), {"phase": "driving", "policy": "pairedDrive", "powerSave": True, "pairedEnabled": True})
      self.power.update(True, False)
      self.assertEqual(self.sent, ["SET ps 0", "SET ps 0"])
      self.assertFalse(diagnostics.wifi_power_report()["powerSave"])
      self.assertIsNone(diagnostics.wifi_power_report()["powerSave"])

  def send(self, command):
    self.sent.append(command)
    return self.answer

  def test_drive_without_companion_and_camera_handoff_in_both_directions(self):
    self.power.update(False, False)
    self.assertEqual(self.sent, [])
    self.power.update(True, False)
    self.power.update(True, True)
    self.power.update(True, False)
    self.assertEqual(self.sent, ["SET ps 0"])
    self.now += REASSERT_SECONDS
    self.power.update(True, False)
    self.power.update(False, True)
    self.assertEqual(self.sent, ["SET ps 0", "SET ps 0"])
    self.power.update(False, False)
    self.assertEqual(self.sent[-1], "SET ps 1")

  def test_missing_socket_and_failed_restore_retry_before_the_next_reassert(self):
    self.answer = False
    self.power.update(True, False)
    self.answer = True
    self.power.update(True, False)
    self.answer = False
    self.power.update(False, False)
    self.answer = True
    self.power.update(False, False)
    self.power.update(False, False)
    self.assertEqual(self.sent, ["SET ps 0", "SET ps 0", "SET ps 1", "SET ps 1"])

  def test_hardware_poll_uses_manager_phase_with_a_paired_phone(self):
    self.enterContext(patch.object(wifi_awake.route_power, "active", return_value=False))
    with tempfile.TemporaryDirectory() as directory, patch.object(wifi_awake, "OFFROAD", Path(directory) / "IsOffroad"), \
         patch.object(wifi_awake, "CAMERA_HOLD", directory + "/hold"):
      phase = wifi_awake.OFFROAD
      phase.write_text("0")
      poll_wifi_power(self.power, paired=lambda: True)
      phase.unlink()
      poll_wifi_power(self.power, paired=lambda: True)
      phase.write_bytes(b"\xff")
      poll_wifi_power(self.power, paired=lambda: True)
      beat = wifi_awake.StreamingBeat(wifi_awake.CAMERA_HOLD)
      beat.beat()
      phase.write_text("1")
      poll_wifi_power(self.power, paired=lambda: True)
      self.assertEqual(self.sent, ["SET ps 0"])
      beat.end()
      poll_wifi_power(self.power, paired=lambda: True)
      self.assertEqual(self.sent, ["SET ps 0", "SET ps 1"])

  def test_a_drive_without_a_paired_phone_leaves_power_save_alone(self):
    with tempfile.TemporaryDirectory() as directory, patch.object(wifi_awake, "OFFROAD", Path(directory) / "IsOffroad"), \
         patch.object(wifi_awake, "CAMERA_HOLD", directory + "/hold"):
      wifi_awake.OFFROAD.write_text("0")
      poll_wifi_power(self.power, paired=lambda: False)
      self.assertEqual(self.sent, [])
      poll_wifi_power(self.power, paired=lambda: True)  # a phone pairs, or Companion Bluetooth comes on, mid-drive
      self.assertEqual(self.sent, ["SET ps 0"])
      poll_wifi_power(self.power, paired=lambda: False)  # and the last phone is forgotten: power save goes back on
      self.assertEqual(self.sent, ["SET ps 0", "SET ps 1"])

  def test_companion_paired_needs_bluetooth_on_and_a_phone(self):
    from bluepilot.system.bluetooth import bond, setup
    for enabled, phone, expected in ((False, False, False), (False, True, False), (True, False, False), (True, True, True)):
      with self.subTest(enabled=enabled, phone=phone), patch.object(setup, "enabled", return_value=enabled), \
           patch.object(bond, "paired", return_value=phone):
        self.assertEqual(wifi_awake.companion_paired(), expected)
    with patch.object(setup, "enabled", side_effect=OSError), patch.object(bond, "paired", return_value=True):
      self.assertFalse(wifi_awake.companion_paired())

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
    self.assertEqual(self.notes, ["Could not disable Wi-Fi power save, retrying"])

  def test_on_its_own_power_save_goes_back_on_when_the_grant_ends_and_the_check_stops(self):
    awake = CameraHolds(lambda held: self.power.update(False, held))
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
