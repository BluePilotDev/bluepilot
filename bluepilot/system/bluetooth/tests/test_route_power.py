import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

from bluepilot.backend import companion_download as download
from bluepilot.system.bluetooth import device_actions, diagnostics, route_power, wifi_awake
from bluepilot.system.hardware import companion_power


class TestRoutePower(unittest.TestCase):
  def setUp(self):
    directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.marker = directory / "routes"
    self.enterContext(patch.object(route_power, "_beat", route_power.StreamingBeat(str(self.marker))))
    self.now = 100.
    self.enterContext(patch("bluepilot.system.bluetooth.bpview_streaming.time.monotonic", side_effect=lambda: self.now))
    self.params = Mock()
    self.values = {"IsOffroad": True}
    self.params.get_bool.side_effect = lambda key: self.values.get(key, False)

  def test_grace_covers_multiple_chunks_and_expires_without_cleanup(self):
    active = route_power.active
    self.enterContext(patch.object(route_power, "active", side_effect=lambda: active(root_uid=os.getuid())))
    self.assertFalse(companion_power.held(self.params))
    route_power.note()
    self.assertTrue(companion_power.held(self.params))
    self.assertFalse(active(root_uid=os.getuid() + 1))
    self.now += 8
    route_power.note()
    self.now += route_power.IDLE_SECONDS - .1
    self.assertTrue(companion_power.held(self.params))
    self.values["IsOffroad"] = False
    self.assertFalse(companion_power.held(self.params))
    self.values["IsOffroad"] = True
    self.now += .1
    self.assertFalse(companion_power.held(self.params))
    self.assertTrue(self.marker.exists())
    self.params.put_bool.assert_not_called()
    self.params.remove.assert_not_called()

  def test_independent_manual_override_and_action_availability(self):
    with patch.object(route_power, "active", return_value=True), patch.object(device_actions, "parked", return_value=True), \
         patch.object(device_actions, "_unit_loaded", return_value=False), patch.object(device_actions, "crash_files", return_value=[]):
      self.assertTrue(companion_power.held(self.params))
      self.assertFalse(companion_power.manual_hold(self.params))
      actions = device_actions.availability(self.params)
      self.assertIsNone(actions["power_save_off"])
      self.assertIsNotNone(actions["power_save_on"])
      self.values[companion_power.FULL_POWER] = True
    self.assertTrue(companion_power.held(self.params))
    self.assertTrue(companion_power.manual_hold(self.params))

  def test_invalid_future_and_linked_markers_do_not_request_power(self):
    for value in ("", "broken", "nan", "101"):
      self.marker.write_text(value)
      self.assertFalse(route_power.active(root_uid=os.getuid()))
    target = self.marker.with_name("other")
    target.write_text("100")
    self.marker.unlink()
    self.marker.symlink_to(target)
    self.assertFalse(route_power.active(root_uid=os.getuid()))
    route_power.note()
    self.assertFalse(self.marker.is_symlink())
    self.assertEqual(target.read_text(), "100")

  def test_wifi_respects_the_previous_setting_camera_and_drive(self):
    phase = self.marker.with_name("phase")
    self.enterContext(patch.object(wifi_awake, "OFFROAD", phase))
    self.enterContext(patch.object(wifi_awake, "CAMERA_HOLD", str(self.marker.with_name("camera"))))
    routes = self.enterContext(patch.object(route_power, "active"))
    for initial in (True, False, None):
      with self.subTest(initial=initial), patch.object(wifi_awake.wifi_readback, "power_save", return_value=initial):
        sent = []
        power = wifi_awake.WifiPower(send=lambda value, log=sent: not log.append(value), clock=lambda: self.now)
        phase.write_text("1")
        routes.return_value = True
        wifi_awake.poll_wifi_power(power)
        with patch.object(wifi_awake, "companion_paired", return_value=True):
          self.assertEqual(diagnostics.wifi_power_report()["policy"], "routes")
        self.now += wifi_awake.REASSERT_SECONDS
        wifi_awake.poll_wifi_power(power)
        camera = wifi_awake.StreamingBeat(wifi_awake.CAMERA_HOLD)
        camera.beat()
        routes.return_value = False
        wifi_awake.poll_wifi_power(power)
        camera.end()
        phase.write_text("0")
        wifi_awake.poll_wifi_power(power, paired=lambda: True)
        self.assertEqual(sent, ["SET ps 0", "SET ps 0"])
        routes.return_value = True  # a parked timestamp alone never holds an unpaired drive
        wifi_awake.poll_wifi_power(power, paired=lambda: False)
        self.assertEqual(sent[2:], [] if initial is False else ["SET ps 1"])

  def test_only_redeemed_media_wakes_and_long_encodes_keep_the_hold(self):
    handler = Mock(headers={})
    with patch.object(download, "redeem_clip", side_effect=PermissionError):
      download.send_companion_download(handler)
    self.assertFalse(self.marker.exists())
    with (patch.object(download, "redeem_clip", return_value=(None, None, None, None)),
          patch.object(download, "encrypted_clip", return_value=b"media"), patch.object(download.pairing, "parked", return_value=True)):
      download.send_companion_download(handler)
    handler.wfile.write.assert_called_once_with(b"media")
    self.assertTrue(route_power.active(root_uid=os.getuid()))

    def wait(timeout):
      if self.now == 100.:
        self.now += route_power.IDLE_SECONDS + 1
        raise subprocess.TimeoutExpired("encoder", timeout)
      return 0

    with patch.object(download.subprocess, "Popen") as process:
      process.return_value.__enter__.return_value.wait.side_effect = wait
      download.transcode_parked(["encoder"], can_continue=lambda: True, timeout=30)
    self.assertTrue(route_power.active(root_uid=os.getuid()))
