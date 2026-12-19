import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import call, patch

from bluepilot.system.bluetooth import setup


class TestBluetoothSetup(unittest.TestCase):
  def test_operational_status_never_grants_live_or_camera_permission(self):
    for state, label in [("Off", "Bluetooth off"), ("Starting Bluetooth", "Starting"),
                         ("Waiting for Companion", "Unavailable"), ("No radio", "Unavailable")]:
      self.assertEqual(setup.preview_status(state, True, True), (label, label))
    self.assertEqual(setup.preview_status("Bluetooth is on", True, False), ("Allowed", "Off"))
    self.assertEqual(setup.preview_status("Bluetooth is on", False, True), ("Off", "Needs live view"))


  def test_radio_can_cross_ignition_only_with_an_enabled_saved_pairing(self):
    with (tempfile.TemporaryDirectory() as directory,
          patch.object(setup, "enabled", return_value=True) as enabled,
          patch.object(setup, "available", return_value=True),
          patch.object(setup, "LIVE_PREVIEW", Path(directory) / "live-preview") as preview,
          patch.object(setup, "CAMERA_PREVIEW", Path(directory) / "camera-preview") as camera,
          patch("bluepilot.system.bluetooth.bond.BOND_FILE", Path(directory) / "bond.json") as saved):
      self.assertTrue(setup.should_run(False, None, None))
      self.assertFalse(setup.should_run(True, None, None))
      saved.touch()
      camera.write_text("1")
      self.assertTrue(setup.should_run(True, None, None))
      self.assertFalse(setup.live_preview_enabled())
      self.assertFalse(setup.camera_preview_enabled())
      preview.write_text("1")
      self.assertTrue(setup.should_run(True, None, None))
      self.assertTrue(setup.camera_preview_enabled())
      enabled.return_value = False
      self.assertFalse(setup.should_run(True, None, None))

  def test_network_hold_expires_when_companion_stops_refreshing_it(self):
    with (tempfile.TemporaryDirectory() as directory, patch.object(setup, "NETWORK_HOLD", Path(directory) / "hold"),
          patch.object(setup, "_hold_until", 0)):
      self.assertFalse(setup.network_held())
      setup.hold_network()
      self.assertTrue(setup.network_held())
      # time.monotonic is patched for the whole process: a thread another test left running that calls hold_network
      # would read the expired time, write it as a fresh hold and keep the network held. Only this thread jumps ahead.
      main_thread, real_monotonic = threading.get_ident(), time.monotonic
      expired = float(setup.NETWORK_HOLD.read_text()) + setup.NETWORK_HOLD_SECONDS
      with patch.object(setup.time, "monotonic", side_effect=lambda: expired if threading.get_ident() == main_thread else real_monotonic()):
        self.assertFalse(setup.network_held())

  def test_live_view_switches_change_only_while_parked_and_off_clears_the_camera(self):
    with (tempfile.TemporaryDirectory() as directory,
          patch.object(setup, "LIVE_PREVIEW", Path(directory) / "live-preview"),
          patch.object(setup, "CAMERA_PREVIEW", Path(directory) / "camera-preview"),
          patch.object(setup, "put", side_effect=lambda path, value: path.write_text(value))):
      setup.set_live_preview(True, parked=False)
      self.assertFalse(setup.live_preview_enabled())
      setup.set_camera_preview(True, parked=True)
      self.assertFalse(setup.camera_preview_enabled())
      setup.set_live_preview(True, parked=True)
      setup.set_camera_preview(True, parked=True)
      self.assertTrue(setup.live_preview_enabled())
      self.assertTrue(setup.camera_preview_enabled())
      setup.set_live_preview(False, parked=False)
      self.assertTrue(setup.live_preview_enabled())
      setup.set_live_preview(False, parked=True)
      self.assertFalse(setup.live_preview_enabled())
      self.assertFalse(setup.CAMERA_PREVIEW.exists())

  def test_available_needs_a_supported_comma_and_agnos_bluetooth(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      with patch.multiple(setup, MODEL=root / "model", ATTACH_SERVICE=root / "btattach.service"):
        self.assertFalse(setup.available())
        setup.MODEL.write_bytes(b"comma tizi\0")
        self.assertFalse(setup.available())
        setup.ATTACH_SERVICE.touch()
        self.assertTrue(setup.available())
        setup.MODEL.write_bytes(b"comma mici\0")
        self.assertTrue(setup.available())
        setup.MODEL.write_bytes(b"comma tici\0")
        self.assertFalse(setup.available())

  def test_app_qr_only_accepts_the_app_store(self):
    self.assertEqual(setup.app_url("https://apps.apple.com/us/app/bluepilot/id1"), "https://apps.apple.com/us/app/bluepilot/id1")
    self.assertEqual(setup.app_url("https://apps.apple.com.example.org/id1"), "")
    self.assertEqual(setup.app_url(""), "")

  def test_toggle_requires_offroad_and_runs_nothing(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      with (
        patch.multiple(setup, STATE=root, ENABLED=root / "enabled", ERROR=root / "error"),
        patch.object(setup, "available", return_value=True) as available,
        patch.object(setup.subprocess, "run") as run,
      ):
        setup.ERROR.write_text("Bluetooth radio did not come up")
        setup.request(True, parked=False)
        self.assertFalse(setup.enabled())
        setup.request(True, parked=True)
        self.assertTrue(setup.enabled())
        self.assertFalse(setup.ERROR.exists())
        setup.request(False, parked=True)
        self.assertFalse(setup.enabled())
        available.return_value = False
        setup.request(True, parked=True)
        self.assertFalse(setup.enabled())
        run.assert_not_called()

  def test_status(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      with (
        patch.multiple(setup, ENABLED=root / "enabled", ERROR=root / "error", ADAPTER=root / "hci0"),
        patch.object(setup, "available", return_value=False) as available,
      ):
        self.assertEqual(setup.status(), "Bluetooth needs sunnypilot AGNOS")
        available.return_value = True
        self.assertEqual(setup.status(), "Off")
        setup.ENABLED.touch()
        self.assertEqual(setup.status(), "Starting Bluetooth")
        setup.ADAPTER.touch()
        with patch.object(setup, "RADIO_BEAT", setup.ADAPTER.with_name("beat")):
          self.assertEqual(setup.status(), "Waiting for Companion")
          setup.radio_beat()
          self.assertEqual(setup.status(), "Bluetooth is on")
          setup.RADIO_BEAT.write_text(str(time.monotonic() - 11))
          self.assertEqual(setup.status(), "Waiting for Companion")
        setup.ERROR.write_text("Bluetooth radio stopped")
        self.assertEqual(setup.status(), "Bluetooth radio stopped")

  def test_status_with_the_car_on_says_why_bluetooth_is_off(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      params = root / "params"
      params.mkdir()
      offroad = params / "IsOffroad"
      with (
        patch.multiple(setup, STATE=root, ENABLED=root / "enabled", ERROR=root / "error", ADAPTER=root / "hci0",
                       LIVE_PREVIEW=root / "live-preview"),
        patch.object(setup, "available", return_value=True),
        patch("bluepilot.system.bluetooth.pairing.PARAMS", params),
        patch("bluepilot.system.bluetooth.bond.BOND_FILE", root / "bond.json"),
      ):
        setup.ENABLED.touch()
        offroad.write_text("0")
        self.assertEqual(setup.status(), "Off while the car is on. Pair a phone with the car off.")
        (root / "bond.json").write_text("{}")
        self.assertEqual(setup.status(), "Starting Bluetooth")
        setup.LIVE_PREVIEW.write_text("1")
        self.assertEqual(setup.status(), "Starting Bluetooth")  # the radio runs for the phone; hci0 is coming up
        (root / "bond.json").unlink()
        self.assertEqual(setup.status(), "Off while the car is on. Pair a phone with the car off.")
        offroad.write_text("1")
        self.assertEqual(setup.status(), "Starting Bluetooth")

  def test_radio_starts_attach_before_bluez_and_stops_in_reverse(self):
    with patch.object(setup.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)) as run:
      self.assertEqual(setup.radio("start"), 0)
      setup.radio("stop")
    self.assertEqual(run.call_args_list, [
      call(["sudo", "-n", "systemctl", "start", "btattach.service", "bluetooth.service"], check=False),
      call(["sudo", "-n", "systemctl", "stop", "bluetooth.service", "btattach.service"], check=False),
    ])

  def test_main_starts_the_radio_and_the_companion_bound_to_bluetoothd(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      for name in setup.RETIRED:
        (root / name).touch()
      (root / "error").write_text("Could not start Bluetooth service")
      adapter = root / "hci0"
      phases = iter([True, True, True, False])
      with (
        patch.multiple(setup, STATE=root, ENABLED=root / "enabled", ERROR=root / "error", ADAPTER=adapter),
        patch.object(setup, "available", return_value=True),
        patch.object(setup, "pairing_available", return_value=True),
        patch("bluepilot.system.bluetooth.pairing.parked", side_effect=lambda: next(phases)),
        patch.object(setup, "radio", side_effect=lambda action: adapter.touch() or 0) as radio,
        patch.object(setup, "companion_running", return_value=False),
        patch.object(setup.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)) as run,
        patch("time.sleep"),
      ):
        setup.main()
      self.assertEqual(radio.call_args_list, [call("start"), call("stop")])
      self.assertFalse((root / "error").exists())
      self.assertFalse(any((root / name).exists() for name in setup.RETIRED))
      run.assert_called_once()
      command = run.call_args.args[0]
      self.assertIn("--property=BindsTo=bluetooth.service", command)
      self.assertIn("--setenv=PYTHONDONTWRITEBYTECODE=1", command)

  def test_main_keeps_running_while_the_radio_retries_and_starts_it_again(self):
    # The comma at boot: btattach.sh power-cycled the controller to retry, and hci0 went away for a moment
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      adapter = root / "hci0"
      ticks = iter(range(100))
      present = {*range(3), *range(70, 73)}
      # time.sleep is patched for the whole process: a thread another test left running sleeps for real instead of
      # taking main's ticks
      main_thread, real_sleep = threading.get_ident(), time.sleep

      def tick(seconds):
        if threading.get_ident() != main_thread:
          real_sleep(seconds)
          return
        if next(ticks) + 1 in present:
          adapter.touch()
        else:
          adapter.unlink(missing_ok=True)

      adapter.touch()
      phases = iter([True] * 72 + [False])
      with (
        patch.multiple(setup, STATE=root, ENABLED=root / "enabled", ERROR=root / "error", ADAPTER=adapter),
        patch.object(setup, "available", return_value=True),
        patch.object(setup, "pairing_available", return_value=False),
        patch("bluepilot.system.bluetooth.pairing.parked", side_effect=lambda: next(phases)),
        patch.object(setup, "radio", return_value=0) as radio,
        patch.object(setup, "fail", wraps=setup.fail) as failed,
        patch("time.sleep", side_effect=tick),
      ):
        setup.main()
      # missing from tick 3: started again at once and after RADIO_RETRY seconds, then stopped on the way out
      self.assertEqual(radio.call_args_list, [call("start"), call("start"), call("start"), call("stop")])
      failed.assert_any_call("Bluetooth radio did not come up")
      self.assertFalse((root / "error").exists())

  def test_main_starts_the_companion_again_when_it_exits(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      adapter = root / "hci0"
      adapter.touch()
      clock = iter(range(0, 1000, 5))
      phases = iter([True] * 6 + [False])
      with (
        patch.multiple(setup, STATE=root, ENABLED=root / "enabled", ERROR=root / "error", ADAPTER=adapter),
        patch.object(setup, "available", return_value=True),
        patch.object(setup, "pairing_available", return_value=True),
        patch("bluepilot.system.bluetooth.pairing.parked", side_effect=lambda: next(phases)),
        patch.object(setup, "radio", return_value=0),
        # running at the first check, gone at the second, running again after the restart
        patch.object(setup, "companion_running", side_effect=[True, False, True]),
        patch.object(setup, "start_companion") as start,
        patch("time.monotonic", side_effect=lambda: next(clock)),
        patch("time.sleep"),
      ):
        setup.main()
      start.assert_called_once()
