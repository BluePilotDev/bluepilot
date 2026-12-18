import asyncio
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth import companion_gatt as gatt


class TestProfileChange(unittest.IsolatedAsyncioTestCase):
  async def test_ignition_switches_profiles_without_registration_backoff_or_parked_pairing_onroad(self):
    stopped = asyncio.Event()
    phases = []
    phones = (object(),)
    driving = False

    async def publish(identity, _stopped, onroad):
      nonlocal driving
      self.assertIs(identity, phones)
      phases.append(onroad)
      driving = not driving
      if len(phases) == 3:
        stopped.set()

    with (patch.object(gatt, "publish", publish),
          patch.object(gatt.pairing, "drive_phase", side_effect=lambda: driving),
          patch.object(gatt.pairing, "pairing_lock"),
          patch.object(gatt.pairing, "active_grant", return_value=None) as grant,
          patch.object(gatt.bond, "publish_service"),
          patch.object(gatt.bond, "phones", return_value=phones),
          patch.object(gatt.PREVIEWS, "clear") as clear):
      await asyncio.wait_for(gatt.serve(stopped), .5)
    self.assertEqual(phases, [False, True, False])
    self.assertEqual(grant.call_count, 2)
    clear.assert_called_once()

  async def test_drive_start_hotspot_join_follows_the_phase_and_outlives_a_failure(self):
    stopped = asyncio.Event()
    phases = []

    class Drive:
      def update(self, onroad):
        phases.append(onroad)
        if len(phases) == 1:
          raise OSError("NetworkManager unavailable")
        stopped.set()

    with (patch.object(gatt.pairing, "drive_phase", return_value=True),
          patch.object(gatt.logger, "exception") as logged,
          patch.object(gatt, "DRIVE_JOIN_POLL_SECONDS", .01)):
      await asyncio.wait_for(gatt.join_phone_hotspot_on_drive(stopped, Drive()), 1)
    self.assertEqual(phases, [True, True])
    logged.assert_called_once()

  async def test_missing_phase_never_opens_parked_access_or_stops_the_service(self):
    stopped = asyncio.Event()

    async def publish(_phones, _stopped, onroad):
      self.assertTrue(onroad)
      stopped.set()

    with (patch.object(gatt, "publish", publish),
          patch.object(gatt.pairing, "drive_phase", side_effect=[None, True]),
          patch.object(gatt.setup, "enabled", return_value=True),
          patch.object(gatt.pairing, "active_grant") as grant,
          patch.object(gatt.bond, "phones", return_value=(object(),)),
          patch.object(gatt.PREVIEWS, "clear")):
      await asyncio.wait_for(gatt.serve(stopped), 1)
    self.assertTrue(stopped.is_set())
    grant.assert_not_called()

  async def test_registration_failure_backs_off_and_shutdown_interrupts_the_wait(self):
    stopped = asyncio.Event()
    attempted = asyncio.Event()

    async def fail(*_args):
      attempted.set()
      raise OSError("adapter unavailable")

    with (patch.object(gatt, "publish", fail),
          patch.object(gatt.pairing, "drive_phase", return_value=True),
          patch.object(gatt.bond, "phones", return_value=(object(),)),
          patch.object(gatt.PREVIEWS, "clear"),
          patch.object(gatt.logger, "warning") as warning):
      task = asyncio.create_task(gatt.serve(stopped))
      await asyncio.wait_for(attempted.wait(), .5)
      stopped.set()
      await asyncio.wait_for(task, .5)
    warning.assert_called_once()


class TestSettingsWarmUp(unittest.TestCase):
  def test_the_catalog_is_built_once_at_start_for_this_comma(self):
    with (patch.object(gatt.setup, "read", return_value="tizi\x00"),
          patch("bluepilot.backend.companion_settings.build") as build):
      gatt.warm_settings()
    build.assert_called_once()
    self.assertEqual(build.call_args.args[1], "tizi")

  def test_a_failed_warm_up_is_logged_and_the_service_goes_on(self):
    with (patch.object(gatt.setup, "read", return_value="tizi"),
          patch("bluepilot.backend.companion_settings.build", side_effect=RuntimeError("params")),
          patch.object(gatt.logger, "exception") as logged):
      gatt.warm_settings()
    logged.assert_called_once()


class TestMeteredWifiTask(unittest.IsolatedAsyncioTestCase):
  async def test_it_feeds_the_drive_phase_the_stream_and_the_setting_and_outlives_a_failure(self):
    stopped = asyncio.Event()
    seen = []

    class Metering:
      def update(self, onroad, streaming, enabled):
        seen.append((onroad, streaming, enabled))
        if len(seen) == 1:
          raise OSError("NetworkManager refused GetSettings")
        stopped.set()

    with (patch.object(gatt.pairing, "drive_phase", return_value=True), patch.object(gatt, "METERED_POLL_SECONDS", 0),
          patch.object(gatt.logger, "exception") as logged):
      await asyncio.wait_for(gatt.meter_wifi_for_bp_view(stopped, Metering(), enabled=lambda: True, streaming=lambda: True), 1)
    self.assertEqual(seen, [(True, True, True), (True, True, True)])
    logged.assert_called_once()
