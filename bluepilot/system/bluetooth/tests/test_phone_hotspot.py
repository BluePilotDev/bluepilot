from pathlib import Path
import stat
import tempfile
from threading import Lock
import time
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth import link_log, phone_hotspot


class FakeManager:
  """NetworkManager in memory: saved connections, what the radio can see, and what wlan0 is on."""

  def __init__(self):
    self.saved = {}  # path -> (id, ssid, settings)
    self.visible_ssids = set()
    self.active = None
    self.activate_joins = True
    self.calls = []
    self._next = 1

  def __call__(self):
    return self

  def __enter__(self):
    return self

  def __exit__(self, *_):
    pass

  def add(self, identifier, ssid, settings=None):
    path = f"/Settings/{self._next}"
    self._next += 1
    self.saved[path] = (identifier, ssid, settings)
    return path

  def connections(self):
    return [(path, identifier, ssid) for path, (identifier, ssid, _) in self.saved.items()]

  def call(self, path, interface, method, signature=None, body: tuple = ()):
    self.calls.append(method)
    if method == "Delete":
      del self.saved[path]
    elif method == "AddConnection":
      settings = body[0]
      return (self.add(settings["connection"]["id"][1], bytes(settings["802-11-wireless"]["ssid"][1]).decode(), settings),)
    elif method == "ActivateConnection":
      if self.activate_joins:
        self.active = self.saved[body[0]][0]
    return ()

  def device(self):
    return "/Devices/wlan0"

  def active_id(self, device):
    return self.active

  def active_connection(self, device):
    return next((path for path, (identifier, _, _) in self.saved.items() if identifier == self.active), None)

  def visible(self, device, ssid):
    return ssid in self.visible_ssids


class TestPhoneHotspot(unittest.TestCase):
  def setUp(self):
    state = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(phone_hotspot, "STATE_FILE", state / "phone-hotspot"))
    self.log = state / "companion-link.log"
    self.enterContext(patch.object(link_log, "PATH", self.log))
    self.manager = FakeManager()

  def test_parked_picker_reports_only_recent_personal_network_names_in_signal_order(self):
    points = [(b"Tablet", 42), (b"Phone", 24), (b"Phone", 89), (b"", 95), (b"\xff", 80), (b"\n", 12),
              (b"x" * 33, 93), (b"Old", 80), (b"Unknown", 88), (b"Open", 99), (b"Enterprise", 62)]

    def read(path, interface, method, signature=None, body=()):
      if method == "GetAllAccessPoints":
        return (list(range(len(points) + 1)),)
      self.assertEqual((interface, method, body), ("org.freedesktop.DBus.Properties", "GetAll", (f"{phone_hotspot.NM}.AccessPoint",)))
      if path == len(points):
        raise OSError("Access point disappeared")
      name, strength = points[path]
      flags = {b"Open": 0, b"Enterprise": 512}.get(name, 256)
      seen = {b"Old": 39, b"Unknown": -1}.get(name, 99)
      return ({"Ssid": ("ay", name), "Strength": ("y", strength), "LastSeen": ("i", seen), "RsnFlags": ("u", flags)},)

    self.manager.add("Saved", "Current")
    with (patch.object(phone_hotspot.time, "clock_gettime", return_value=100),
          patch.object(self.manager, "call", side_effect=read)):
      self.assertEqual(phone_hotspot.nearby(self.manager), {"names": ["Phone", "Tablet"]})
    self.assertFalse(phone_hotspot.STATE_FILE.exists())
    self.assertFalse(self.log.exists())

  def test_parked_scan_never_activates_or_modifies_a_network(self):
    self.assertEqual(phone_hotspot.request_scan(self.manager), {"requested": True})
    self.assertEqual(self.manager.calls, ["RequestScan"])
    with patch.object(self.manager, "call", side_effect=OSError("rate limited")):
      self.assertEqual(phone_hotspot.request_scan(self.manager), {"requested": False})

  def test_validate_takes_wpa_personal_passwords_only(self):
    phone_hotspot.validate("Truck phone", "eight888")
    phone_hotspot.validate("é" * 16, "a" * 63)
    phone_hotspot.validate("x", "0123456789abcdef" * 4)
    for ssid, password in (("", "eight888"), ("é" * 17, "eight888"), ("tab\there", "eight888"), ("ok", "short"),
                           ("ok", "z" * 64), ("ok", "pässword"), (None, "eight888"), ("ok", 12345678)):
      with self.assertRaises(ValueError, msg=(ssid, password)):
        phone_hotspot.validate(ssid, password)

  def test_save_replaces_earlier_and_duplicate_connections_and_keeps_only_the_name(self):
    self.manager.add(phone_hotspot.CONNECTION_ID, "Old phone")
    self.manager.add("sunnypilot connection Truck phone", "Truck phone")
    home = self.manager.add("sunnypilot connection Home", "Home")
    status = phone_hotspot.save("Truck phone", "correct horse", self.manager)
    self.assertEqual(status, {"configured": True, "ssid": "Truck phone", "connected": False})
    self.assertEqual(sorted(ssid for _, _, ssid in self.manager.connections()), ["Home", "Truck phone"])
    self.assertIn(home, self.manager.saved)
    _, _, settings = next(value for value in self.manager.saved.values() if value[0] == phone_hotspot.CONNECTION_ID)
    self.assertEqual(settings["connection"]["metered"], ("i", 1))
    self.assertEqual(settings["connection"]["autoconnect"], ("b", True))
    self.assertEqual(settings["802-11-wireless-security"]["psk"], ("s", "correct horse"))
    self.assertEqual(phone_hotspot.STATE_FILE.read_text(), "Truck phone")
    self.assertEqual(stat.S_IMODE(phone_hotspot.STATE_FILE.stat().st_mode), 0o600)
    self.assertNotIn("correct horse", self.log.read_text())
    self.assertNotIn("Truck phone", self.log.read_text())

  def test_rejected_save_preserves_all_profiles_and_previous_name(self):
    phone_hotspot.save("Old", "test-pass", self.manager)
    self.manager.add("Existing", "New")
    before = self.manager.saved.copy()
    original = self.manager.call

    def reject(path, interface, method, *args):
      if method == "AddConnection":
        raise OSError("Rejected")
      return original(path, interface, method, *args)

    with patch.object(self.manager, "call", side_effect=reject), self.assertRaises(OSError):
      phone_hotspot.save("New", "test-pass", self.manager)
    self.assertEqual(self.manager.saved, before)
    self.assertEqual(phone_hotspot.saved_name(), "Old")
    with patch.object(phone_hotspot, "_write_name", side_effect=OSError()), self.assertRaises(OSError):
      phone_hotspot.save("New", "test-pass", self.manager)
    self.assertEqual(self.manager.saved, before)
    self.assertEqual(phone_hotspot.saved_name(), "Old")

  def test_forget_deletes_only_the_saved_hotspot(self):
    phone_hotspot.save("Truck phone", "correct horse", self.manager)
    self.manager.add("sunnypilot connection Home", "Home")
    self.assertEqual(phone_hotspot.forget(self.manager), {"configured": False, "ssid": None, "connected": False})
    self.assertEqual([ssid for _, _, ssid in self.manager.connections()], ["Home"])
    self.assertFalse(phone_hotspot.configured())

  def test_status_reports_a_connection_removed_on_the_comma(self):
    phone_hotspot.save("Truck phone", "correct horse", self.manager)
    self.manager.active = phone_hotspot.CONNECTION_ID
    self.assertTrue(phone_hotspot.status(self.manager)["connected"])
    self.manager.saved.clear()
    self.assertEqual(phone_hotspot.status(self.manager), {"configured": False, "ssid": "Truck phone", "connected": False})

  def wait(self, joiner):
    deadline = time.monotonic() + 5
    while joiner._thread is not None and joiner._thread.is_alive() and time.monotonic() < deadline:
      time.sleep(.01)

  def test_join_reports_each_outcome_without_waiting_on_the_radio(self):
    lease = Lock()
    address = ["172.20.10.2"]
    joiner = phone_hotspot.Joiner(self.manager, lambda: address[0], lease)
    self.assertEqual(joiner.request()["code"], "no_phone_hotspot")
    phone_hotspot.save("Truck phone", "correct horse", self.manager)
    with patch.object(phone_hotspot, "SCAN_SECONDS", .2), patch.object(phone_hotspot.time, "sleep", lambda _: None):
      self.assertEqual(joiner.request(), {"state": "joining"})
      self.wait(joiner)
      self.assertEqual(joiner.request(), {"state": "not_found"})
      self.assertNotIn("ActivateConnection", self.manager.calls)
      self.assertIn("not in range", self.log.read_text())

      self.manager.visible_ssids.add("Truck phone")
      joiner._finished -= phone_hotspot.RETRY_SECONDS
      self.assertEqual(joiner.request(), {"state": "joining"})
      self.wait(joiner)
      self.assertEqual(joiner.request(), {"state": "connected", "address": "172.20.10.2"})
      self.assertIn("joined as 172.20.10.2", self.log.read_text())

      self.manager.active = None
      lease.acquire()
      self.assertEqual(joiner.request()["code"], "wifi_busy")
      lease.release()

  def test_missing_profile_and_lost_session_do_not_activate(self):
    phone_hotspot.save("Test", "test-pass", self.manager)
    joiner = phone_hotspot.Joiner(self.manager, lambda: None, Lock())
    self.manager.visible_ssids.add("Test")
    joiner.request(authorized=lambda: False)
    self.wait(joiner)
    self.assertNotIn("ActivateConnection", self.manager.calls)
    self.manager.saved.clear()
    joiner.request()
    self.wait(joiner)
    self.assertEqual(joiner.request()["code"], "no_phone_hotspot")
    self.assertTrue(joiner.missing())

  def test_join_that_never_activates_fails(self):
    phone_hotspot.save("Truck phone", "correct horse", self.manager)
    self.manager.visible_ssids.add("Truck phone")
    self.manager.activate_joins = False
    joiner = phone_hotspot.Joiner(self.manager, lambda: None, Lock())
    with patch.object(phone_hotspot, "time") as clock:
      clock.monotonic.return_value = 100.

      def advance(seconds):
        clock.monotonic.return_value += seconds

      clock.sleep.side_effect = advance
      joiner.request()
      self.wait(joiner)
      self.assertGreaterEqual(clock.monotonic() - 100., phone_hotspot.ACTIVATE_SECONDS)
      self.assertEqual(joiner.request(), {"state": "failed"})
      advance(phone_hotspot.RETRY_SECONDS - 1)
      self.assertEqual(joiner.request(), {"state": "failed"})
      advance(1)
      self.assertEqual(joiner.request(), {"state": "joining"})
      self.wait(joiner)

  def test_drive_preserves_router_until_it_disconnects(self):
    phone_hotspot.save("Test", "test-pass", self.manager)
    self.manager.visible_ssids.add("Test")
    self.manager.add("router", "Router")
    self.manager.active = "router"
    joiner = phone_hotspot.Joiner(self.manager, lambda: "172.20.10.3", Lock())
    joiner.request("drive")
    self.wait(joiner)
    self.assertNotIn("RequestScan", self.manager.calls)
    self.assertNotIn("ActivateConnection", self.manager.calls)
    self.assertEqual(self.manager.active, "router")

    self.manager.active = None
    joiner.request("drive")
    self.wait(joiner)
    self.assertEqual(self.manager.active, phone_hotspot.CONNECTION_ID)

  def test_drive_does_not_interrupt_a_router_associating_during_the_scan(self):
    phone_hotspot.save("Test", "test-pass", self.manager)
    router = self.manager.add("router", "Router")
    joiner = phone_hotspot.Joiner(self.manager, lambda: "172.20.10.3", Lock())
    # The router starts connecting but is not yet activated, so active_id is still None.
    with (patch.object(self.manager, "active_connection", side_effect=[None, router]),
          patch.object(self.manager, "visible", return_value=True)):
      joiner.request("drive")
      self.wait(joiner)
    self.assertEqual(self.manager.calls.count("RequestScan"), 1)
    self.assertNotIn("ActivateConnection", self.manager.calls)

  def test_requested_phone_hotspot_can_still_replace_a_router(self):
    phone_hotspot.save("Test", "test-pass", self.manager)
    self.manager.visible_ssids.add("Test")
    self.manager.add("router", "Router")
    self.manager.active = "router"
    joiner = phone_hotspot.Joiner(self.manager, lambda: "172.20.10.3", Lock())
    joiner.request("phone")
    self.wait(joiner)
    self.assertEqual(self.manager.active, phone_hotspot.CONNECTION_ID)

  def test_automatic_association_during_scan_is_not_restarted(self):
    phone_hotspot.save("Test", "test-pass", self.manager)
    joiner = phone_hotspot.Joiner(self.manager, lambda: "172.20.10.3", Lock())

    def autoconnect(device, ssid):
      self.manager.active = phone_hotspot.CONNECTION_ID
      return True

    with patch.object(self.manager, "visible", side_effect=autoconnect):
      joiner.request()
      self.wait(joiner)
    self.assertNotIn("ActivateConnection", self.manager.calls)
    self.assertEqual(joiner.request(), {"state": "connected", "address": "172.20.10.3"})


class FakeJoiner:
  def __init__(self, replies):
    self.replies = list(replies)
    self.requests = []
    self.resets = 0

  def request(self, reason="phone", authorized=None, quiet=False):
    self.requests.append((reason, quiet))
    return self.replies.pop(0) if len(self.replies) > 1 else self.replies[0]

  def reset(self):
    self.resets += 1


class TestDriveJoin(unittest.TestCase):
  def setUp(self):
    state = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(phone_hotspot, "STATE_FILE", state / "phone-hotspot"))
    self.log = state / "companion-link.log"
    self.enterContext(patch.object(link_log, "PATH", self.log))
    phone_hotspot._write_name("Truck phone")
    self.now = 100.
    self.enabled = True

  def drive(self, joiner):
    return phone_hotspot.DriveJoin(joiner, lambda: self.enabled, lambda: self.now)

  def test_tries_quietly_from_the_drive_start_through_the_window(self):
    joiner = FakeJoiner([{"state": "joining"}, {"state": "not_found"}, {"state": "connected", "address": "172.20.10.2"},
                         {"state": "joining"}, {"state": "connected", "address": "172.20.10.2"}])
    drive = self.drive(joiner)
    self.assertIsNone(drive.update(False))
    self.assertIsNone(drive.update(None))
    self.assertEqual(joiner.requests, [])
    self.assertEqual([drive.update(True) for _ in range(5)], ["joining", "not_found", "connected", "joining", "connected"])
    self.assertEqual(joiner.requests, [("drive", True)] * 5)  # a hotspot lost after the join is joined again
    self.now += phone_hotspot.DRIVE_JOIN_SECONDS
    self.assertIsNone(drive.update(True))
    self.assertEqual(len(joiner.requests), 5)
    self.assertEqual(self.log.read_text().count("trying for the first"), 1)
    self.assertNotIn("not joined", self.log.read_text())

  def test_gives_up_after_the_window_and_tries_again_next_drive(self):
    joiner = FakeJoiner([{"state": "not_found"}])
    drive = self.drive(joiner)
    drive.update(True)
    self.now += phone_hotspot.DRIVE_JOIN_SECONDS
    self.assertIsNone(drive.update(True))
    self.assertIsNone(drive.update(True))
    self.assertEqual(len(joiner.requests), 1)
    log = self.log.read_text()
    self.assertTrue("not joined in the drive's first minutes" in log, log)
    self.assertIsNone(drive.update(None))  # a gap in manager's phase is not a new drive
    self.assertIsNone(drive.update(True))
    self.assertEqual(len(joiner.requests), 1)
    drive.update(False)
    self.assertEqual(drive.update(True), "not_found")
    self.assertEqual(len(joiner.requests), 2)

  def test_needs_live_view_and_a_saved_hotspot(self):
    joiner = FakeJoiner([{"state": "joining"}])
    self.enabled = False
    drive = self.drive(joiner)
    self.assertIsNone(drive.update(True))
    self.enabled = True
    self.assertIsNone(drive.update(True))  # this drive started without live view
    drive.update(False)
    phone_hotspot.STATE_FILE.unlink()
    self.assertIsNone(drive.update(True))
    self.assertEqual(joiner.requests, [])
    self.assertFalse(self.log.exists() and "trying" in self.log.read_text())

  def test_stops_when_the_hotspot_profile_is_gone(self):
    joiner = FakeJoiner([{"code": "no_phone_hotspot", "error": "gone"}])
    drive = self.drive(joiner)
    self.assertEqual(drive.update(True), "no_phone_hotspot")
    self.assertIsNone(drive.update(True))
    self.assertEqual(len(joiner.requests), 1)

  def test_quiet_attempts_leave_unseen_hotspots_out_of_the_log(self):
    manager = FakeManager()
    phone_hotspot.save("Truck phone", "correct horse", manager)
    joiner = phone_hotspot.Joiner(manager, lambda: None, Lock())
    with patch.object(phone_hotspot, "SCAN_SECONDS", .2), patch.object(phone_hotspot.time, "sleep", lambda _: None):
      joiner.request("drive", quiet=True)
      thread = joiner._thread
      assert thread is not None
      thread.join(5)
    self.assertEqual(joiner.request("drive", quiet=True), {"state": "not_found"})
    self.assertNotIn("not in range", self.log.read_text())


class FakeTimer:
  def __init__(self, seconds, function, args=()):
    self.seconds, self.function, self.args = seconds, function, args
    self.cancelled = False
    self.daemon = False

  def start(self):
    TestTrial.timers.append(self)

  def cancel(self):
    self.cancelled = True

  def fire(self):
    if not self.cancelled:
      self.function(*self.args)


class TestTrial(unittest.TestCase):
  timers: list = []

  def setUp(self):
    state = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(phone_hotspot, "STATE_FILE", state / "phone-hotspot"))
    self.log = state / "companion-link.log"
    self.enterContext(patch.object(link_log, "PATH", self.log))
    TestTrial.timers = []
    self.manager = FakeManager()
    self.home = self.manager.add("Home", "Home")
    phone_hotspot.save("Truck phone", "correct horse", self.manager)
    self.manager.active = "Home"
    self.now = 100.
    self.joiner = FakeJoiner([{"state": "joining"}, {"state": "connected", "address": "172.20.10.2"}])
    self.parked = True
    self.trial = phone_hotspot.Trial(self.joiner, self.manager, lambda: self.now, FakeTimer, lambda: self.parked)

  def test_joins_then_goes_back_to_the_earlier_wifi(self):
    self.assertEqual(self.trial.step(), {"state": "joining"})
    self.manager.active = phone_hotspot.CONNECTION_ID
    self.assertEqual(self.trial.step(), {"state": "connected", "address": "172.20.10.2"})
    self.assertEqual(len(self.timers), 1)  # polling doesn't start another trial
    self.assertEqual([reason for reason, _ in self.joiner.requests], ["trial", "trial"])
    self.assertEqual(self.trial.end(), {"restored": True})
    self.assertEqual(self.manager.active, "Home")
    self.assertTrue(self.timers[0].cancelled)
    self.assertEqual(self.joiner.resets, 1)
    self.assertEqual(self.trial.end(), {"restored": False})
    log = self.log.read_text()
    self.assertTrue("back on the earlier Wi-Fi" in log, log)

  def test_ends_by_itself_after_the_app_stops_asking(self):
    self.trial.step()
    self.manager.active = phone_hotspot.CONNECTION_ID
    self.assertEqual(self.timers[0].seconds, phone_hotspot.TRIAL_SECONDS)
    self.now += 60
    self.trial.step()  # still the same trial, going back to the same Wi-Fi
    self.now += 30
    self.timers[0].fire()
    self.assertEqual(self.manager.active, phone_hotspot.CONNECTION_ID)
    self.assertEqual(self.timers[1].seconds, 60)
    self.now += 60
    self.timers[1].fire()
    self.assertEqual(self.manager.active, "Home")
    self.assertEqual(self.trial.end(), {"restored": False})

  def test_a_trial_that_outlasts_parking_leaves_the_hotspot(self):
    self.trial.step()
    self.manager.active = phone_hotspot.CONNECTION_ID
    self.parked = False
    self.now += phone_hotspot.TRIAL_SECONDS
    self.timers[0].fire()
    self.assertEqual(self.manager.active, phone_hotspot.CONNECTION_ID)
    log = self.log.read_text()
    self.assertTrue("Wi-Fi left as it is" in log, log)

  def test_an_earlier_trials_timer_cannot_end_the_next(self):
    self.trial.step()
    self.trial.end()
    self.trial.step()
    self.now += phone_hotspot.TRIAL_SECONDS
    self.timers[0].function(*self.timers[0].args)  # even run after its cancel
    self.assertIsNotNone(self.trial._until)
    self.timers[1].fire()
    self.assertIsNone(self.trial._until)

  def test_leaves_a_network_chosen_meanwhile_and_never_restores_the_hotspot(self):
    self.trial.step()
    self.manager.active = "Other"
    self.assertEqual(self.trial.end(), {"restored": False})
    self.assertEqual(self.manager.active, "Other")
    # started on the hotspot itself: nothing to go back to
    self.manager.active = phone_hotspot.CONNECTION_ID
    self.trial.step()
    self.assertEqual(self.trial.end(), {"restored": False})
    self.assertEqual(self.manager.active, phone_hotspot.CONNECTION_ID)


class TestLinkLog(unittest.TestCase):
  def test_keeps_the_newer_whole_lines_when_full(self):
    path = Path(self.enterContext(tempfile.TemporaryDirectory())) / "companion-link.log"
    with patch.object(link_log, "MAX_BYTES", 400):
      for index in range(40):
        link_log.note(f"line {index:02}\nsecond part", path)
    lines = path.read_text().splitlines()
    self.assertLessEqual(path.stat().st_size, 400)
    self.assertTrue(lines[-1].endswith("line 39 second part"))
    self.assertTrue(all(" line " in line for line in lines))
    self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o600)

  def test_never_raises(self):
    link_log.note("anything", Path("/nonexistent-folder/companion-link.log"))


if __name__ == "__main__":
  unittest.main()
