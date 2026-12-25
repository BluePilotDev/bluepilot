from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from openpilot.bluepilot.system import wifi_networks
from openpilot.bluepilot.system.tests.test_wifi_networks import FakeNM
from openpilot.selfdrive.ui.bp.lib import wifi_favorite


class Params:
  def __init__(self, offroad=True, favorite=""):
    self.offroad, self.favorite = offroad, favorite

  def get_bool(self, key):
    return key == "IsOffroad" and self.offroad

  def get(self, key):
    return self.favorite if key == "WifiFavoriteSSID" else None


class TestWifiFavorite(unittest.TestCase):
  def setUp(self):
    self.nm = FakeNM()
    self.wifi_manager = Mock()
    self.manager = wifi_favorite.WifiFavoriteManager(self.wifi_manager, manager_factory=self.nm, sleep=lambda _: None)
    state = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(wifi_networks.setup, "STATE", state))
    self.enterContext(patch.object(wifi_networks.setup, "BOOT_ID", state / "boot_id"))

  def on(self, ssid, **saved):
    path = self.nm.add(ssid, **saved)
    self.nm._activate(path)
    return path

  def test_moves_to_the_preferred_network_parked(self):
    self.on("Truck phone")
    self.nm.add("Home")
    self.nm.see("Home", 70)
    self.nm.see("Truck phone", 90)
    self.assertEqual(self.manager.check(Params(favorite="Home")), "Home")
    self.wifi_manager.activate_connection.assert_called_once_with("Home", block=False)

  def test_companion_session_protects_the_network_before_and_during_a_scan(self):
    self.on("Truck phone")
    self.nm.add("Home")
    self.nm.see("Home", 70)
    with patch.object(wifi_favorite, "network_held", side_effect=[True, False, True, False, False]):
      self.assertIsNone(self.manager.check(Params(favorite="Home")))
      self.assertEqual(self.nm.scan_requests, 0)
      self.assertIsNone(self.manager.check(Params(favorite="Home")))
      self.assertEqual(self.nm.scan_requests, 1)
      self.wifi_manager.activate_connection.assert_not_called()
      self.assertEqual(self.manager.check(Params(favorite="Home")), "Home")

  def test_moves_by_the_order_the_app_set(self):
    self.on("Truck phone", priority=1)
    self.nm.add("Home", priority=3)
    self.nm.add("Cabin", priority=2)
    self.nm.see("Cabin", 60)
    self.assertEqual(self.manager.check(Params()), "Cabin")

  def test_leaves_the_comma_alone(self):
    self.on("Truck phone")
    self.nm.add("Home")
    self.nm.see("Home", 70)
    # driving: the phone hotspot carries the drive
    self.assertIsNone(self.manager.check(Params(offroad=False, favorite="Home")))
    # no preferred network and no order: NetworkManager's own choice stands, and nothing is scanned
    self.assertIsNone(self.manager.check(Params()))
    self.assertEqual(self.nm.scan_requests, 0)
    # joined on request from the Companion app
    wifi_networks.hold("Truck phone")
    self.assertIsNone(self.manager.check(Params(favorite="Home")))
    wifi_networks.release_hold()
    # the comma's own hotspot is on
    self.nm.mode_value = wifi_networks.MODE_AP
    self.assertIsNone(self.manager.check(Params(favorite="Home")))
    self.nm.mode_value = 2
    # already joining a network
    self.nm.active_state = wifi_networks.ACTIVATING
    self.assertIsNone(self.manager.check(Params(favorite="Home")))
    self.wifi_manager.activate_connection.assert_not_called()

  def test_one_check_runs_per_process(self):
    second = wifi_favorite.WifiFavoriteManager(Mock(), manager_factory=self.nm)
    with patch.object(wifi_favorite.WifiFavoriteManager, "_run"):
      self.manager.start()
      second.start()
      self.assertTrue(self.manager._owner)
      self.assertFalse(second._owner)
      self.manager.stop()
      second.stop()
    self.assertTrue(wifi_favorite._OWNER.acquire(blocking=False))
    wifi_favorite._OWNER.release()


if __name__ == "__main__":
  unittest.main()
