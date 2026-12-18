from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth import bpview_metered, link_log
from bluepilot.system.bluetooth.bpview_metered import IN_MEMORY, METERED_YES, Metering
from bluepilot.system.bluetooth.phone_hotspot import CONNECTION, SETTINGS, SETTINGS_PATH


def wifi(uuid, metered=None, mode="infrastructure"):
  connection = {"id": ("s", uuid), "uuid": ("s", uuid)}
  if metered is not None:
    connection["metered"] = ("i", metered)
  return {"connection": connection, "802-11-wireless": {"ssid": ("ay", b"x"), "mode": ("s", mode)}}


class FakeManager:
  """NetworkManager in memory: connections by path, the one wlan0 is on, and every in-memory update."""

  def __init__(self, **connections):
    self.settings = {f"/c/{uuid}": value for uuid, value in connections.items()}
    self.active = None
    self.updates = []

  def __call__(self):
    return self

  def __enter__(self):
    return self

  def __exit__(self, *_):
    pass

  def device(self):
    return "/d/wlan0"

  def active_connection(self, _device):
    return self.active

  def call(self, path, interface, method, signature=None, body=()):
    if (interface, method) == (CONNECTION, "GetSettings"):
      return (self.settings[path],)
    if (interface, method) == (CONNECTION, "Update2"):
      settings, flags, _args = body
      self.updates.append((path, settings["connection"]["metered"][1], flags))
      self.settings[path] = settings
      return ({},)
    if (path, interface, method) == (SETTINGS_PATH, SETTINGS, "GetConnectionByUuid"):
      found = f"/c/{body[0]}"
      if found not in self.settings:
        raise OSError("NetworkManager refused GetConnectionByUuid")
      return (found,)
    raise AssertionError(method)


class TestMetering(unittest.TestCase):
  def setUp(self):
    self.directory = tempfile.TemporaryDirectory()
    self.addCleanup(self.directory.cleanup)
    self.state = Path(self.directory.name) / "bpview-metered"
    log = patch.object(link_log, "PATH", Path(self.directory.name) / "link.log")
    log.start()
    self.addCleanup(log.stop)

  def test_a_drive_with_bp_view_marks_the_wifi_in_memory_and_its_end_puts_it_back(self):
    manager = FakeManager(hotspot=wifi("hotspot"))
    manager.active = "/c/hotspot"
    metering = Metering(manager, self.state)
    metering.update(onroad=True, streaming=False, enabled=True)
    self.assertEqual(manager.updates, [])  # no BP view yet
    metering.update(onroad=True, streaming=True, enabled=True)
    metering.update(onroad=True, streaming=True, enabled=True)
    self.assertEqual(manager.updates, [("/c/hotspot", METERED_YES, IN_MEMORY)])
    metering.update(onroad=True, streaming=False, enabled=True)  # BP view reconnecting: the drive keeps the mark
    self.assertEqual(len(manager.updates), 1)
    metering.update(onroad=False, streaming=False, enabled=True)
    self.assertEqual(manager.updates[-1], ("/c/hotspot", 0, IN_MEMORY))
    self.assertEqual(metering.changed, {})
    self.assertFalse(self.state.exists())
    self.assertNotIn("hotspot", (Path(self.directory.name) / "link.log").read_text())  # no network names in the log

  def test_each_wifi_of_the_drive_goes_back_to_its_own_value(self):
    manager = FakeManager(home=wifi("home", metered=2), hotspot=wifi("hotspot"))
    metering = Metering(manager, self.state)
    manager.active = "/c/home"
    metering.update(onroad=True, streaming=True, enabled=True)
    manager.active = "/c/hotspot"
    metering.update(onroad=True, streaming=True, enabled=True)
    self.assertEqual(metering.changed, {"home": 2, "hotspot": 0})
    metering.update(onroad=False, streaming=False, enabled=True)
    self.assertEqual(bpview_metered._metered(manager.settings["/c/home"]), 2)
    self.assertEqual(bpview_metered._metered(manager.settings["/c/hotspot"]), 0)

  def test_metered_wifi_the_comma_hotspot_and_the_setting_off_are_left_alone(self):
    manager = FakeManager(metered=wifi("metered", metered=METERED_YES), own=wifi("own", mode="ap"), hotspot=wifi("hotspot"))
    metering = Metering(manager, self.state)
    for active in ("/c/metered", "/c/own"):
      manager.active = active
      metering.update(onroad=True, streaming=True, enabled=True)
    manager.active = "/c/hotspot"
    metering.update(onroad=True, streaming=True, enabled=False)
    metering.update(onroad=None, streaming=True, enabled=True)  # phase unknown for a moment
    self.assertEqual(manager.updates, [])

  def test_turning_it_off_during_a_drive_puts_the_wifi_back(self):
    manager = FakeManager(hotspot=wifi("hotspot"))
    manager.active = "/c/hotspot"
    metering = Metering(manager, self.state)
    metering.update(onroad=True, streaming=True, enabled=True)
    metering.update(onroad=True, streaming=True, enabled=False)
    self.assertEqual(manager.updates[-1], ("/c/hotspot", 0, IN_MEMORY))

  def test_a_restarted_service_still_puts_it_back_and_forgets_a_removed_connection(self):
    manager = FakeManager(hotspot=wifi("hotspot"), gone=wifi("gone"))
    manager.active = "/c/hotspot"
    Metering(manager, self.state).update(onroad=True, streaming=True, enabled=True)
    manager.active = "/c/gone"
    Metering(manager, self.state).update(onroad=True, streaming=True, enabled=True)
    del manager.settings["/c/gone"]
    restarted = Metering(manager, self.state)
    self.assertEqual(restarted.changed, {"hotspot": 0, "gone": 0})
    restarted.update(onroad=False, streaming=False, enabled=True)
    self.assertEqual(bpview_metered._metered(manager.settings["/c/hotspot"]), 0)
    self.assertEqual(restarted.changed, {})

  def test_a_value_changed_during_the_drive_is_kept(self):
    manager = FakeManager(hotspot=wifi("hotspot"))
    manager.active = "/c/hotspot"
    metering = Metering(manager, self.state)
    metering.update(onroad=True, streaming=True, enabled=True)
    manager.settings["/c/hotspot"] = wifi("hotspot", metered=2)  # changed on the comma's Wi-Fi page
    metering.update(onroad=False, streaming=False, enabled=True)
    self.assertEqual(len(manager.updates), 1)
    self.assertEqual(bpview_metered._metered(manager.settings["/c/hotspot"]), 2)


if __name__ == "__main__":
  unittest.main()
