from copy import deepcopy
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from bluepilot.system import wifi_networks as wn

DEVICE = "/Devices/wlan0"


class FakeNM(wn.NetworkManager):
  """NetworkManager's D-Bus answers in memory, under the real client: saved connections, access points and wlan0.

  join says how the next activation goes: "ok", "auth" (the password is refused: a volatile connection disappears) or
  "slow" (it never finishes). Time passes only when the code sleeps."""

  def __init__(self):  # no bus
    self.connections = {}
    self.points = []
    self.active_path = None
    self.active_state = 0
    self.active_object = None
    self.mode_value = 2
    self.join = "ok"
    self.reason = 0
    self.calls = []
    self.now = 0.0
    self.scans = 0  # LastScan: moves when a scan finishes, which a test says
    self.scan_requests = 0
    self._next = 1

  def __call__(self):
    return self

  def close(self):
    pass

  def clock(self):
    return self.now

  def sleep(self, seconds):
    self.now += seconds

  def add(self, ssid, *, identifier=None, priority=0, timestamp=0, autoconnect=True, hidden=False, security="wpa",
          metered=False, mode="infrastructure"):
    settings = {
      "connection": {"id": ("s", identifier or f"sunnypilot connection {ssid}"), "type": ("s", "802-11-wireless"),
                     "autoconnect-priority": ("i", priority), "timestamp": ("t", timestamp), "autoconnect": ("b", autoconnect),
                     "metered": ("i", 1 if metered else 0)},
      "802-11-wireless": {"ssid": ("ay", ssid.encode()), "mode": ("s", mode), "hidden": ("b", hidden)},
      "ipv4": {"method": ("s", "auto")},
    }
    if security != "open":
      settings["802-11-wireless-security"] = {"key-mgmt": ("s", {"wpa": "wpa-psk", "wpa3": "sae"}.get(security, "wpa-eap"))}
    return self._store(settings)

  def _store(self, settings, volatile=False):
    path = f"/Settings/{self._next}"
    self._next += 1
    self.connections[path] = {"settings": settings, "volatile": volatile}
    return path

  def ssid_of(self, path):
    return bytes(self.connections[path]["settings"]["802-11-wireless"]["ssid"][1]).decode()

  def see(self, ssid, strength, security="wpa"):
    flags = {"open": (0, 0), "wpa": (1, wn.KEY_MGMT_PSK), "wpa3": (1, wn.KEY_MGMT_SAE), "enterprise": (1, wn.KEY_MGMT_8021X),
             "wep": (1, 0)}[security]
    self.points.append({"Ssid": ssid.encode(), "Strength": strength, "Flags": flags[0], "WpaFlags": 0, "RsnFlags": flags[1]})

  def _activate(self, path):
    self.active_object = f"/Active/{self._next}"
    self._next += 1
    if self.join == "ok":
      self.active_path, self.active_state = path, wn.ACTIVATED
    elif self.join == "slow":
      self.active_path, self.active_state = path, wn.ACTIVATING
    else:
      if self.connections[path]["volatile"]:
        del self.connections[path]
      self.active_path, self.active_state, self.active_object = None, 0, None
      self.reason = 7
    return self.active_object

  def call(self, path, interface, method, signature=None, body=()):
    self.calls.append((method, path))
    if method == "GetDeviceByIpIface":
      return (DEVICE,)
    if method == "ListConnections":
      return (list(self.connections),)
    if method == "GetSettings":
      if path not in self.connections:
        raise OSError("gone")
      return (deepcopy(self.connections[path]["settings"]),)
    if method == "Delete":
      del self.connections[path]
      if self.active_path == path:
        self.active_path, self.active_state, self.active_object = None, 0, None
      return ()
    if method == "Update":
      self.connections[path] = {"settings": deepcopy(body[0]), "volatile": False}
      return ()
    if method == "Save":
      self.connections[path]["volatile"] = False
      return ()
    if method == "ActivateConnection":
      return (self._activate(body[0]),)
    if method == "AddAndActivateConnection2":
      new = self._store(deepcopy(body[0]), volatile=body[3].get("persist") == ("s", "volatile"))
      return new, self._activate(new), {}
    if method == "DeactivateConnection":
      self.active_path, self.active_state, self.active_object = None, 0, None
      return ()
    if method == "RequestScan":
      self.scan_requests += 1
      return ()
    if method == "GetAllAccessPoints":
      return ([f"/AP/{index}" for index in range(len(self.points))],)
    raise AssertionError(f"unexpected {method}")

  def get(self, path, interface, prop):
    if path == DEVICE:
      return {"ActiveConnection": self.active_object or "/", "Mode": self.mode_value, "LastScan": self.scans,
              "StateReason": (30, self.reason)}[prop]
    if self.active_object is None or path != self.active_object:
      raise OSError("no such active connection")
    return {"Connection": self.active_path, "State": self.active_state}[prop]

  def get_all(self, path, interface):
    return dict(self.points[int(path.rsplit("/", 1)[1])])


class TestWifiNetworks(unittest.TestCase):
  def setUp(self):
    self.nm = FakeNM()

  def connect(self, *args, **kwargs):
    return wn.connect(self.nm, *args, clock=self.nm.clock, sleep=self.nm.sleep, **kwargs)

  def test_snapshot_lists_networks_in_range_and_saved_ones_in_order(self):
    home = self.nm.add("Home", priority=0, timestamp=50)
    self.nm.add("Cabin", priority=2, timestamp=10)
    self.nm.add("Shop", priority=0, timestamp=90, security="open")
    self.nm.add("Truck phone", identifier="BluePilot phone hotspot", metered=True)
    self.nm.add("Home", priority=0, timestamp=5)  # a duplicate NetworkManager kept
    self.nm.add("weedle-1234", mode="ap")  # the comma's own hotspot
    self.nm.see("Home", 40)
    self.nm.see("Home", 80)
    self.nm.see("Neighbor", 60, "wpa3")
    self.nm.see("Office", 70, "enterprise")
    self.nm.points.append({"Ssid": b"", "Strength": 99, "Flags": 0, "WpaFlags": 0, "RsnFlags": 0})  # hidden
    self.nm.points.append({"Ssid": b"\xff\xfe", "Strength": 99, "Flags": 0, "WpaFlags": 0, "RsnFlags": 0})  # not UTF-8
    self.nm._activate(home)

    value = wn.snapshot(self.nm, preferred="Home", phone_hotspot_id="BluePilot phone hotspot")
    self.assertFalse(value["hotspot"])
    self.assertEqual(value["current"], {"ssid": "Home", "state": "connected", "strength": 80, "metered": False})
    self.assertEqual(value["networks"], [
      {"ssid": "Home", "strength": 80, "security": "wpa", "saved": True},
      {"ssid": "Office", "strength": 70, "security": "enterprise", "saved": False},
      {"ssid": "Neighbor", "strength": 60, "security": "wpa3", "saved": False},
    ])
    # preferred first, then by priority, then the most recently used; one row for the duplicate
    self.assertEqual([row["ssid"] for row in value["saved"]], ["Home", "Cabin", "Shop", "Truck phone"])
    rows = {row["ssid"]: row for row in value["saved"]}
    self.assertTrue(rows["Home"]["preferred"] and rows["Home"]["inRange"])
    self.assertFalse(rows["Cabin"]["preferred"] or rows["Cabin"]["inRange"])
    self.assertEqual(rows["Shop"]["security"], "open")
    self.assertTrue(rows["Truck phone"]["phoneHotspot"] and rows["Truck phone"]["metered"])

    self.nm.mode_value = wn.MODE_AP
    self.assertTrue(wn.snapshot(self.nm)["hotspot"])

  def test_connect_saves_a_new_network_only_once_joined(self):
    self.nm.see("Home", 70)
    self.connect("Home", "correct horse")
    (path, entry), = self.nm.connections.items()
    self.assertFalse(entry["volatile"])
    settings = entry["settings"]
    self.assertEqual(settings["802-11-wireless-security"]["psk"], ("s", "correct horse"))
    self.assertEqual(settings["802-11-wireless-security"]["key-mgmt"], ("s", "wpa-psk"))
    self.assertEqual(self.nm.active_path, path)

  def test_wrong_password_keeps_the_network_saved_before(self):
    old = self.nm.add("Home", priority=3)
    self.nm.see("Home", 70)
    self.nm.join = "auth"
    with self.assertRaises(wn.WifiError) as caught:
      self.connect("Home", "wrong password")
    self.assertEqual(caught.exception.reason, "wrong_password")
    self.assertEqual(list(self.nm.connections), [old])

    self.nm.join = "ok"
    self.connect("Home", "correct horse")
    (path, entry), = self.nm.connections.items()  # the old one replaced
    self.assertNotEqual(path, old)
    self.assertEqual(entry["settings"]["connection"]["autoconnect-priority"], ("i", 3))  # keeps its place in the order

  def test_connect_to_a_saved_network_without_a_password(self):
    path = self.nm.add("Cabin")
    self.nm.see("Cabin", 50)
    self.connect("Cabin")
    self.assertIn(("ActivateConnection", wn.NM_PATH), self.nm.calls)
    self.assertEqual(self.nm.active_path, path)
    with self.assertRaises(wn.WifiError) as caught:
      self.nm.see("Neighbor", 50)
      self.connect("Neighbor")
    self.assertEqual(caught.exception.reason, "needs_password")

  def test_connect_refusals(self):
    cases = []
    with self.assertRaises(wn.WifiError) as caught:
      self.connect("Far away", "correct horse")
    cases.append(caught.exception.reason)
    self.assertGreaterEqual(self.nm.now, wn.SCAN_SECONDS)  # looked for it first
    self.nm.see("Office", 90, "enterprise")
    with self.assertRaises(wn.WifiError) as caught:
      self.connect("Office", "correct horse")
    cases.append(caught.exception.reason)
    self.nm.see("Shop", 90, "open")
    with self.assertRaises(wn.WifiError) as caught:
      self.connect("Shop", "a password")
    cases.append(caught.exception.reason)
    self.nm.see("Home", 90)
    with self.assertRaises(wn.WifiError) as caught:
      self.connect("Home", "short")
    cases.append(caught.exception.reason)
    self.nm.mode_value = wn.MODE_AP
    with self.assertRaises(wn.WifiError) as caught:
      self.connect("Home", "correct horse")
    cases.append(caught.exception.reason)
    self.assertEqual(cases, ["not_found", "unsupported", "invalid", "invalid", "busy"])
    self.assertEqual(self.nm.connections, {})

  def test_open_wpa3_and_hidden_networks(self):
    self.nm.see("Shop", 90, "open")
    self.connect("Shop", "")
    self.nm.see("Modern", 90, "wpa3")
    self.connect("Modern", "correct horse")
    self.connect("Secret", "correct horse", hidden=True)  # not broadcast: no scan
    by_ssid = {self.nm.ssid_of(path): entry["settings"] for path, entry in self.nm.connections.items()}
    self.assertNotIn("802-11-wireless-security", by_ssid["Shop"])
    self.assertEqual(by_ssid["Modern"]["802-11-wireless-security"]["key-mgmt"], ("s", "sae"))
    self.assertEqual(by_ssid["Secret"]["802-11-wireless"]["hidden"], ("b", True))

  def test_a_join_that_never_finishes_is_cancelled(self):
    self.nm.see("Home", 70)
    self.nm.join = "slow"
    with self.assertRaises(wn.WifiError) as caught:
      self.connect("Home", "correct horse")
    self.assertEqual(caught.exception.reason, "timeout")
    self.assertIn(("DeactivateConnection", wn.NM_PATH), self.nm.calls)

  def test_forget_removes_every_duplicate(self):
    self.nm.add("Home")
    self.nm.add("Home")
    keep = self.nm.add("Cabin")
    removed = wn.forget(self.nm, "Home")
    self.assertEqual(len(removed), 2)
    self.assertEqual(list(self.nm.connections), [keep])
    with self.assertRaises(wn.WifiError):
      wn.forget(self.nm, "Home")

  def test_order_sets_priorities_and_keeps_passwords(self):
    a, b, c = self.nm.add("A", priority=0), self.nm.add("B", priority=2), self.nm.add("C", priority=1)
    self.nm.connections[a]["settings"]["802-11-wireless-security"]["psk"] = ("s", "kept")
    wn.set_order(self.nm, ["A", "C", "B"])
    priorities = {path: self.nm.connections[path]["settings"]["connection"]["autoconnect-priority"][1] for path in (a, b, c)}
    self.assertEqual(priorities, {a: 3, c: 2, b: 1})
    self.assertEqual([wn.ordered(self.nm.saved())[i].ssid for i in range(3)], ["A", "C", "B"])
    updates = [call for call in self.nm.calls if call[0] == "Update"]
    self.assertEqual(len(updates), 3)
    wn.set_order(self.nm, ["A", "C", "B"])
    self.assertEqual(len([call for call in self.nm.calls if call[0] == "Update"]), 3)  # nothing to change
    for stale in (["A", "C", "B", "Gone"], ["A", "A", "B"]):
      with self.assertRaises(wn.WifiError):
        wn.set_order(self.nm, stale)

  def test_switch_target_moves_only_to_a_better_network(self):
    def saved(*rows):
      return [wn.Saved(f"/{index}", "", ssid, priority=priority, autoconnect=auto) for index, (ssid, priority, auto) in enumerate(rows)]

    flat = saved(("Home", 0, True), ("Shop", 0, True))
    self.assertIsNone(wn.switch_target("Shop", {"Home": 90, "Shop": 40}, flat))  # nothing ranks above anything
    self.assertEqual(wn.switch_target("Shop", {"Home": 90, "Shop": 40}, flat, preferred="Home"), "Home")
    self.assertIsNone(wn.switch_target("Home", {"Home": 30, "Shop": 90}, flat, preferred="Home"))
    self.assertIsNone(wn.switch_target("Shop", {"Home": 10, "Shop": 40}, flat, preferred="Home"))  # too weak
    ordered = saved(("Home", 3, True), ("Cabin", 2, True), ("Phone", 1, True), ("Manual", 5, False))
    self.assertEqual(wn.switch_target("Phone", {"Cabin": 50, "Phone": 90, "Manual": 90}, ordered), "Cabin")
    self.assertIsNone(wn.switch_target("Home", {"Cabin": 50, "Home": 25}, ordered))
    self.assertIsNone(wn.switch_target("Manual", {"Home": 90}, ordered))  # on a network ranked above it
    self.assertEqual(wn.switch_target(None, {"Phone": 60}, ordered), "Phone")
    self.assertIsNone(wn.switch_target(None, {"Neighbor": 90}, ordered))

  def test_hold_lasts_until_reboot(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      boot = root / "boot_id"
      boot.write_text("one")
      with patch.object(wn.setup, "STATE", root), patch.object(wn.setup, "BOOT_ID", boot):
        self.assertIsNone(wn.held())
        wn.hold("Shop")
        self.assertEqual(wn.held(), "Shop")
        boot.write_text("two")
        self.assertIsNone(wn.held())
        boot.write_text("one")
        wn.release_hold()
        self.assertIsNone(wn.held())


if __name__ == "__main__":
  unittest.main()
