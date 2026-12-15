"""The comma's Wi-Fi: the networks in range and the saved ones, through NetworkManager.

Used by the Companion's Wi-Fi panel (bluetooth/wifi.py, in the Companion service, as root) and by the comma's own switch
to a better saved network while parked (openpilot/selfdrive/ui/bp/lib/wifi_favorite.py, in the UI).

Saved networks keep an order. It is each NetworkManager connection's autoconnect-priority, highest first: NetworkManager
itself joins the highest saved network in range when it connects on its own. Networks with the same priority follow
most recently used first, as NetworkManager breaks ties; every network the comma's own Wi-Fi screen saves has priority
0. The preferred network (the WifiFavoriteSSID param, which the comma's own picker sets) always comes first, and an
order set from the app makes its first network the preferred one.

NetworkManager never leaves a network it is on for a better one in range. switch_target() is that choice, for the UI to
make while parked. It moves only to a network that ranks above the current one, so a comma whose networks all share a
priority and that has no preferred network is never moved.
"""
from contextlib import suppress
from dataclasses import dataclass
import json
import re
import time
import uuid

from bluepilot.system.bluetooth import setup

NM = "org.freedesktop.NetworkManager"
NM_PATH = "/org/freedesktop/NetworkManager"
SETTINGS_PATH = f"{NM_PATH}/Settings"
SETTINGS = f"{NM}.Settings"
CONNECTION = f"{NM}.Settings.Connection"
DEVICE = f"{NM}.Device"
WIRELESS = f"{NM}.Device.Wireless"
ACCESS_POINT = f"{NM}.AccessPoint"
ACTIVE = f"{NM}.Connection.Active"
SYSTEM_BUS = "unix:path=/run/dbus/system_bus_socket"

ACTIVATING, ACTIVATED, DEACTIVATING, DEACTIVATED = 1, 2, 3, 4
MODE_AP = 3
METERED_YES = 1

PRIVACY = 0x1
KEY_MGMT_PSK = 0x100
KEY_MGMT_8021X = 0x200
KEY_MGMT_SAE = 0x400
KEY_MGMT_OWE = 0x800
KEY_MGMT_EAP_SUITE_B_192 = 0x2000
# What the comma can join: open networks and WPA2 or WPA3 personal
SUPPORTED = ("open", "wpa", "wpa3")
# NMDeviceStateReason values that mean the password was refused
AUTH_REASONS = (7, 8, 9, 10, 11)  # no secrets, supplicant disconnect, config failed, failed, timeout
SSID_NOT_FOUND = 53

MAX_SSID = 32
MAX_NETWORKS = 40
# WPA personal: 8 to 63 printable ASCII characters, or 64 hex digits
PASSWORD = re.compile(r"[\x20-\x7e]{8,63}|[0-9A-Fa-f]{64}")
SCAN_SECONDS = 8
ACTIVATE_SECONDS = 30
# The weakest signal (0 to 100) the comma switches to on its own
MIN_SWITCH_STRENGTH = 20


class WifiError(ValueError):
  """A change that did not happen, with a message for the app and a reason it can act on."""

  def __init__(self, message, reason="failed"):
    super().__init__(message)
    self.reason = reason


@dataclass(frozen=True)
class Saved:
  path: str
  id: str
  ssid: str
  priority: int = 0
  timestamp: int = 0
  autoconnect: bool = True
  hidden: bool = False
  metered: bool = False
  security: str = "open"


def validate_ssid(ssid):
  if not isinstance(ssid, str):
    raise WifiError("Choose a network", "invalid")
  encoded = ssid.encode()
  if not 0 < len(encoded) <= MAX_SSID or any(ord(character) < 0x20 or ord(character) == 0x7f for character in ssid):
    raise WifiError("A network name is 1 to 32 bytes with no control characters", "invalid")


def validate_password(security, password):
  if security == "open":
    if password:
      raise WifiError("This network is open: it takes no password", "invalid")
    return
  if not isinstance(password, str) or not PASSWORD.fullmatch(password):
    raise WifiError("A Wi-Fi password is 8 to 63 characters", "invalid")


def access_point_security(flags, wpa, rsn):
  keys = wpa | rsn
  if keys & KEY_MGMT_PSK:
    return "wpa"
  if keys & KEY_MGMT_SAE:
    return "wpa3"
  if keys & (KEY_MGMT_8021X | KEY_MGMT_EAP_SUITE_B_192):
    return "enterprise"
  if keys & KEY_MGMT_OWE:
    return "owe"
  return "wep" if flags & PRIVACY else "open"


def _saved_security(settings):
  security = dict(settings.get("802-11-wireless-security", {}))
  if not security:
    return "open"
  key_mgmt = security.get("key-mgmt", ("s", ""))[1]
  return {"wpa-psk": "wpa", "sae": "wpa3", "none": "wep", "owe": "owe"}.get(key_mgmt, "enterprise")


def _ssid(value):
  """The SSID as text, or None when it is not UTF-8: the app could not name it back."""
  try:
    return bytes(value).decode()
  except UnicodeDecodeError:
    return None


class NetworkManager:
  """The NetworkManager calls the Wi-Fi panel needs, on one system-bus connection."""

  def __init__(self):
    from jeepney.io.blocking import open_dbus_connection

    self._bus = open_dbus_connection(SYSTEM_BUS)

  def close(self):
    with suppress(OSError):
      self._bus.close()

  def __enter__(self):
    return self

  def __exit__(self, *_):
    self.close()

  def call(self, path, interface, method, signature=None, body=()):
    from jeepney import DBusAddress, new_method_call
    from jeepney.low_level import MessageType

    target = DBusAddress(path, bus_name=NM, interface=interface)
    reply = self._bus.send_and_get_reply(new_method_call(target, method, signature, body), timeout=5)
    if reply.header.message_type != MessageType.method_return:
      raise OSError(f"NetworkManager refused {method}: {reply.body[0] if reply.body else ''}")
    return reply.body

  def get(self, path, interface, prop):
    from jeepney import DBusAddress
    from jeepney.low_level import MessageType
    from jeepney.wrappers import Properties

    reply = self._bus.send_and_get_reply(Properties(DBusAddress(path, bus_name=NM, interface=interface)).get(prop), timeout=3)
    if reply.header.message_type != MessageType.method_return:
      raise OSError(f"NetworkManager has no {prop}")
    return reply.body[0][1]

  def get_all(self, path, interface):
    from jeepney import DBusAddress
    from jeepney.low_level import MessageType
    from jeepney.wrappers import Properties

    reply = self._bus.send_and_get_reply(Properties(DBusAddress(path, bus_name=NM, interface=interface)).get_all(), timeout=3)
    if reply.header.message_type != MessageType.method_return:
      raise OSError(f"NetworkManager has no {interface}")
    return {name: value[1] for name, value in reply.body[0].items()}

  def device(self):
    return self.call(NM_PATH, NM, "GetDeviceByIpIface", "s", ("wlan0",))[0]

  def settings(self, path):
    return self.call(path, CONNECTION, "GetSettings")[0]

  def saved(self):
    """Every saved Wi-Fi client network. The comma's own hotspots (access point mode) are left out."""
    found = []
    for path in self.call(SETTINGS_PATH, SETTINGS, "ListConnections")[0]:
      try:
        settings = self.settings(path)
      except OSError:
        continue
      wireless = dict(settings.get("802-11-wireless", {}))
      if not wireless or wireless.get("mode", ("s", ""))[1] == "ap":
        continue
      ssid = _ssid(wireless.get("ssid", ("ay", b""))[1])
      if not ssid:
        continue
      connection = dict(settings.get("connection", {}))
      found.append(Saved(
        path=path, id=connection.get("id", ("s", ""))[1], ssid=ssid,
        priority=int(connection.get("autoconnect-priority", ("i", 0))[1]),
        timestamp=int(connection.get("timestamp", ("t", 0))[1]),
        autoconnect=bool(connection.get("autoconnect", ("b", True))[1]),
        hidden=bool(wireless.get("hidden", ("b", False))[1]),
        metered=connection.get("metered", ("i", 0))[1] == METERED_YES,
        security=_saved_security(settings),
      ))
    return found

  def access_points(self, device):
    """(ssid, strength, security) of each access point the radio sees, hidden networks left out."""
    points = []
    for path in self.call(device, WIRELESS, "GetAllAccessPoints")[0]:
      try:
        point = self.get_all(path, ACCESS_POINT)
      except OSError:
        continue  # gone since the list was read
      ssid = _ssid(point.get("Ssid", b""))
      if ssid:
        points.append((ssid, int(point.get("Strength", 0)),
                       access_point_security(point.get("Flags", 0), point.get("WpaFlags", 0), point.get("RsnFlags", 0))))
    return points

  def active(self, device):
    """(settings path, state) of the connection on wlan0, or (None, 0)."""
    active = self.get(device, DEVICE, "ActiveConnection")
    if active == "/":
      return None, 0
    try:
      return self.get(active, ACTIVE, "Connection"), self.get(active, ACTIVE, "State")
    except OSError:
      return None, 0

  def mode(self, device):
    return self.get(device, WIRELESS, "Mode")

  def last_scan(self, device):
    return self.get(device, WIRELESS, "LastScan")

  def request_scan(self, device):
    with suppress(OSError):  # NetworkManager refuses a scan right after another: the last results stand
      self.call(device, WIRELESS, "RequestScan", "a{sv}", ({},))

  def state_reason(self, device):
    return self.get(device, DEVICE, "StateReason")[1]


def ordered(saved, preferred=""):
  """Saved networks in the order the comma prefers them: the preferred one, then by priority, then the most recently used."""
  return sorted(saved, key=lambda network: (network.ssid != preferred, -network.priority, -network.timestamp, network.ssid.casefold()))


def _strongest(points):
  strongest = {}
  for ssid, strength, security in points:
    if ssid not in strongest or strength > strongest[ssid][0]:
      strongest[ssid] = strength, security
  return strongest


def in_range(points):
  """Each network in range with its strongest signal."""
  return {ssid: strength for ssid, (strength, _) in _strongest(points).items()}


def snapshot(manager, preferred="", phone_hotspot_id=""):
  """What the app shows: the network wlan0 is on, the networks in range (strongest first) and the saved ones in order."""
  device = manager.device()
  hotspot = manager.mode(device) == MODE_AP
  saved = manager.saved()
  strongest = _strongest(manager.access_points(device))
  path, state = manager.active(device)
  on = next((network for network in saved if network.path == path), None) if path else None
  current = None
  if on is not None and state in (ACTIVATING, ACTIVATED):
    current = {"ssid": on.ssid, "state": "connected" if state == ACTIVATED else "connecting",
               "strength": strongest.get(on.ssid, (None,))[0], "metered": on.metered}
  saved_names = {network.ssid for network in saved}
  networks = [{"ssid": ssid, "strength": strength, "security": security, "saved": ssid in saved_names}
              for ssid, (strength, security) in sorted(strongest.items(), key=lambda item: (-item[1][0], item[0].casefold()))]
  listed = []
  seen = set()
  for network in ordered(saved, preferred):
    if network.ssid in seen:
      continue  # one row for each network, whatever duplicates NetworkManager holds
    seen.add(network.ssid)
    listed.append({
      "ssid": network.ssid, "security": network.security, "autoconnect": network.autoconnect, "hidden": network.hidden,
      "metered": network.metered, "preferred": bool(preferred) and network.ssid == preferred,
      "phoneHotspot": bool(phone_hotspot_id) and any(other.ssid == network.ssid and other.id == phone_hotspot_id for other in saved),
      "inRange": network.ssid in strongest,
    })
  return {"hotspot": hotspot, "current": current, "networks": networks[:MAX_NETWORKS], "saved": listed}


def connection_settings(ssid, password, security, hidden, priority):
  settings = {
    "connection": {
      "type": ("s", "802-11-wireless"),
      "uuid": ("s", str(uuid.uuid4())),
      # As the comma's own Wi-Fi screen names them
      "id": ("s", f"sunnypilot connection {ssid}"),
      "autoconnect-retries": ("i", 0),  # forever
      "autoconnect-priority": ("i", priority),
    },
    "802-11-wireless": {"ssid": ("ay", ssid.encode()), "hidden": ("b", bool(hidden)), "mode": ("s", "infrastructure")},
    "ipv4": {"method": ("s", "auto"), "dns-priority": ("i", 600)},
    "ipv6": {"method": ("s", "ignore")},
  }
  if security != "open":
    settings["802-11-wireless-security"] = {"key-mgmt": ("s", "sae" if security == "wpa3" else "wpa-psk"),
                                            "auth-alg": ("s", "open"), "psk": ("s", password)}
  return settings


def _wait_for_scan(manager, device, ssid, clock, sleep):
  """The strongest access point's (strength, security) once the radio sees the network, or None after SCAN_SECONDS."""
  manager.request_scan(device)
  deadline = clock() + SCAN_SECONDS
  while True:
    seen = _strongest(manager.access_points(device)).get(ssid)
    if seen is not None or clock() >= deadline:
      return seen
    sleep(.5)


def _wait_for_activation(manager, device, active, ssid, clock, sleep):
  deadline = clock() + ACTIVATE_SECONDS
  while clock() < deadline:
    try:
      state = manager.get(active, ACTIVE, "State")
    except OSError:
      state = DEACTIVATED  # a volatile connection is removed once it fails
    if state == ACTIVATED:
      return
    if state == DEACTIVATED:
      break
    sleep(.25)
  else:
    with suppress(OSError):
      manager.call(NM_PATH, NM, "DeactivateConnection", "o", (active,))
    raise WifiError(f"The comma did not finish joining “{ssid}”. It went back to its saved networks.", "timeout")
  with suppress(OSError):
    reason = manager.state_reason(device)
    if reason in AUTH_REASONS:
      raise WifiError(f"“{ssid}” refused the password.", "wrong_password")
    if reason == SSID_NOT_FOUND:
      raise WifiError(f"The comma can’t see “{ssid}”.", "not_found")
  raise WifiError(f"The comma could not join “{ssid}”.", "failed")


def connect(manager, ssid, password=None, hidden=False, clock=time.monotonic, sleep=time.sleep):
  """Join a network. With no password, the saved network of that name; with one, the network saved again with it.

  A new or changed network is added as a volatile connection and saved only once the comma is on it, so a wrong password
  leaves nothing behind and the network saved before keeps its old password. The new one takes the old one's place in
  the order. Raises WifiError."""
  validate_ssid(ssid)
  device = manager.device()
  if manager.mode(device) == MODE_AP:
    raise WifiError("The comma’s own hotspot is on. Turn it off on the comma first.", "busy")
  existing = ordered([network for network in manager.saved() if network.ssid == ssid])
  seen = None if hidden or (existing and existing[0].hidden and password is None) else _wait_for_scan(manager, device, ssid, clock, sleep)
  if seen is None and not hidden and not (existing and existing[0].hidden):
    raise WifiError(f"The comma can’t see “{ssid}”. Check that it is in range.", "not_found")
  if password is None:
    if not existing:
      raise WifiError(f"“{ssid}” is not saved on the comma. Enter its password.", "needs_password")
    active = manager.call(NM_PATH, NM, "ActivateConnection", "ooo", (existing[0].path, device, "/"))[0]
    _wait_for_activation(manager, device, active, ssid, clock, sleep)
    return
  security = seen[1] if seen is not None else ("wpa" if password else "open")
  if security not in SUPPORTED:
    raise WifiError(f"The comma can’t join “{ssid}”: it needs a kind of security the comma does not support.", "unsupported")
  validate_password(security, password)
  priority = max((network.priority for network in existing), default=0)
  path, active, _ = manager.call(NM_PATH, NM, "AddAndActivateConnection2", "a{sa{sv}}ooa{sv}",
                                 (connection_settings(ssid, password, security, hidden, priority), device, "/",
                                  {"persist": ("s", "volatile")}))
  _wait_for_activation(manager, device, active, ssid, clock, sleep)
  manager.call(path, CONNECTION, "Save")
  for network in existing:
    with suppress(OSError):
      manager.call(network.path, CONNECTION, "Delete")


def forget(manager, ssid):
  """Remove every saved connection to the network. Returns the ones removed."""
  removed = [network for network in manager.saved() if network.ssid == ssid]
  if not removed:
    raise WifiError(f"“{ssid}” is not saved on the comma.", "not_saved")
  for network in removed:
    manager.call(network.path, CONNECTION, "Delete")
  return removed


def set_order(manager, ssids):
  """Give the saved networks priorities in this order, the first highest. Every one named must be saved, once."""
  saved = manager.saved()
  if len(set(ssids)) != len(ssids) or not set(ssids) <= {network.ssid for network in saved}:
    raise WifiError("The comma’s saved networks changed. Look again and try once more.", "stale")
  for index, ssid in enumerate(ssids):
    priority = len(ssids) - index
    for network in saved:
      if network.ssid == ssid and network.priority != priority:
        settings = manager.settings(network.path)
        settings["connection"]["autoconnect-priority"] = ("i", priority)
        # Without secrets NetworkManager keeps the saved password
        manager.call(network.path, CONNECTION, "Update", "a{sa{sv}}", (settings,))


def switch_target(current, visible, saved, preferred=""):
  """The saved network to move to, or None. current is the network wlan0 is on (None when on none), visible each network in
  range with its strength. Only a network that joins on its own (autoconnect) and has a usable signal is chosen, and only
  when it ranks above current: the preferred network above all, then by priority."""
  ranks, joinable = {}, set()
  for network in saved:
    rank = (network.ssid == preferred, network.priority)
    ranks[network.ssid] = max(ranks.get(network.ssid, rank), rank)
    if network.autoconnect:
      joinable.add(network.ssid)
  candidates = [ssid for ssid, strength in visible.items() if ssid in joinable and strength >= MIN_SWITCH_STRENGTH]
  if not candidates:
    return None
  best = max(candidates, key=lambda ssid: (ranks[ssid], visible[ssid]))
  if best == current or ranks[best] <= ranks.get(current, (False, 0)):
    return None
  return best


def _hold_file():
  # A network the Companion joined on request: the comma does not switch away from it on its own until it reboots
  return setup.STATE / "wifi-hold"


def hold(ssid):
  """The Companion joined this network on request: the comma stays on it until it reboots or leaves it."""
  setup.put(_hold_file(), json.dumps({"ssid": ssid, "boot": setup.read(setup.BOOT_ID)}))


def release_hold():
  _hold_file().unlink(missing_ok=True)


def held():
  try:
    value = json.loads(setup.read(_hold_file()))
    return value["ssid"] if value["boot"] == setup.read(setup.BOOT_ID) and isinstance(value["ssid"], str) else None
  except (ValueError, KeyError, TypeError):
    return None
