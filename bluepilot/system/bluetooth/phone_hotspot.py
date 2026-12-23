"""The paired phone's Personal Hotspot, saved on the comma so the two share a network while driving.

With wireless CarPlay the phone's Wi-Fi radio is taken, so the phone cannot join the comma's own hotspot: the comma joins
the phone's instead. The phone sends the hotspot's name and password once, parked, sealed under the session key
(session.PHONE_HOTSPOT_SAVE). The comma keeps it as an ordinary NetworkManager Wi-Fi connection: autoconnecting, so it
rejoins on its own, and metered. Metering does not keep drives off the phone's cellular data: openpilot's uploader holds
back only video nobody asked for on a metered network and still sends qlogs (system/loggerd/uploader.py). OnroadUploads
off is what stops uploads while driving.

While driving the phone asks the comma to join now (live.PHONE_HOTSPOT_JOIN). NetworkManager's own scans slow to minutes
when no saved network is in range; a phone that has just turned its hotspot on wants the comma there in seconds. The
reply says what the comma saw, so the phone can tell its driver the hotspot is not broadcasting rather than wait. For the
first minutes of a drive the comma also tries by itself (DriveJoin) when Wi-Fi is idle, so a hotspot that the phone's
CarPlay automation turned on can be joined before anyone opens the app.

Parked, the app can try the saved hotspot as a drive would (Trial): the comma joins it, reports its address and goes back
to the Wi-Fi it was on.

The name is kept in STATE_FILE, to find the connection again and to show it in the app. The password is only in
NetworkManager's store, and nothing reads it back.
"""
from contextlib import suppress
from ipaddress import IPv4Address
import os
import re
from threading import Lock, Thread, Timer
import time
import uuid

from bluepilot.system.bluetooth import link_log, pairing, setup

CONNECTION_ID = "BluePilot phone hotspot"
STATE_FILE = setup.STATE / "phone-hotspot"
NM = "org.freedesktop.NetworkManager"
NM_PATH = "/org/freedesktop/NetworkManager"
SETTINGS_PATH = f"{NM_PATH}/Settings"
SETTINGS = f"{NM}.Settings"
CONNECTION = f"{NM}.Settings.Connection"
WIRELESS = f"{NM}.Device.Wireless"
SYSTEM_BUS = "unix:path=/run/dbus/system_bus_socket"
ACTIVATED = 2
SCAN_SECONDS = 8
ACTIVATE_SECONDS = 20
RETRY_SECONDS = 10
MAX_SSID = 32
# WPA2 personal: 8 to 63 printable ASCII characters, or 64 hex digits.
PASSWORD = re.compile(r"[\x20-\x7e]{8,63}|[0-9A-Fa-f]{64}")


def validate_name(ssid):
  if not isinstance(ssid, str):
    raise ValueError("Enter the hotspot's name and password")
  encoded = ssid.encode()
  if not 0 < len(encoded) <= MAX_SSID or any(ord(character) < 0x20 or ord(character) == 0x7f for character in ssid):
    raise ValueError("The hotspot name must be 1 to 32 bytes with no control characters")


def validate(ssid, password):
  validate_name(ssid)
  if not isinstance(password, str) or not PASSWORD.fullmatch(password):
    raise ValueError("The hotspot password must be 8 to 63 characters")


def saved_name():
  try:
    name = STATE_FILE.read_text().strip("\n")
  except (OSError, UnicodeDecodeError):
    return None
  return name or None


def _write_name(ssid):
  STATE_FILE.parent.mkdir(parents=True, exist_ok=True)
  temporary = STATE_FILE.with_suffix(".tmp")
  descriptor = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
  with os.fdopen(descriptor, "w") as handle:
    handle.write(ssid)
  os.replace(temporary, STATE_FILE)


def _settings(ssid, password):
  return {
    "connection": {
      "id": ("s", CONNECTION_ID),
      "uuid": ("s", str(uuid.uuid4())),
      "type": ("s", "802-11-wireless"),
      "autoconnect": ("b", True),
      "autoconnect-retries": ("i", 0),  # forever
      "metered": ("i", 1),  # yes: the uploader holds back unrequested video (qlogs still upload)
    },
    "802-11-wireless": {"ssid": ("ay", ssid.encode()), "mode": ("s", "infrastructure")},
    "802-11-wireless-security": {"key-mgmt": ("s", "wpa-psk"), "auth-alg": ("s", "open"), "psk": ("s", password)},
    "ipv4": {"method": ("s", "auto"), "dns-priority": ("i", 600)},
    "ipv6": {"method": ("s", "ignore")},
  }


class NetworkManager:
  """The few NetworkManager calls this needs, on one system-bus connection."""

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
    reply = self._bus.send_and_get_reply(new_method_call(target, method, signature, body), timeout=3)
    if reply.header.message_type != MessageType.method_return:
      raise OSError(f"NetworkManager refused {method}")
    return reply.body

  def get(self, path, interface, prop):
    from jeepney import DBusAddress
    from jeepney.low_level import MessageType
    from jeepney.wrappers import Properties

    reply = self._bus.send_and_get_reply(Properties(DBusAddress(path, bus_name=NM, interface=interface)).get(prop), timeout=3)
    if reply.header.message_type != MessageType.method_return:
      raise OSError(f"NetworkManager has no {prop}")
    return reply.body[0][1]

  def connections(self):
    """(path, id, ssid) of every saved Wi-Fi client connection."""
    found = []
    for path in self.call(SETTINGS_PATH, SETTINGS, "ListConnections")[0]:
      try:
        settings = dict(self.call(path, CONNECTION, "GetSettings")[0])
      except OSError:
        continue
      wireless = dict(settings.get("802-11-wireless", {}))
      if not wireless or wireless.get("mode", ("s", ""))[1] == "ap":
        continue
      ssid = bytes(wireless.get("ssid", ("ay", b""))[1]).decode("utf-8", "replace")
      found.append((path, dict(settings["connection"]).get("id", ("s", ""))[1], ssid))
    return found

  def device(self):
    return self.call(NM_PATH, NM, "GetDeviceByIpIface", "s", ("wlan0",))[0]

  def active_connection(self, device):
    """The saved connection's path the device is on or activating, else None."""
    active = self.get(device, f"{NM}.Device", "ActiveConnection")
    return None if active == "/" else self.get(active, f"{NM}.Connection.Active", "Connection")

  def active_id(self, device):
    """The id of the connection active on the device once activated, else None."""
    active = self.get(device, f"{NM}.Device", "ActiveConnection")
    if active == "/" or self.get(active, f"{NM}.Connection.Active", "State") != ACTIVATED:
      return None
    return self.get(active, f"{NM}.Connection.Active", "Id")

  def visible(self, device, ssid):
    for point in self.call(device, WIRELESS, "GetAllAccessPoints")[0]:
      with suppress(OSError):
        if bytes(self.get(point, f"{NM}.AccessPoint", "Ssid")) == ssid.encode():
          return True
    return False


# Only show recently seen WPA personal networks suitable for the saved WPA-PSK profile.
# A radio scan cannot identify which network belongs to the paired phone.
MAX_CHOICES = 24
KEY_MGMT_PSK = 0x100


def request_scan(manager_factory=NetworkManager):
  """Start a parked scan. Never wait for the radio or switch the active network."""
  with manager_factory() as manager:
    device = manager.device()
    try:
      manager.call(device, WIRELESS, "RequestScan", "a{sv}", ({},))
    except OSError:  # NetworkManager rate-limits scans. The app can still read the last results.
      return {"requested": False}
  return {"requested": True}


def nearby(manager_factory=NetworkManager):
  """Return only public network names, strongest first. Never read or change saved profiles."""
  strengths: dict[str, int] = {}
  now = time.clock_gettime(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))
  with manager_factory() as manager:
    points = manager.call(manager.device(), WIRELESS, "GetAllAccessPoints")[0]
    for point in points[:128]:
      try:
        properties = dict(manager.call(point, "org.freedesktop.DBus.Properties", "GetAll", "s", (f"{NM}.AccessPoint",))[0])
      except TimeoutError:
        raise
      except OSError:  # access point disappeared during the scan
        continue
      flags = properties.get("RsnFlags", ("u", 0))[1] | properties.get("WpaFlags", ("u", 0))[1]
      last_seen = properties.get("LastSeen", ("i", -1))[1]
      if not flags & KEY_MGMT_PSK or last_seen < 0 or now - last_seen > 60:
        continue
      try:
        name = bytes(properties["Ssid"][1]).decode()
        validate_name(name)
      except (KeyError, ValueError):
        continue
      strengths[name] = max(strengths.get(name, 0), properties.get("Strength", ("y", 0))[1])
  return {"names": sorted(strengths, key=lambda name: (-strengths[name], name))[:MAX_CHOICES]}


def _ours(manager, ssid):
  return [path for path, identifier, name in manager.connections() if identifier == CONNECTION_ID or name == ssid]


def save(ssid, password, manager_factory=NetworkManager):
  """Save the hotspot, replacing an earlier one and any other saved connection to the same network."""
  validate(ssid, password)
  previous = saved_name()
  with manager_factory() as manager:
    old = _ours(manager, ssid)
    # Add with a fresh UUID first. A rejected save must leave every usable profile intact.
    new_path, = manager.call(SETTINGS_PATH, SETTINGS, "AddConnection", "a{sa{sv}}", (_settings(ssid, password),))
    try:
      _write_name(ssid)
    except OSError:
      manager.call(new_path, CONNECTION, "Delete")
      raise
    JOINER.reset()
    for path in old:
      manager.call(path, CONNECTION, "Delete")
  link_log.note("phone hotspot saved" + (" (replaced the earlier one)" if previous else ""))
  return status(manager_factory)


def forget(manager_factory=NetworkManager):
  ssid = saved_name()
  with manager_factory() as manager:
    for path, identifier, _ in manager.connections():
      if identifier == CONNECTION_ID:
        manager.call(path, CONNECTION, "Delete")
  with suppress(FileNotFoundError):
    STATE_FILE.unlink()
  JOINER.reset()
  if ssid:
    link_log.note("phone hotspot forgotten")
  return status(manager_factory)


def configured():
  return saved_name() is not None and not JOINER.missing()


def status(manager_factory=NetworkManager):
  """{"configured", "ssid", "connected"} for the app. configured is False when the saved connection was removed on the comma."""
  ssid = saved_name()
  if ssid is None:
    return {"configured": False, "ssid": None, "connected": False}
  try:
    with manager_factory() as manager:
      present = any(identifier == CONNECTION_ID and name == ssid for _, identifier, name in manager.connections())
      connected = present and manager.active_id(manager.device()) == CONNECTION_ID
  except (OSError, EOFError, ValueError):
    return {"configured": True, "ssid": ssid, "connected": False}
  return {"configured": present, "ssid": ssid, "connected": connected}


def _address():
  from bluepilot.backend.network.utils import get_wifi_ip

  try:
    address = IPv4Address(get_wifi_ip() or "0.0.0.0")
  except ValueError:
    return None
  return str(address) if address.is_private and not (address.is_loopback or address.is_unspecified or address.is_link_local) else None


class Joiner:
  """Joins the saved hotspot in the background, one attempt at a time; request() never waits on the radio."""

  def __init__(self, manager_factory=NetworkManager, address=_address, lease=None):
    self._factory = manager_factory
    self._address = address
    self._lease = lease
    self._lock = Lock()
    self._thread = None
    self._finished = -float("inf")
    self._outcome = None
    self._ip = None
    self._generation = 0

  def reset(self):
    with self._lock:
      self._generation += 1
      self._outcome = None
      self._ip = None

  def missing(self):
    with self._lock:
      return self._outcome == "missing"

  def _wifi_lease(self):
    if self._lease is not None:
      return self._lease
    from bluepilot.system.bluetooth.hotspot import WIFI_LEASE

    return WIFI_LEASE

  def request(self, reason="phone", authorized=None, quiet=False):
    """{"state": "connected", "address"}, {"state": "joining"}, {"state": "not_found"} (the last attempt could not see the
    hotspot), {"state": "failed"}, or {"error", "code": "no_phone_hotspot" | "wifi_busy"}. quiet leaves an attempt that
    could not see the hotspot out of the link log."""
    ssid = saved_name()
    if ssid is None:
      return {"error": "Set up this phone's hotspot on the comma while parked.", "code": "no_phone_hotspot"}
    with self._lock:
      if self._thread is not None and self._thread.is_alive():
        return {"state": "joining"}
      if self._wifi_lease().locked():
        return {"error": "The comma is using its Wi-Fi for its own hotspot.", "code": "wifi_busy"}
      # The cooldown starts when an attempt *finishes*. Even a long activation timeout must be observable.
      age = time.monotonic() - self._finished
      if self._outcome == "connected" and age < 4:
        return {"state": "connected", "address": self._ip}
      if self._outcome == "missing" and age < RETRY_SECONDS:
        return {"code": "no_phone_hotspot", "error": "Save this phone's hotspot again while parked."}
      if self._outcome in ("not_found", "failed") and age < RETRY_SECONDS:
        return {"state": self._outcome}
      self._thread = Thread(target=self._run, args=(ssid, reason, self._generation, authorized, quiet),
                            name="companion-phone-hotspot", daemon=True)
      self._thread.start()
      return {"state": "joining"}

  def _run(self, ssid, reason, generation, authorized, quiet=False):
    outcome, address = self._join(ssid, reason, generation, authorized, quiet)
    with self._lock:
      if generation == self._generation:
        self._outcome, self._ip = outcome, address
        self._finished = time.monotonic()

  def _join(self, ssid, reason, generation, authorized, quiet=False):
    # All NetworkManager calls, even checking the current association, run off the BLE event loop.
    started = time.monotonic()
    try:
      with self._factory() as manager:
        device = manager.device()
        if manager.active_id(device) == CONNECTION_ID and (address := self._address()):
          return "connected", address
        path = next((path for path, identifier, name in manager.connections() if identifier == CONNECTION_ID and name == ssid), None)
        if path is None:
          link_log.note(f"phone hotspot join ({reason}): the saved connection is gone; set the hotspot up again")
          return "missing", None
        if manager.active_id(device) != CONNECTION_ID:
          # An unprompted drive join must leave an active or still associating router alone. A requested
          # switch (op 11) and the parked test can use the radio even when another network is selected.
          if reason == "drive" and manager.active_connection(device) is not None:
            return None, None
          with suppress(OSError):  # NetworkManager refuses a scan right after another: the last results stand
            manager.call(device, WIRELESS, "RequestScan", "a{sv}", ({},))
          deadline = time.monotonic() + SCAN_SECONDS
          seen = manager.visible(device, ssid)
          while not seen and time.monotonic() < deadline:
            time.sleep(.5)
            seen = manager.visible(device, ssid)
          if not seen:
            if not quiet:
              link_log.note(f"phone hotspot join ({reason}): not in range after {time.monotonic() - started:.1f}s; " +
                            "the phone's hotspot is off or not broadcasting")
            return "not_found", None
          # NetworkManager may have autoconnected during the scan. Never restart an active association.
          if manager.active_id(device) != CONNECTION_ID:
            lease = self._wifi_lease()
            if not lease.acquire(blocking=False):
              return None, None
            try:
              if generation != self._generation or (authorized and not authorized()):
                return None, None
              # The router may have appeared during the scan.
              if reason == "drive" and manager.active_connection(device) is not None:
                return None, None
              manager.call(NM_PATH, NM, "ActivateConnection", "ooo", (path, device, "/"))
            finally:
              lease.release()
        deadline = time.monotonic() + ACTIVATE_SECONDS
        while time.monotonic() < deadline:
          if manager.active_id(device) == CONNECTION_ID and (address := self._address()):
            link_log.note(f"phone hotspot join ({reason}): joined as {address} in {time.monotonic() - started:.1f}s")
            return "connected", address
          time.sleep(.25)
        link_log.note(f"phone hotspot join ({reason}): seen but not joined within {ACTIVATE_SECONDS}s")
    except (OSError, EOFError, ValueError, ImportError) as error:
      link_log.note(f"phone hotspot join ({reason}): {type(error).__name__}")
    return "failed", None


JOINER = Joiner()


DRIVE_JOIN_SECONDS = 300


class DriveJoin:
  """The first DRIVE_JOIN_SECONDS of a drive, with Live view while driving on and a hotspot saved: join it without
  waiting for the app. A CarPlay automation turns the phone's hotspot on as the car starts, and the phone may broadcast
  it only briefly; NetworkManager's own scans would find it minutes later, and the app asks only once it is open.

  update() takes the drive phase every few seconds (pairing.drive_phase(): None while manager hasn't said). Each call
  is quick: the Joiner tries in the background and waits RETRY_SECONDS between attempts. It keeps asking after a join,
  for the whole window: a hotspot that drops early in the drive is joined again while it broadcasts, and on the comma
  already joined an attempt only reads the association. Attempts that can't see the hotspot stay out of the link log;
  the window's start and an end without a join each leave one line."""

  def __init__(self, joiner=None, enabled=None, clock=time.monotonic):
    self._joiner = joiner or JOINER
    self._enabled = enabled or setup.live_preview_enabled
    self._clock = clock
    self._until = None  # the end of this drive's window, None while parked
    self._done = False
    self._joined = False

  def update(self, onroad):
    if onroad is None:
      return None
    if not onroad:
      self._until = None
      return None
    now = self._clock()
    if self._until is None:
      self._until, self._done, self._joined = now + DRIVE_JOIN_SECONDS, False, False
      if saved_name() is not None and self._enabled():
        link_log.note(f"phone hotspot join (drive): trying for the first {DRIVE_JOIN_SECONDS // 60} minutes")
      else:
        self._done = True
    if self._done:
      return None
    if now >= self._until:
      self._done = True
      if not self._joined:
        link_log.note("phone hotspot join (drive): not joined in the drive's first minutes")
      return None
    if saved_name() is None or not self._enabled():
      self._done = True
      return None
    reply = self._joiner.request("drive", self._enabled, quiet=True)
    if reply.get("code") == "no_phone_hotspot":
      self._done = True
    if reply.get("state") == "connected":
      self._joined = True
    return reply.get("state") or reply.get("code")


TRIAL_SECONDS = 90


class Trial:
  """A parked try of the saved hotspot for the app's setup (session.PHONE_HOTSPOT arguments 4 and 5): the comma joins it
  as on a drive, the app sees the address, then the comma goes back to the Wi-Fi it was on. step() starts a trial or
  polls it and returns the Joiner's reply. end() finishes early. A trial also ends by itself TRIAL_SECONDS after the
  app last asked, so a phone that walks away doesn't leave the comma on its hotspot. A trial that ends after a drive started
  leaves the Wi-Fi alone: the phone may be using the hotspot. The session runs these off the BLE event loop, as it
  runs every parked command."""

  def __init__(self, joiner=None, manager_factory=NetworkManager, clock=time.monotonic, timer=Timer, parked=pairing.parked):
    self._joiner = joiner or JOINER
    self._factory = manager_factory
    self._clock = clock
    self._timer_factory = timer
    self._parked = parked
    self._lock = Lock()
    self._until = None
    self._previous = None
    self._timer = None
    self._generation = 0

  def step(self, authorized=None):
    with self._lock:
      if self._until is None:
        self._start()
      self._until = self._clock() + TRIAL_SECONDS
    return self._joiner.request("trial", authorized)

  def _arm(self, seconds):
    if self._timer is not None:
      self._timer.cancel()
    self._timer = self._timer_factory(seconds, self.end, args=(self._generation,))
    self._timer.daemon = True
    self._timer.start()

  def _start(self):
    try:
      with self._factory() as manager:
        current = manager.active_connection(manager.device())
        ours = {path for path, identifier, _ in manager.connections() if identifier == CONNECTION_ID}
    except (OSError, EOFError, ValueError):
      current, ours = None, set()
    self._previous = None if current in ours else current
    self._generation += 1
    self._arm(TRIAL_SECONDS)
    link_log.note("phone hotspot trial: started parked")

  def end(self, generation=None):
    """{"restored": bool}: whether the comma went back to the Wi-Fi it was on before the trial. generation, from the
    trial's own timer, ends only that trial."""
    with self._lock:
      if self._until is None or generation not in (None, self._generation):
        return {"restored": False}
      if generation is not None and (remaining := self._until - self._clock()) > 0:
        self._arm(remaining)  # the app asked again since
        return {"restored": False}
      previous, self._previous, self._until = self._previous, None, None
      if self._timer is not None:
        self._timer.cancel()
        self._timer = None
      self._joiner.reset()  # a join still waiting to activate stops there
    restored = False
    if previous is not None and self._parked():
      try:
        with self._factory() as manager:
          device = manager.device()
          # Only from the hotspot, or from nothing: a network the user chose meanwhile stays
          if manager.active_id(device) in (CONNECTION_ID, None):
            manager.call(NM_PATH, NM, "ActivateConnection", "ooo", (previous, device, "/"))
            restored = True
      except (OSError, EOFError, ValueError):
        pass
    link_log.note("phone hotspot trial: ended, " + ("back on the earlier Wi-Fi" if restored else "Wi-Fi left as it is"))
    return {"restored": restored}


TRIAL = Trial()
