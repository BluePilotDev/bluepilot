"""Temporary, authenticated Wi-Fi networks for Companion media."""
from contextlib import suppress
from errno import EADDRINUSE
import secrets
from threading import Event, Lock, Thread
import time

from jeepney import DBusAddress, new_method_call
from jeepney.io.blocking import open_dbus_connection
from jeepney.low_level import MessageType
from jeepney.wrappers import Properties

from bluepilot.system.bluetooth.media import MediaServer

NM = "org.freedesktop.NetworkManager"
NM_PATH = "/org/freedesktop/NetworkManager"
SYSTEM_BUS = "unix:path=/run/dbus/system_bus_socket"
ADDRESS = "172.29.165.1"
PORT = 8089
LEASE_SECONDS = 600
RESTORE_SECONDS = 6
WIFI_LEASE = Lock()


def _reply(bus, message):
  reply = bus.send_and_get_reply(message, timeout=3)
  if reply.header.message_type != MessageType.method_return:
    raise OSError("NetworkManager rejected the Companion request")
  return reply.body


def _call(bus, path, interface, method, signature, body):
  target = DBusAddress(path, bus_name=NM, interface=interface)
  return _reply(bus, new_method_call(target, method, signature, body))


def _get(bus, path, interface, prop):
  target = DBusAddress(path, bus_name=NM, interface=interface)
  return _reply(bus, Properties(target).get(prop))[0][1]


def _settings(ssid, password):
  return {
    "connection": {
      "id": ("s", "BluePilot Companion"),
      "type": ("s", "802-11-wireless"),
      "interface-name": ("s", "wlan0"),
      "autoconnect": ("b", False),
    },
    "802-11-wireless": {"ssid": ("ay", ssid.encode()), "mode": ("s", "ap"), "band": ("s", "bg")},
    "802-11-wireless-security": {"key-mgmt": ("s", "wpa-psk"), "proto": ("as", ["rsn"]), "psk": ("s", password)},
    "ipv4": {
      "method": ("s", "shared"),
      "address-data": ("aa{sv}", [{"address": ("s", ADDRESS), "prefix": ("u", 24)}]),
      "never-default": ("b", True),
    },
    "ipv6": {"method": ("s", "disabled")},
  }


class Hotspot:
  def __init__(self, authorized, camera=False):
    self._authorized = authorized
    self._ssid = f"BluePilot-{secrets.token_hex(4)}"
    self._password = secrets.token_hex(12)
    self._key = secrets.token_bytes(32)
    self._bus = None
    self._device = "/"
    self._previous = "/"
    self._active = "/"
    self._server = None
    self._camera = camera

  @property
  def origin(self):
    server = self._server
    return server.origin if server is not None else None

  @property
  def proof_key(self):
    return self._key

  def renew_download(self, origin):
    """A large route can take longer than the hotspot lease. Never restart an expired or camera session."""
    server = self._server
    if server is None or server.camera is not None or not origin or server.origin != origin:
      return 0
    server.renew(LEASE_SECONDS)
    return LEASE_SECONDS

  @property
  def expired(self):
    server = self._server
    return server is None or server.origin is None or (server.camera is not None and server.camera.expired)

  def start(self):
    try:
      bus = self._bus = open_dbus_connection(SYSTEM_BUS)
      self._device, = _call(bus, NM_PATH, NM, "GetDeviceByIpIface", "s", ("wlan0",))
      wifi = f"{NM}.Device.Wireless"
      if _get(bus, self._device, wifi, "Mode") == 3:
        raise PermissionError("Turn off the comma’s existing hotspot first.")
      if not _get(bus, self._device, wifi, "WirelessCapabilities") & 0x40:
        raise PermissionError("This Wi-Fi adapter does not support hotspots.")
      if not self._authorized():
        raise PermissionError("The Bluetooth session ended before the hotspot started.")
      previous = _get(bus, self._device, f"{NM}.Device", "ActiveConnection")
      if previous != "/":
        self._previous = _get(bus, previous, f"{NM}.Connection.Active", "Connection")
      _, self._active, _ = _call(bus, NM_PATH, NM, "AddAndActivateConnection2", "a{sa{sv}}ooa{sv}",
                                 (_settings(self._ssid, self._password), self._device, "/",
                                  {"persist": ("s", "volatile"), "bind-activation": ("s", "dbus-client")}))
      deadline = time.monotonic() + 12
      while time.monotonic() < deadline and self._authorized():
        state = _get(bus, self._active, f"{NM}.Connection.Active", "State")
        if state == 2:
          self._serve()
          return
        if state >= 3:
          break
        time.sleep(0.2)
      raise OSError("Companion Wi-Fi did not start")
    except Exception:
      self.close()
      raise

  def credentials(self):
    server = self._server
    seconds = server.expires_at - time.monotonic() if server is not None else 0
    result = {"ssid": self._ssid, "password": self._password, "key": self._key.hex(), "address": server.origin if server else None,
              "expiresIn": max(0, int(seconds))}
    if server is not None and server.camera is not None:
      result["cameraKey"] = server.camera.key.hex()
    return result

  def _serve(self):
    camera = None
    if self._camera:
      from bluepilot.system.bluetooth.camera import CameraGrant

      # The phone may be waiting for a system Wi-Fi confirmation before negotiating.
      camera = CameraGrant(self._authorized, offer_seconds=90)
    try:
      self._server = MediaServer((ADDRESS, PORT), self._authorized, LEASE_SECONDS, self._key, camera=camera)
    except OSError as error:
      if error.errno != EADDRINUSE:
        raise
      self._server = MediaServer((ADDRESS, 0), self._authorized, LEASE_SECONDS, self._key, camera=camera)

  def close(self):
    if self._server is not None:
      self._server.close()
      self._server = None
    if self._bus is not None:
      if self._active != "/":
        # Explicitly cancel a pending activation before inspecting which profile is active.
        with suppress(OSError, EOFError):
          _call(self._bus, NM_PATH, NM, "DeactivateConnection", "o", (self._active,))
      with suppress(OSError, EOFError):
        if self._active != "/" and self._previous != "/":
          self._restore_wifi()
      # NetworkManager drops this volatile AP when the system-bus client disappears.
      with suppress(OSError):
        self._bus.close()
      self._bus = None

  def _restore_wifi(self):
    active = _get(self._bus, self._device, f"{NM}.Device", "ActiveConnection")
    if active not in ("/", self._active):
      if _get(self._bus, active, f"{NM}.Connection.Active", "Connection") != self._previous:
        return
      state = _get(self._bus, active, f"{NM}.Connection.Active", "State")
    else:
      state = 3
    if state >= 3:
      active, = _call(self._bus, NM_PATH, NM, "ActivateConnection", "ooo", (self._previous, self._device, "/"))
      state = 1
    deadline = time.monotonic() + RESTORE_SECONDS
    while state < 2 and time.monotonic() < deadline:
      state = _get(self._bus, active, f"{NM}.Connection.Active", "State")
      if state < 2:
        time.sleep(.2)


class HotspotWorker:
  """Own NetworkManager activation and release outside the Bluetooth session."""
  def __init__(self, authorized, *, camera=False, params=None):
    self._cancelled = Event()
    self._finished = Event()
    self._initial_reply = Event()
    self._error = None
    self.activated = False
    self._lease = Hotspot(lambda: not self.cancelled and authorized(), camera=camera)
    self._authorized = authorized
    Thread(target=self._run, args=(params,), name="companion-wifi", daemon=True).start()

  @property
  def cancelled(self):
    return self._cancelled.is_set()

  @property
  def finished(self):
    return self._finished.is_set()

  @property
  def origin(self):
    return self._lease.origin

  @property
  def proof_key(self):
    return self._lease.proof_key

  def renew_download(self, origin):
    return self._lease.renew_download(origin)

  @property
  def result(self):
    if self._error is not None:
      return {"error": self._error}
    if self.activated and (credentials := self._lease.credentials())["address"]:
      return credentials
    if self.finished:
      return {"error": "The comma hotspot session ended."}
    return {"pending": True}

  def cancel(self):
    self._cancelled.set()

  def wait_for_start(self, timeout):
    if not self._initial_reply.wait(timeout):
      self.cancel()
      return {"error": "The comma did not finish starting Wi-Fi."}
    return self.result

  def wait_for_stop(self, timeout):
    return self._finished.wait(timeout)

  def _run(self, params):
    from openpilot.common.params import Params
    from bluepilot.system.bluetooth.models import DOWNLOAD_REF
    from bluepilot.system.bluetooth.software import snapshot

    acquired = False
    try:
      while not self.cancelled and self._authorized():
        if WIFI_LEASE.acquire(timeout=.2):
          acquired = True
          break
      if not acquired or self.cancelled or not self._authorized():
        return
      params = params if params is not None else Params()
      if snapshot(params)["busy"] or params.get(DOWNLOAD_REF) is not None:
        raise PermissionError("Wait for the comma to finish updating before starting its hotspot.")
      self._lease.start()
      self.activated = True
      self._initial_reply.set()
      while not self._cancelled.wait(.2) and not self._lease.expired:
        pass
    except PermissionError as error:
      self._error = str(error)
    except (OSError, EOFError, ValueError, RuntimeError):
      self._error = "Could not start the comma hotspot."
    finally:
      try:
        self._lease.close()
      finally:
        if acquired:
          WIFI_LEASE.release()
        self._finished.set()
        self._initial_reply.set()
