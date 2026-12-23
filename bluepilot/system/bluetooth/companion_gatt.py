"""Publish parked management or the separately authorized driving profile through AGNOS's bluetoothd."""
# dbus-next interprets these annotations as D-Bus signatures.
# ruff: noqa: F722, F821
import asyncio
from contextlib import suppress
import logging
from pathlib import Path
import secrets
import signal
import sys
import threading
import time

if __name__ == "__main__":
  sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
# dbus_next is vendored (bluepilot/vendor/VERSION) and imports itself as the top-level package
VENDOR = str(Path(__file__).resolve().parents[2] / "vendor")
if VENDOR not in sys.path:
  sys.path.insert(0, VENDOR)

from dbus_next import DBusError, Message, MessageType, Variant
from dbus_next.aio import MessageBus
from dbus_next.constants import BusType
from dbus_next.constants import PropertyAccess
from dbus_next.errors import InterfaceNotFoundError
from dbus_next.service import ServiceInterface, dbus_property, method

from bluepilot.backend.companion_preview_cache import PREVIEWS
from bluepilot.system.bluetooth import bond, heap, lan, live, pair_code, pairing, phone_hotspot, session, setup

logger = logging.getLogger(__name__)

BLUEZ = "org.bluez"
ADAPTER = "/org/bluez/hci0"
# The name a phone's Bluetooth settings show; AGNOS's bluetoothd would say "BlueZ 5.72"
NAME = "BluePilot"
ADAPTER_CHECK = 2.0  # seconds
GATT_MANAGER = "org.bluez.GattManager1"
AD_MANAGER = "org.bluez.LEAdvertisingManager1"
ROOT = "/dev/bluepilot/companion"
SERVICE = ROOT + "/service0"
CHARACTERISTIC = SERVICE + "/char0"
ADVERTISEMENT = "/dev/bluepilot/advertisement"


def _saved(identity) -> bool:
  """The identity is the saved phones (a tuple of bond.Bond), not a pairing window's grant."""
  return isinstance(identity, tuple)


class SettingCharacteristic(ServiceInterface):
  """One phone at a time: the first to prove itself holds the link until its session ends or it disconnects. The
  identity is a pairing window's grant, or every saved phone, which share this comma's service UUID; a reconnect
  proof names the phone that made it."""

  def __init__(self, identity: pairing.Grant | tuple[bond.Bond, ...], onroad=False):
    super().__init__("org.bluez.GattCharacteristic1")
    if onroad and not (_saved(identity) and identity):
      raise ValueError("Live telemetry requires a saved phone")
    self.identity = identity
    self.code = pair_code.Exchange(identity) if isinstance(identity, pairing.Grant) else None
    self.onroad = onroad
    self.challenge = live.challenge() if onroad else secrets.token_bytes(16) if _saved(identity) else None
    self.reply: bytes | None = None
    self.peer = ""
    self.reply_until = 0.0
    self.read_until = 0.0
    self.session = None
    self.write_lock = asyncio.Lock()

  @dbus_property(access=PropertyAccess.READ)
  def UUID(self) -> "s":
    return pairing.CHARACTERISTIC

  @dbus_property(access=PropertyAccess.READ)
  def Service(self) -> "o":
    return SERVICE

  @dbus_property(access=PropertyAccess.READ)
  def Flags(self) -> "as":
    return ["read", "write"]

  @method()
  async def WriteValue(self, value: "ay", options: "a{sv}"):
    if self.write_lock.locked():
      raise DBusError("org.bluez.Error.InProgress", "A Bluetooth request is already running")
    async with self.write_lock:
      await self._write(value, options)

  async def _write(self, value, options):
    peer = options.get("device")
    if not self.available() or peer is None or options.get("offset", Variant("q", 0)).value != 0:
      raise DBusError("org.bluez.Error.NotPermitted", "Open a new pairing window")
    try:
      if self.session is not None and peer.value == self.peer:
        # Cereal subscriptions stay on this event loop's thread. A log read while driving is file work: off it, so the
        # loop goes on answering the rest. The write lock keeps it from overlapping another command.
        operation = value[4] if len(value) > 4 else None
        inline = (self.onroad and operation not in live.LOG_READS) or operation == session.ACCELERATOR_OVERVIEW
        self.reply = self.session.command(value) if inline else await asyncio.to_thread(self.session.command, value)
        self.reply_until = self.session.expires
        self.read_until = time.monotonic() + live.STALE_MS / 1000 if self.onroad else self.reply_until
        return
      if self.reply is not None:
        raise PermissionError("Pairing window already used")
      if _saved(self.identity):
        reconnect = live.reconnect if self.onroad else session.reconnect
        self.session, self.reply = reconnect(self.identity, self.challenge, value)
        self.reply_until = self.session.expires
      elif self.code is not None and len(value) in (1, 17):
        self.code.write(peer.value, bytes(value))
        return
      elif session.is_session_proof(self.identity, value):
        self.session, self.reply = session.authenticate(self.identity, value)
        self.reply_until = self.session.expires
      elif self.code is not None and self.code.key is not None and self.code.peer == peer.value:
        self.session, self.reply = session.authenticate(self.identity, value, code_key=self.code.key)
        self.reply_until = self.session.expires
      else:
        self.reply = pairing.read_setting(self.identity, value)
        self.reply_until = time.monotonic() + 15
    except (OSError, ValueError) as error:
      raise DBusError("org.bluez.Error.NotPermitted", "Pairing failed") from error
    self.code = None
    self.peer = peer.value
    self.read_until = self.reply_until

  def available(self):
    return pairing.onroad() if self.onroad else pairing.parked()

  @method()
  def ReadValue(self, options: "a{sv}") -> "ay":
    peer = options.get("device")
    if not self.available() or peer is None or (self.session is not None and not self.session.credential_valid()):
      raise DBusError("org.bluez.Error.NotPermitted", "Pair before reading settings")
    offset = options.get("offset", Variant("q", 0)).value
    if self.reply is None and self.challenge is not None:
      response = self.challenge
    elif self.reply is None and self.code is not None:
      try:
        response = self.code.read(peer.value)
      except PermissionError as error:
        raise DBusError("org.bluez.Error.NotPermitted", "Pairing unavailable") from error
    elif self.reply is not None and peer.value == self.peer and time.monotonic() < self.read_until:
      response = self.reply
    else:
      raise DBusError("org.bluez.Error.NotPermitted", "Pair before reading settings")
    if offset > len(response):
      raise DBusError("org.bluez.Error.InvalidOffset", "Invalid reply offset")
    return response[offset:]


class SettingService(ServiceInterface):
  def __init__(self, service_uuid: str):
    super().__init__("org.bluez.GattService1")
    self.service_uuid = service_uuid

  @dbus_property(access=PropertyAccess.READ)
  def UUID(self) -> "s":
    return self.service_uuid

  @dbus_property(access=PropertyAccess.READ)
  def Primary(self) -> "b":
    return True


class Advertisement(ServiceInterface):
  def __init__(self, service_uuid: str):
    super().__init__("org.bluez.LEAdvertisement1")
    self.service_uuid = service_uuid

  @dbus_property(access=PropertyAccess.READ)
  def Type(self) -> "s":
    return "peripheral"

  @dbus_property(access=PropertyAccess.READ)
  def ServiceUUIDs(self) -> "as":
    return [self.service_uuid]

  @method()
  def Release(self):
    pass


class PairingAdvertisement(Advertisement):
  """Only the explicit parked Pair phone window has a recognizable local name."""
  def __init__(self, grant: pairing.Grant):
    super().__init__(str(grant.service))
    self.tag = grant.tag()

  @dbus_property(access=PropertyAccess.READ)
  def LocalName(self) -> "s":
    return f"BP-{self.tag}"


async def peer_connected(bus: MessageBus, peer: str) -> bool:
  response = await asyncio.wait_for(bus.call(Message(
    destination=BLUEZ, path=peer, interface="org.freedesktop.DBus.Properties", member="Get", signature="ss",
    body=["org.bluez.Device1", "Connected"],
  )), timeout=2)
  return response.message_type == MessageType.METHOD_RETURN and response.body[0].value


async def publish(identity: pairing.Grant | tuple[bond.Bond, ...], stopped: asyncio.Event, onroad=False) -> None:
  service = str(identity[0].service if _saved(identity) else identity.service)
  if not onroad and _saved(identity):
    from bluepilot.backend.companion_exports import resume

    resume()
  bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
  characteristic = SettingCharacteristic(identity, onroad)
  bus.export(SERVICE, SettingService(service))
  bus.export(CHARACTERISTIC, characteristic)
  discoverable = isinstance(identity, pairing.Grant) and pair_code.sodium() is not None
  bus.export(ADVERTISEMENT, PairingAdvertisement(identity) if discoverable else Advertisement(service))
  try:
    node = await bus.introspect(BLUEZ, ADAPTER)
    adapter = bus.get_proxy_object(BLUEZ, ADAPTER, node)
    # AGNOS's bluetoothd leaves the adapter off (AutoEnable=false)
    controller = adapter.get_interface("org.bluez.Adapter1")
    if await controller.get_alias() != NAME:
      await controller.set_alias(NAME)
    if not await controller.get_powered():
      await controller.set_powered(True)
    gatt = adapter.get_interface(GATT_MANAGER)
    advertisements = adapter.get_interface(AD_MANAGER)
    await gatt.call_register_application(ROOT, {})
    if isinstance(identity, pairing.Grant) and pairing.active_grant() != identity:
      return
    await advertisements.call_register_advertisement(ADVERTISEMENT, {})
    setup.radio_beat()
    checked = time.monotonic()
    while not stopped.is_set() and characteristic.available():
      if time.monotonic() - checked >= ADAPTER_CHECK:
        checked = time.monotonic()
        # btattach.sh power-cycles the controller to retry its firmware load: the adapter comes back off and without
        # this service or the advertisement. Raises DBusError while it is gone; either way serve() registers again.
        if not await controller.get_powered():
          break
        setup.radio_beat()
      current = None if onroad else pairing.active_grant()
      if discoverable and characteristic.reply is not None:
        # Stop advertising immediately on consumption, without dropping the new session.
        await advertisements.call_unregister_advertisement(ADVERTISEMENT)
        discoverable = False
      if characteristic.reply is None:
        if isinstance(identity, pairing.Grant) and current != identity:
          break
        # A phone paired or forgotten: publish again for the phones saved now
        if _saved(identity) and (current is not None or bond.phones() != identity):
          break
      elif (current is not None or characteristic.reply_until <= time.monotonic()
            or (characteristic.session is not None and not characteristic.session.credential_valid())
            or not await peer_connected(bus, characteristic.peer)):
        break
      if characteristic.session is not None:
        setup.hold_network()
      if onroad and characteristic.session is not None:
        characteristic.session.release_idle_streams()
      if (not onroad and characteristic.session is not None and not characteristic.write_lock.locked()
          and characteristic.session.network_expired()):
        async with characteristic.write_lock:
          await asyncio.to_thread(characteristic.session.close_expired_networks)
      if (not onroad and characteristic.session is not None and not characteristic.write_lock.locked()
          and characteristic.session.terminal_active()):
        async with characteristic.write_lock:
          await asyncio.to_thread(characteristic.session.maintain_terminal)
      await asyncio.sleep(0.2)
  finally:
    if isinstance(identity, pairing.Grant) and not pairing.parked():
      pairing.close_window(identity)
    if not onroad and characteristic.session is not None:
      async with characteristic.write_lock:
        await asyncio.to_thread(characteristic.session.close_terminal)
    # Unregistering GATT alone does not release an authenticated phone's BLE link.
    if characteristic.peer:
      with suppress(DBusError, OSError, TimeoutError):
        await asyncio.wait_for(bus.call(Message(destination=BLUEZ, path=characteristic.peer,
                                                interface="org.bluez.Device1", member="Disconnect")), timeout=1)
    if characteristic.session is not None:
      async with characteristic.write_lock:
        if onroad:
          characteristic.session.close()
        else:
          await asyncio.to_thread(characteristic.session.close)
    bus.disconnect()
    with suppress(DBusError, OSError):
      await bus.wait_for_disconnect()


def _report_callback_error(loop, context):
  # dbus-next 0.2.3 sends the denial and re-raises it from an async method's completion callback.
  error = context.get("exception")
  if isinstance(error, DBusError) and error.type in ("org.bluez.Error.InProgress", "org.bluez.Error.NotPermitted"):
    return
  loop.default_exception_handler(context)


async def announce_on_wifi(stopped: asyncio.Event) -> None:
  announcer = lan.Announcer()
  try:
    while not stopped.is_set():
      try:
        await asyncio.to_thread(announcer.update)
      except Exception:
        logger.exception("Companion Wi-Fi session unavailable")
        await asyncio.to_thread(announcer.stop)
      # Whatever else freed memory (sessions, downloads, logs): keep it from piling up against the 128 MiB cap
      await asyncio.to_thread(heap.release_now_and_then)
      with suppress(TimeoutError):
        await asyncio.wait_for(stopped.wait(), 1)
  finally:
    await asyncio.to_thread(announcer.stop)


DRIVE_JOIN_POLL_SECONDS = 2.


async def join_phone_hotspot_on_drive(stopped: asyncio.Event, drive=None) -> None:
  """Each drive's first minutes: join the saved phone hotspot without waiting for the app (phone_hotspot.DriveJoin)."""
  drive = drive or phone_hotspot.DriveJoin()
  while not stopped.is_set():
    try:
      await asyncio.to_thread(lambda: drive.update(pairing.drive_phase()))
    except Exception:
      logger.exception("Companion phone hotspot join at drive start failed")
    with suppress(TimeoutError):
      await asyncio.wait_for(stopped.wait(), DRIVE_JOIN_POLL_SECONDS)


METERED_POLL_SECONDS = 3.


async def meter_wifi_for_bp_view(stopped: asyncio.Event, metering=None, enabled=None, streaming=None) -> None:
  """While a drive has BP view streaming, the comma's Wi-Fi is metered when BP view's setting says so, and put back after
  the drive (bpview_metered.py)."""
  from bluepilot.system.bluetooth import bpview_metered

  if metering is None:
    metering = bpview_metered.Metering()
  if enabled is None:
    from openpilot.common.params import Params

    params = Params()

    def enabled():
      return params.get_bool(bpview_metered.PARAM)
  if streaming is None:
    from bluepilot.system.bluetooth.bpview_streaming import bp_view_streaming as streaming
  while not stopped.is_set():
    try:
      await asyncio.to_thread(lambda: metering.update(pairing.drive_phase(), streaming(), enabled()))
    except Exception:
      logger.exception("Companion metered Wi-Fi for BP view failed")
    with suppress(TimeoutError):
      await asyncio.wait_for(stopped.wait(), METERED_POLL_SECONDS)


def warm_settings() -> None:
  """Build the settings catalog once, as the service starts. The first build parses the comma's settings panels (about
  4 s parked, longer while driving), and a settings command while driving runs on this event loop: built then, it held
  the Bluetooth link past the app's timeout, and the app dropped the link. Later builds reuse the parse."""
  try:
    from openpilot.common.params import Params

    from bluepilot.backend import companion_settings

    companion_settings.build(Params(), setup.read(setup.MODEL).rstrip("\x00"))
  except Exception:
    logger.exception("Companion settings warm-up failed")


async def run() -> None:
  stopped = asyncio.Event()
  loop = asyncio.get_running_loop()
  loop.set_exception_handler(_report_callback_error)
  for signum in (signal.SIGTERM, signal.SIGINT):
    loop.add_signal_handler(signum, stopped.set)
  threading.Thread(target=warm_settings, name="companion-settings-warm", daemon=True).start()
  wifi = asyncio.create_task(announce_on_wifi(stopped))
  hotspot = asyncio.create_task(join_phone_hotspot_on_drive(stopped))
  metered = asyncio.create_task(meter_wifi_for_bp_view(stopped))
  try:
    await serve(stopped)
  finally:
    stopped.set()
    await wifi
    await hotspot
    await metered


async def serve(stopped: asyncio.Event) -> None:
  while not stopped.is_set():
    onroad = pairing.drive_phase()
    if onroad is None:
      if not setup.enabled():
        break
      # A transient gap in manager's phase must not cost a full service restart.
      with suppress(TimeoutError):
        await asyncio.wait_for(stopped.wait(), .2)
      continue
    if onroad:
      PREVIEWS.clear()
    else:
      # A phone paired by an older version: the comma's UI reads the service UUID new pairings share from here
      with suppress(OSError), pairing.pairing_lock():
        bond.publish_service()
    identity = (pairing.active_grant() if not onroad else None) or bond.phones()
    if identity:
      try:
        await publish(identity, stopped, onroad)
        # Switch profiles immediately after the old session has closed. Back off on registration errors.
        if not stopped.is_set() and pairing.drive_phase() != onroad:
          continue
      except (DBusError, EOFError, InterfaceNotFoundError, OSError, RuntimeError):
        logger.warning("Companion BLE registration unavailable, retrying")
    with suppress(TimeoutError):
      await asyncio.wait_for(stopped.wait(), 1)


if __name__ == "__main__":
  asyncio.run(run())
