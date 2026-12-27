"""Authenticated, parked Companion commands over the pairing characteristic."""
from base64 import b64encode
from concurrent.futures import CancelledError, Future, ThreadPoolExecutor
from dataclasses import dataclass
import hmac
from ipaddress import ip_address
import json
from pathlib import Path
import secrets
import struct
from threading import Event
import time
from typing import TYPE_CHECKING, Any

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system.bluetooth import (bond, dbc_brand, dbc_lookup, diagnostic_tools, history, links, mount_level, pairing, repairs, route_power, setup,
                                      software_tools, terminal)
from bluepilot.system.bluetooth import first_boot
from bluepilot.system.companion_tailnet import tailnet

if TYPE_CHECKING:
  from bluepilot.backend.recording_removal import RemovalReview, RemovalResult

SESSION_REQUEST = b"BluePilot Companion v2 session\0"
RECONNECT_REQUEST = b"BluePilot Companion v2 reconnect\0"
# Pairing again (op 6, argument 1): the 16-byte HMAC of this, and the pairing session's nonce, under the phone's earlier
# secret for this comma. The comma forgets that earlier pairing, so a phone pairing again keeps one place, not two.
RETIRE_REQUEST = b"BluePilot Companion v2 retire\0"
COMMAND_KEY = b"BluePilot Companion v2 command\0"
RESPONSE_KEY = b"BluePilot Companion v2 response\0"
RESPONSE_AAD = b"BluePilot Companion v2"
ROUTE_QUERY_KEY = b"BluePilot Companion v2 route query\0"
ROUTE_QUERY_AAD = b"BluePilot Companion v2 route query"
MAX_ROUTE_QUERY = 2048
PHONE_HOTSPOT_KEY = b"BluePilot Companion v2 phone hotspot\0"
PHONE_HOTSPOT_AAD = b"BluePilot Companion v2 phone hotspot"
MAX_PHONE_HOTSPOT = 512
WIFI_KEY = b"BluePilot Companion v2 wifi\0"
WIFI_AAD = b"BluePilot Companion v2 wifi"
MAX_WIFI_CHANGE = 4096
IDLE_SECONDS = 180
# Queue an export of the comma's own onroad screen over the selected range (rendered from the full log).
ONROAD_EXPORT = 100
# The checkout's submodules (a document), and a sync of one (its 1-based place) or all (0) to the pinned commits.
SUBMODULES = 101
SUBMODULE_SYNC = 102
# The phone's name (UTF-8, in the command's data), shown on the comma's Companion panel.
PHONE_NAME = 103
MAPS, MAPS_SELECT, MAPS_REQUEST = 96, 97, 98
# The comma's screen over Wi-Fi: the media listener's address and proof key, and a screen grant (screen.py).
SCREEN_GRANT = 99
# A parked camera over Wi-Fi (parked_cameras.py): the argument is its place in PARKED_CAMERAS. CAMERA_START returns
# {"address", "key", "camera"} for the same WebRTC offer the live camera takes; CAMERA_STOP stops one, or all (255).
CAMERA_START, CAMERA_STOP = 104, 105
# The phone's own hotspot, for the comma to join while driving (phone_hotspot.py). PHONE_HOTSPOT reads its status
# (argument 0) or forgets it (1). A status with picker=true also supports listing recent names (2) and requesting
# a fresh scan (3). Neither action joins a network. A status with trial=true also supports trying the saved hotspot
# parked (phone_hotspot.Trial): 4 starts the trial or polls it and returns the join reply, 5 ends it, returning the
# comma to the Wi-Fi it was on, with {"restored"}. Both are refused on a session over Wi-Fi, which the join would cut.
# PHONE_HOTSPOT_SAVE starts a sealed save, its argument the sealed size, and PHONE_HOTSPOT_MORE continues it, as route
# searches do (48 and 49): AES-GCM under PHONE_HOTSPOT_KEY, its nonce the first command's sequence, over
# {"ssid", "password"}. The reply is the status, or {"error"}.
PHONE_HOTSPOT, PHONE_HOTSPOT_SAVE, PHONE_HOTSPOT_MORE = 107, 108, 109
# The comma's Wi-Fi (wifi.py). WIFI reads the networks in range and the saved ones (argument 0), or scans first (1).
# WIFI_CHANGE starts a sealed change, its argument the sealed size, and WIFI_MORE continues it, as PHONE_HOTSPOT_SAVE does:
# AES-GCM under WIFI_KEY, its nonce the first command's sequence. The reply is {"token", "state": "waiting", "seconds"}
# while the comma's screen asks the driver, or {"error", "code"}. WIFI_RESULT reads a change by its token, WIFI_CANCEL
# withdraws one still waiting. Changes are refused on a session over Wi-Fi.
WIFI, WIFI_CHANGE, WIFI_MORE, WIFI_RESULT, WIFI_CANCEL = 110, 111, 112, 113, 114
# Parked, on the selected route only. Seek counts frames in the list of playable minutes.
REPLAY_START, REPLAY_SEEK, REPLAY_CONTROL = 115, 116, 117
# Read fresh parked tilt (0) or release it (1). Two signed big-endian centidegrees, or a one-byte status.
MOUNT_LEVEL = 118
# Remote access over the owner's tailnet (bluepilot/system/companion_tailnet): read its status (0), turn it on (1),
# turn it off (2), or turn it off and sign the comma out of the tailnet (3). The reply is tailnet.document(), whose
# signInUrl adds the comma to whichever tailnet opens it first. Paired and parked.
TAILNET = 119
# The raw files of every pinned (Keep longer) recording, for the phone's iCloud copy: a page of the listing from an
# offset (0 lists them again), and a grant for one file by its position, sent in sealed chunks by the media listener
# (companion_route_files.py). Paired, parked and beside the car: not on a remote session.
PINNED_FILES, PINNED_FILE = 124, 125
# Original recording files on the open drive. A page starts at a segment ordinal.
# Each grant selects a segment ordinal (12 bits), file slot (4 bits) and 4 MiB part (8 bits).
ROUTE_FILES, ROUTE_PART = 129, 130
MODEL_SIZES = 131
CAN_DEFINITIONS = 132
MAP_TILES = 133
STEERING_DATABASE = 134  # the Steering Database card's view, read only (steering_database.py)
PARKED_CAMERAS = ("road", "wide", "driver")
# What a remote access session (Session.tailnet_host) may send: reading the comma, its drives, clips, exports and logs,
# and managing which drives it keeps. Everything else needs the phone beside the car, and a command added later stays
# that way until it is listed here: changes to what the comma or the car does next (settings, models, maps, software,
# repairs, device actions), a shell, the comma's radios, cameras and sensors, touching its screen, and forgetting the
# pairing, which only the comma's QR code undoes. The app grays these out on a remote session (bluepilot-companion).
REMOTE_COMMANDS = frozenset({
  4, 8, 9, 10, 11, 12,                                  # drive pages, device status, clips, document pages, display preferences
  14, 15, 16, 32, 54,                                   # clip downloads, trims and camera previews
  34, 35, 36, 37, 38, 39, 40, 41, 42, ONROAD_EXPORT,    # spans and exports
  43, 44, 45, 46, 56,                                   # the export list, export downloads and receipts
  17, 61,                                               # the settings catalog and values, read only
  19, 21, 22, 52, 53, MAPS, SUBMODULES, history.HISTORY,  # software, model, accelerator, support, map, submodule status, history
  STEERING_DATABASE,                                    # how the car was steered at its last start, read only
  28, 33, 72, 48, 49, 62, 63, 64, 65,                   # thumbnails, timing, search, logs and storage of a drive
  ROUTE_FILES, ROUTE_PART,                               # original camera files and logs
  50, 51, 66, 67,                                       # keeping drives, and removing one through its review
  *diagnostic_tools.READ_COMMANDS, diagnostic_tools.WIFI_GRANT,  # logs, health and params, read only, and their listener
  SCREEN_GRANT, PHONE_NAME, CAMERA_STOP, TAILNET,                 # look-only screen, phone name, stop cameras, remote access
})
# Commands a remote access session may send only with these arguments
REMOTE_ARGUMENTS = {
  0: (0,),                # display settings, read
  24: (0,),               # model status
  27: (0, 1),             # end the session, release the hotspot
  55: (0, 1),             # storage report, clear cached previews
  PHONE_HOTSPOT: (0, 2),  # phone hotspot status and its recent names
  WIFI: (0,),             # the comma's Wi-Fi, read
}
MAX_PAYLOAD = 496
DOCUMENT_LIMIT = 65_535
MEDIA_LEASE_SECONDS = 120
HOTSPOT_POLL_CAPABILITY = 1
STORAGE_CAPABILITY = 2
ROUTE_REFRESH_CAPABILITY = 4
TERMINAL_CAPABILITY = 8
TERMINAL_PTY_CAPABILITY = 16
DIAGNOSTICS_CAPABILITY = 32
SUBMODULES_CAPABILITY = 64
PHONE_NAME_CAPABILITY = 128
# The first capability byte is full; this second one is read only by apps that know it.
MAPS_CAPABILITY = 1
REPAIRS_CAPABILITY = 2  # the Software panel's repairs (repairs.py, commands 89 to 92)
SCREEN_CAPABILITY = 4  # the screen mirror: SCREEN_GRANT here, live.SCREEN_START while driving
PARKED_CAMERAS_CAPABILITY = 8  # CAMERA_START and CAMERA_STOP
LIVE_CAMERAS_CAPABILITY = 16  # live.py's camera ops take a camera: road, wide road or cabin while driving
# Bit 32 and command 106 are retired. Keep later capabilities at their original positions.
RETIRE_CAPABILITY = 64  # op 6 with argument 1 retires the pairing phone's earlier pairing (RETIRE_REQUEST)
PHONE_HOTSPOT_CAPABILITY = 128  # PHONE_HOTSPOT, PHONE_HOTSPOT_SAVE and PHONE_HOTSPOT_MORE here, live.PHONE_HOTSPOT_JOIN driving
# This third capability byte is read only by apps that know it.
WIFI_CAPABILITY = 1  # WIFI to WIFI_CANCEL
MOUNT_LEVEL_CAPABILITY = 2
TAILNET_CAPABILITY = 4  # TAILNET
HISTORY_CAPABILITY = 8  # Software History: history.HISTORY to history.HISTORY_CONFIRM
PINNED_FILES_CAPABILITY = 16  # PINNED_FILES and PINNED_FILE: pinned recordings' raw files, for the phone's iCloud copy
SOFTWARE_TOOLS_CAPABILITY = 32  # third byte, commands 126-128
MODEL_SIZES_CAPABILITY = 64  # third byte, local parked catalog size lookup
CAN_DEFINITIONS_CAPABILITY = 128  # local parked lookup by address and length
MAP_TILES_CAPABILITY = 1  # fourth capability byte, on the local Wi-Fi session only
STEERING_DATABASE_CAPABILITY = 2  # fourth byte, on every session: STEERING_DATABASE
WRITABLE_TERMINAL_CAPABILITY = 4  # fourth byte, nearby paired sessions only, terminal.OPEN_WRITABLE
MORE_CAPABILITIES = (WIFI_CAPABILITY | MOUNT_LEVEL_CAPABILITY | TAILNET_CAPABILITY | HISTORY_CAPABILITY |
                     PINNED_FILES_CAPABILITY | SOFTWARE_TOOLS_CAPABILITY | MODEL_SIZES_CAPABILITY | CAN_DEFINITIONS_CAPABILITY)
EXTENDED_CAPABILITIES = (MAPS_CAPABILITY | REPAIRS_CAPABILITY | SCREEN_CAPABILITY | PARKED_CAMERAS_CAPABILITY |
                         LIVE_CAMERAS_CAPABILITY | RETIRE_CAPABILITY | PHONE_HOTSPOT_CAPABILITY)
PARKED_CAPABILITIES = (HOTSPOT_POLL_CAPABILITY | STORAGE_CAPABILITY | ROUTE_REFRESH_CAPABILITY | DIAGNOSTICS_CAPABILITY |
                       SUBMODULES_CAPABILITY | PHONE_NAME_CAPABILITY)
SETTINGS = ("onroadBorder", "rainbowLines", "steeringWheelAnimation")
EXTRA_SETTINGS = (*SETTINGS, "seasonalTheme", "laneChangeAnimation")
# Catalog revision 2 (companion_settings.REVISION): 17 reads the panel index (argument 0) or one panel (its number),
# 61 the values, 60 arms one write. A write names the 24-bit handle in its argument and carries the 4-byte value.
SETTINGS_READS = (17, 61)
SETTINGS_WRITE = 73
SETTINGS_RESTORE = 74
SETTINGS_COLOR = 75
SETTINGS_TEXT = 76
SETTINGS_WRITES = (SETTINGS_WRITE, SETTINGS_RESTORE, SETTINGS_COLOR, SETTINGS_TEXT)
# What a remote access session may also send while the comma's Companion page allows settings changes from afar
# (tailnet.REMOTE_SETTINGS): the display settings, the display preferences, and the settings catalog's armed writes.
REMOTE_SETTINGS_COMMANDS = frozenset({*range(1, len(SETTINGS) + 1), 13, 60, *SETTINGS_WRITES})
FRAGMENT_OPERATIONS = (6, 48, 49, 70, PHONE_NAME, MAPS_SELECT, *SETTINGS_WRITES, PHONE_HOTSPOT_SAVE, PHONE_HOTSPOT_MORE, WIFI_CHANGE,
                       WIFI_MORE, history.HISTORY_ARM, CAN_DEFINITIONS)
CAMERAS = ("lq", "front", "wide", "driver")
SPAN_CAMERAS = {34: "lq", 37: "front", 38: "wide", 39: "driver"}
# Do not wake for background polls of ready exports (43) or pinned file listings (124).
# The actual downloads refresh the hold separately.
ROUTE_WORK = frozenset({
  4, 9, 10, 28, 33, 48, 49, 62, 72,                                     # catalog, telemetry, thumbnails and timing
  14, 15, 16, 32, *SPAN_CAMERAS, 35, 36, 41, 42, 44, 54, ONROAD_EXPORT,  # previews, downloads and exports
  50, 51, 63, 64, 65, 66, 67, PINNED_FILE, ROUTE_FILES, ROUTE_PART,       # retention, logs, storage and originals
  REPLAY_START, REPLAY_SEEK,
})
MODEL_COMMANDS = (22, 23, 24, 25, MODEL_SIZES)
ACCELERATOR_OVERVIEW = 52
TIMELINE_WORKER = ThreadPoolExecutor(max_workers=1, thread_name_prefix="companion-timeline")
STORAGE_WORKER = ThreadPoolExecutor(max_workers=1, thread_name_prefix="companion-route-storage")
REMOVAL_REVIEW_SECONDS = 60


@dataclass
class _PendingRemoval:
  token: int
  review: "RemovalReview"
  expires: float
  cancelled: Event | None = None
  future: "Future[RemovalResult] | None" = None


def _index_route_page(clips, cancelled):
  from bluepilot.backend.companion import clip_timing

  page = []
  for number, (path, cameras) in clips:
    if cancelled.is_set() or not pairing.parked():
      raise PermissionError("Park and keep the recording open to index its timeline")
    page.append({"number": number, **clip_timing(path, cameras)})
  return page


def _review_route_storage(route, expected, opened_external_volume, cancelled):
  from bluepilot.backend.companion import external_recording_root
  from bluepilot.backend.config import ROUTES_DIR
  from bluepilot.backend.recording_storage import review_storage

  def check():
    if cancelled.is_set() or not pairing.parked():
      raise PermissionError("Park and keep the recording open to check storage")

  return review_storage(ROUTES_DIR, external_recording_root(), route, expected, check, opened_external_volume=opened_external_volume)


def authenticate(grant, request, *, code_key=None):
  # A verified code exchange and the original QR grant use different proof keys for the same one-use window.
  secret = grant.secret if code_key is None else code_key
  if len(request) != 20:
    raise PermissionError("Invalid session proof")
  nonce, tag = request[:8], request[8:]
  expected = hmac.digest(secret, SESSION_REQUEST + nonce, "sha256")[:12]
  if not hmac.compare_digest(expected, tag):
    raise PermissionError("Invalid session proof")
  from bluepilot.system.bluetooth.service_params import ServiceParams

  with pairing.pairing_lock():
    if pairing.active_grant() != grant:
      raise PermissionError("Pairing code is no longer available")
    connection = Session(secret, nonce, ServiceParams(), enrollment=grant.service, early_enrollment=grant.first_boot)
    reply = connection.hello()
    pairing.PAIRING.unlink()
    return connection, reply


def is_session_proof(grant, request):
  if len(request) != 20:
    return False
  nonce, tag = request[:8], request[8:]
  expected = hmac.digest(grant.secret, SESSION_REQUEST + nonce, "sha256")[:12]
  return hmac.compare_digest(expected, tag)


def reconnect(candidates, challenge, request, *, over_wifi=False, tailnet_host=None):
  """A session for the saved phone whose secret made the proof. candidates is every saved phone (or one of them)."""
  if len(request) != 20 or not pairing.parked():
    raise PermissionError("Invalid reconnect proof")
  nonce, tag = request[:8], request[8:]
  transcript = challenge + nonce
  value = bond.prover(candidates, lambda secret: hmac.digest(secret, RECONNECT_REQUEST + transcript, "sha256")[:12], tag)
  if value is None or not bond.trusted(value):
    raise PermissionError("Invalid reconnect proof")
  from bluepilot.system.bluetooth.service_params import ServiceParams

  connection = Session(value.secret, transcript, ServiceParams(), trusted=value)
  connection.over_wifi = over_wifi
  connection.tailnet_host = tailnet_host
  return connection, connection.hello()


def remote_allowed(operation: int, argument: int) -> bool:
  """Whether a remote access session may send this command."""
  if operation in REMOTE_ARGUMENTS:
    return argument in REMOTE_ARGUMENTS[operation]
  return operation in REMOTE_COMMANDS


class Session:
  # Set on sessions a network carries (lan.py), the local Wi-Fi or the tailnet: they cannot change the comma's Wi-Fi.
  over_wifi = False
  # Set on remote access sessions (lan.py): the comma's tailnet address. Their media listeners bind loopback, where
  # tailscaled's userspace mode hands the phone's connections, and they get neither hotspot nor live cameras.
  tailnet_host: str | None = None

  def __init__(self, secret, nonce, params, enrollment=None, trusted=None, *, early_enrollment=False):
    self._params = params
    self._command_key = hmac.digest(secret, COMMAND_KEY + nonce, "sha256")
    self._cipher = AESGCM(hmac.digest(secret, RESPONSE_KEY + nonce, "sha256"))
    self._route_cipher = AESGCM(hmac.digest(secret, ROUTE_QUERY_KEY + nonce, "sha256"))
    self._hotspot_cipher = AESGCM(hmac.digest(secret, PHONE_HOTSPOT_KEY + nonce, "sha256"))
    self._hotspot_request = None
    self._wifi_cipher = AESGCM(hmac.digest(secret, WIFI_KEY + nonce, "sha256"))
    self._wifi_request = None
    self._sequence = 0
    self._closed = False
    self._map_copy = None
    self._routes = None
    self._pinned_files = None
    self._route_search = None
    self._route_request = None
    self._trim_start = None
    self._span_start = None
    self._export_id = None
    self._export_receipts: dict[int, tuple[int, float]] = {}
    self._next_export_receipt = 1
    self._settings_values: dict[int, tuple] = {}
    self._settings_revision = 0
    self._settings_guard_sequence = None
    # pairing.settings_writes() before this session's last settings read: another phone's write since makes it stale
    self._settings_seen = None
    self._settings_catalog = None
    self._models = None
    self._accelerator = None
    self._hotspot = None
    self._lan_media = None
    self._terminal = None
    self._diagnostics = None
    self._repairs = None
    self._software_tools = None
    self._history = None
    self._screen = None
    self._level = mount_level.MountLevel()
    self._parked_cameras: dict[str, Any] = {}
    self._model_refresh: dict[str, float] = {}
    self._can_definitions = dbc_lookup.Lookup()
    self._active_clips = {}
    self._active_route = None
    self._opened_external_volume = None
    self._timeline_job = None
    self._route_storage_job = None
    self._removal_review_job: tuple[Event, Future[RemovalReview]] | None = None
    self._pending_removal: _PendingRemoval | None = None
    self._next_removal_token = 1
    self._document = b""
    self._route_document = False
    self._enrollment = enrollment
    self._early_enrollment = early_enrollment
    self._nonce = nonce
    self._trusted = trusted
    self._revoked = False
    self.expires = time.monotonic() + IDLE_SECONDS

  def settings(self):
    from bluepilot.backend.companion import display_settings

    values = display_settings(self._params, True)["values"]
    return bytes([sum(int(values[key]) << index for index, key in enumerate(SETTINGS))])

  def hello(self):
    if first_boot.restricted(self._params):
      return self.reply(self.settings() + bytes([PHONE_NAME_CAPABILITY, RETIRE_CAPABILITY]))
    capabilities = PARKED_CAPABILITIES | (TERMINAL_CAPABILITY | TERMINAL_PTY_CAPABILITY if terminal.available() else 0)
    map_tiles = MAP_TILES_CAPABILITY if self.over_wifi and self.tailnet_host is None and self._trusted is not None else 0
    writable = WRITABLE_TERMINAL_CAPABILITY if capabilities & TERMINAL_PTY_CAPABILITY and self._trusted is not None and self.tailnet_host is None else 0
    return self.reply(self.settings() + bytes([capabilities, EXTENDED_CAPABILITIES, MORE_CAPABILITIES,
                                                STEERING_DATABASE_CAPABILITY | map_tiles | writable]))

  def _display_preferences(self, update=None):
    from bluepilot.backend.companion import display_settings, set_display_setting

    supported = EXTRA_SETTINGS if setup.read(setup.MODEL).rstrip("\x00") == "comma tizi" else EXTRA_SETTINGS[:-1]
    if update is not None:
      index, value = divmod(update, 2)
      if index >= len(supported) or not self._params.get_bool("IsOffroad"):
        raise PermissionError("Setting unavailable on this device")
      if not pairing.parked():
        raise PermissionError("Park the comma before editing display settings")
      set_display_setting(self._params, supported[index], bool(value))
    current = display_settings(self._params, True, supported)["values"]
    mask = (1 << len(supported)) - 1
    values = sum(int(current[key]) << index for index, key in enumerate(supported))
    return bytes([mask, values])

  @property
  def phone(self):
    """The saved phone this session is for, or None while pairing."""
    return self._trusted

  def credential_valid(self):
    return self._trusted is None or self._revoked or bond.trusted(self._trusted)

  def reply(self, data, *, limit=MAX_PAYLOAD):
    if len(data) > limit:
      raise ValueError("Response is too large for Bluetooth")
    return self._cipher.encrypt(self._sequence.to_bytes(12, "big"), data, RESPONSE_AAD)

  def _route_page(self, offset):
    from bluepilot.backend.companion import external_recording_root, recording_index
    from bluepilot.backend.config import ROUTES_DIR

    if self._routes is None or offset == 0:
      self._routes = recording_index(ROUTES_DIR, external=external_recording_root())
    page = []
    end = offset
    response = b'{"routes":[],"nextOffset":null,"thumbnails":true,"search":true}'
    for row in self._routes[offset:offset + 4]:
      candidate = [*page, {**row, "cameras": sorted(row["cameras"])}]
      next_offset = end + 1 if end + 1 < len(self._routes) else None
      encoded = json.dumps({"routes": candidate, "nextOffset": next_offset, "thumbnails": True, "search": True}, separators=(",", ":")).encode()
      if len(encoded) > MAX_PAYLOAD:
        if not page:
          raise ValueError("Route entry is too large for Bluetooth")
        break
      page, response = candidate, encoded
      end += 1
    return response

  def _phone_hotspot_save(self, sequence, operation, argument, fragment):
    """Assemble a sealed save as route searches are assembled, then save it. b"" until the last fragment."""
    from cryptography.exceptions import InvalidTag

    from bluepilot.system.bluetooth import phone_hotspot

    if self._trusted is None:
      raise PermissionError("Pair before saving a hotspot")
    if operation == PHONE_HOTSPOT_SAVE:
      self._hotspot_request = None
      if not 16 < argument <= MAX_PHONE_HOTSPOT:
        raise ValueError("Invalid hotspot size")
      self._hotspot_request = sequence, argument, bytearray()
    if self._hotspot_request is None:
      raise ValueError("Start a hotspot save before continuing")
    initial, size, sealed = self._hotspot_request
    remaining = size - len(sealed)
    if operation == PHONE_HOTSPOT_MORE:
      if fragment and argument:
        self._hotspot_request = None
        raise ValueError("Invalid hotspot fragment")
      if not fragment:
        fragment = argument.to_bytes(3, "big")[:remaining]
    if len(fragment) > remaining:
      self._hotspot_request = None
      raise ValueError("Invalid hotspot fragment")
    sealed.extend(fragment)
    if len(sealed) < size:
      return b""
    self._hotspot_request = None
    try:
      value = json.loads(self._hotspot_cipher.decrypt(initial.to_bytes(12, "big"), bytes(sealed), PHONE_HOTSPOT_AAD))
    except InvalidTag as error:
      raise ValueError("Invalid hotspot authentication") from error
    if not isinstance(value, dict) or set(value) != {"ssid", "password"}:
      raise ValueError("Invalid hotspot")
    with pairing.pairing_lock():
      if not self.credential_valid():
        raise PermissionError("Pair before saving a hotspot")
      try:
        return self._start_document(phone_hotspot.save(value["ssid"], value["password"]))
      except ValueError as error:
        return self._start_document({"error": str(error)})
      except (OSError, EOFError):
        return self._start_document({"error": "The comma could not save the hotspot in its Wi-Fi settings."})

  def _phone_hotspot(self, argument):
    from bluepilot.system.bluetooth import phone_hotspot

    if self._trusted is None:
      raise PermissionError("Pair before reading the hotspot")
    try:
      if argument == 2:
        return self._start_document(phone_hotspot.nearby())
      if argument == 3:
        return self._start_document(phone_hotspot.request_scan())
      if argument == 1:
        with pairing.pairing_lock():
          if not self.credential_valid():
            raise PermissionError("Pair before forgetting the hotspot")
          return self._start_document(phone_hotspot.forget())
      if argument in (4, 5):
        if self.over_wifi:
          return self._start_document({"error": "Try the hotspot over Bluetooth: joining it moves the comma off this Wi-Fi.",
                                       "code": "bluetooth_only"})
        if not self.credential_valid():
          raise PermissionError("Pair before trying the hotspot")
        if argument == 5:
          return self._start_document(phone_hotspot.TRIAL.end())
        return self._start_document(phone_hotspot.TRIAL.step(self.credential_valid))
      return self._start_document({**phone_hotspot.status(), "picker": True, "trial": True})
    except (OSError, EOFError):
      return self._start_document({"error": "The comma could not read its Wi-Fi settings."})

  def _wifi(self, operation, argument):
    from bluepilot.system.bluetooth import wifi

    if self._trusted is None:
      raise PermissionError("Pair before reading the comma's Wi-Fi")
    if operation == WIFI:
      return self._start_document(wifi.REQUESTS.read(self._trusted.id, self._params, scan=argument == 1))
    if operation == WIFI_RESULT:
      return self._start_document(wifi.REQUESTS.result(self._trusted.id, argument))
    return self._start_document(wifi.REQUESTS.cancel(self._trusted.id, argument))

  def _wifi_change(self, sequence, operation, argument, fragment):
    """Assemble a sealed change as a phone hotspot save is assembled, then ask the comma's screen. b"" until the last fragment."""
    from cryptography.exceptions import InvalidTag

    from bluepilot.system.bluetooth import wifi

    if self._trusted is None:
      raise PermissionError("Pair before changing the comma's Wi-Fi")
    if operation == WIFI_CHANGE:
      self._wifi_request = None
      if not 16 < argument <= MAX_WIFI_CHANGE:
        raise ValueError("Invalid Wi-Fi change size")
      self._wifi_request = sequence, argument, bytearray()
    if self._wifi_request is None:
      raise ValueError("Start a Wi-Fi change before continuing")
    initial, size, sealed = self._wifi_request
    remaining = size - len(sealed)
    if operation == WIFI_MORE:
      if fragment and argument:
        self._wifi_request = None
        raise ValueError("Invalid Wi-Fi fragment")
      if not fragment:
        fragment = argument.to_bytes(3, "big")[:remaining]
    if len(fragment) > remaining:
      self._wifi_request = None
      raise ValueError("Invalid Wi-Fi fragment")
    sealed.extend(fragment)
    if len(sealed) < size:
      return b""
    self._wifi_request = None
    try:
      value = json.loads(self._wifi_cipher.decrypt(initial.to_bytes(12, "big"), bytes(sealed), WIFI_AAD))
    except InvalidTag as error:
      raise ValueError("Invalid Wi-Fi change authentication") from error
    if self.over_wifi:
      return self._start_document({"error": "Change the comma's Wi-Fi over Bluetooth.", "code": "bluetooth_only"})
    if not self.credential_valid():
      raise PermissionError("Pair before changing the comma's Wi-Fi")
    try:
      return self._start_document(wifi.REQUESTS.submit(self._trusted.id, value, self._params))
    except ValueError as error:
      return self._start_document({"error": str(error) or "Invalid Wi-Fi change", "code": "invalid"})

  def _search_route_page(self, sequence, operation, argument, fragment):
    from cryptography.exceptions import InvalidTag

    from bluepilot.backend.companion import external_recording_root, recording_index
    from bluepilot.backend.companion_catalog import RouteSearch
    from bluepilot.backend.config import ROUTES_DIR

    if self._trusted is None:
      raise PermissionError("Pair before searching recordings")
    if operation == 48:
      self._route_request = None
      if not 16 < argument <= MAX_ROUTE_QUERY:
        raise ValueError("Invalid route search size")
      self._route_request = sequence, argument, bytearray()
    if self._route_request is None:
      raise ValueError("Start a route search before continuing")
    initial, size, sealed = self._route_request
    remaining = size - len(sealed)
    if operation == 49:
      if fragment and argument:
        self._route_request = None
        raise ValueError("Invalid route search fragment")
      if not fragment:
        fragment = argument.to_bytes(3, "big")[:remaining]
    if len(fragment) > remaining:
      self._route_request = None
      raise ValueError("Invalid route search fragment")
    sealed.extend(fragment)
    if len(sealed) < size:
      return b""
    self._route_request = None
    try:
      query = json.loads(self._route_cipher.decrypt(initial.to_bytes(12, "big"), bytes(sealed), ROUTE_QUERY_AAD))
    except InvalidTag as error:
      raise ValueError("Invalid route search authentication") from error
    if self._route_search is None:
      self._route_search = RouteSearch(self._routes if self._routes is not None else recording_index(ROUTES_DIR, external=external_recording_root()))
    matches, offset = self._route_search.matches(query)

    def encode(rows, next_offset):
      return json.dumps({"routes": rows, "nextOffset": next_offset, "total": len(matches), "thumbnails": True},
                        separators=(",", ":")).encode()

    rows = []
    response = encode(rows, None)
    for index in matches[offset:offset + 4]:
      candidate = [*rows, self._route_search.row(index)]
      end = offset + len(candidate)
      encoded = encode(candidate, end if end < len(matches) else None)
      if len(encoded) > MAX_PAYLOAD:
        if not rows:
          raise ValueError("Route entry is too large for Bluetooth")
        break
      rows, response = candidate, encoded
    return response

  def _route_name(self, index):
    from bluepilot.backend.companion_catalog import SEARCH_HANDLE_BASE

    if self._route_search is not None and index >= SEARCH_HANDLE_BASE:
      return self._route_search.name(index)
    if self._routes is None or index >= len(self._routes):
      raise ValueError("Route is not in the Bluetooth catalog")
    return self._routes[index]["baseName"]

  def _refresh_route_search(self):
    from bluepilot.backend.companion import external_recording_root, recording_index
    from bluepilot.backend.companion_catalog import RouteSearch
    from bluepilot.backend.config import ROUTES_DIR

    if self._trusted is None:
      raise PermissionError("Pair before refreshing recordings")
    routes = recording_index(ROUTES_DIR, external=external_recording_root())
    if self._route_search is None:
      self._route_search = RouteSearch(routes)
    else:
      self._route_search.refresh(routes)
    # The earlier numeric list indexes still refer to the previous op 4 page.
    return b""

  def _start_document(self, value, *, limit=DOCUMENT_LIMIT):
    self._document = b""
    body = json.dumps(value, separators=(",", ":"), allow_nan=False).encode()
    if len(body) > limit:
      raise ValueError("Bluetooth document exceeds the transfer limit")
    self._document = body
    return len(body).to_bytes(2, "big") + body[:MAX_PAYLOAD - 2]

  def _route_index(self, index):
    from bluepilot.backend.companion import cached_route_summary, comma_connect_url, external_recording_root, full_log, route_clips
    from bluepilot.backend.companion_download import full_resolution_available
    from bluepilot.backend.config import FFMPEG_BINARY, FFPROBE_BINARY, ROUTES_DIR
    from bluepilot.backend.recording_storage import volume_identity
    from bluepilot.system.recording_retention import is_prioritized

    self._trim_start = None
    self._span_start = None
    self._export_id = None
    self._cancel_route_timing()
    self._cancel_route_storage()
    self._cancel_route_removal()
    self._active_clips = {}
    self._active_route = None
    self._opened_external_volume = None
    name = self._route_name(index)
    external = external_recording_root()
    external_volume = volume_identity(external)
    clips = route_clips(ROUTES_DIR, name, external=external)
    if not clips:
      raise ValueError("Recording is no longer available")
    metric = self._params.get_bool("IsMetric")
    supports_clips = bool(FFMPEG_BINARY and FFPROBE_BINARY)
    camera_tracks = CAMERAS if supports_clips and full_resolution_available() else ["lq"] if supports_clips else []
    result = self._start_document({
      "route": name,
      **({"bpViewClips": [n for n, (p, cameras) in clips.items() if "lq" in cameras and full_log(p)]}
         if self._trusted is not None else {}),
      "clips": [{"number": number, "cameras": cameras, **(
        {"drivingOverlay": True} if supports_clips and "lq" in cameras and full_log(path) else {}
      )} for number, (path, cameras) in clips.items()],
      "metric": metric,
      "timeline": True,
      "activityTimeline": True,
      "routeMetrics": True,
      **({"logExport": True, "storageReview": True, "removalReview": True, "clipThumbnails": True,
          "routeArchive": 2} if self._trusted is not None else {}),
      "clipSpans": supports_clips,
      "exportJobs": supports_clips,
      "exportCameras": camera_tracks,
      "previewCameras": camera_tracks,
      **({"keepLonger": is_prioritized(name)} if self._trusted is not None else {}),
      # The page names this comma's dongle ID, so only a paired phone gets it.
      **({"connect": url} if self._trusted is not None and (url := comma_connect_url(self._params, name)) else {}),
      "details": cached_route_summary(name, clips, metric),
    })
    self._active_clips = clips
    self._active_route = name
    self._opened_external_volume = external_volume
    return result

  def _route_timing(self, offset):
    if not self._active_clips or offset >= len(self._active_clips):
      raise ValueError("Open a recording before reading its timeline")
    job = self._timeline_job
    if job is None or job[0] != offset:
      self._cancel_route_timing()
      cancelled = Event()
      requested = list(self._active_clips)[offset:offset + 6]
      clips = list(self._resolve_active_clips(requested).items())
      job = self._timeline_job = offset, cancelled, TIMELINE_WORKER.submit(_index_route_page, clips, cancelled)
    _, _, future = job
    if not future.done():
      return self._start_document({"route": self._active_route, "clips": [], "nextOffset": offset, "pending": True})
    try:
      page = future.result()
    except CancelledError as error:
      raise PermissionError("Recording timeline was closed") from error
    except (OSError, ValueError, RuntimeError):
      self._cancel_route_timing()
      raise
    end = offset + 6
    return self._start_document({"route": self._active_route, "clips": page, "nextOffset": end if end < len(self._active_clips) else None})

  def _cancel_route_timing(self):
    if self._timeline_job is not None:
      _, cancelled, future = self._timeline_job
      cancelled.set()
      future.cancel()
      self._timeline_job = None

  def _resolve_active_clips(self, numbers):
    from bluepilot.backend.companion import external_recording_root, recording_directory
    from bluepilot.backend.config import ROUTES_DIR

    external = external_recording_root()
    clips = {}
    for number in numbers:
      if number in self._active_clips:
        source, cameras = self._active_clips[number]
        if (path := recording_directory(ROUTES_DIR, source.name, external=external)) is not None:
          clips[number] = path, cameras
    return clips

  def _clip(self, selector):
    from bluepilot.backend.companion import clip_telemetry

    number, camera = selector >> 2, CAMERAS[selector & 3]
    if number not in self._active_clips:
      raise ValueError("Clip is not in the selected route")
    if (clip := self._resolve_active_clips([number]).get(number)) is None:
      raise ValueError("Clip is no longer available")
    return self._start_document(clip_telemetry(clip[0], camera))

  def _route_thumbnail(self, index):
    from bluepilot.backend.companion import external_recording_root, route_thumbnail
    from bluepilot.backend.config import ROUTES_DIR

    if self._trusted is None:
      raise PermissionError("Pair before requesting thumbnails")
    route = self._route_name(index)
    image = route_thumbnail(ROUTES_DIR, route, external=external_recording_root())
    return self._start_document({"route": route, "jpeg": b64encode(image).decode("ascii") if image else None})

  def _clip_thumbnail(self, number):
    from bluepilot.backend.companion import clip_thumbnail

    if not self._media_authorized():
      raise PermissionError("Park and pair before requesting clip thumbnails")
    clip = self._resolve_active_clips([number]).get(number)
    if clip is None:
      raise ValueError("Clip is no longer available")
    image = clip_thumbnail(clip[0])
    return self._start_document({"route": self._active_route, "clip": number, "jpeg": b64encode(image).decode("ascii") if image else None})

  def _route_log(self, number, kind=None):
    from bluepilot.backend.companion_download import LOG_NAMES, grant_clip, route_log

    if not self._media_authorized():
      raise PermissionError("Park and pair before exporting logs")
    clip = self._resolve_active_clips([number]).get(number)
    if clip is None or self._active_route is None:
      raise ValueError("Clip is no longer available")
    directory, _ = clip
    if kind is None:
      files = {name: log.metadata() for name in LOG_NAMES if (log := route_log(directory, name)) is not None}
      return self._start_document({"route": self._active_route, "clip": number, "files": files})
    log = route_log(directory, kind)
    if log is None:
      raise ValueError("Recording log unavailable")
    origin, proof_key = self._download_peer()
    if origin is None or proof_key is None:
      return self._start_document({"address": None})
    grant = grant_clip(directory, self._trusted, log)
    return self._start_document({"address": origin, "proofKey": proof_key.hex(), "route": self._active_route, "clip": number, **grant})

  def _route_originals(self, operation, argument):
    from bluepilot.backend.companion_download import ORIGINAL_NAMES, grant_clip, original_chunk, original_files

    if self._trusted is None or not self._media_authorized():
      raise PermissionError("Park and pair before downloading a route")
    numbers = list(self._active_clips)
    offset = argument if operation == ROUTE_FILES else argument >> 12
    if self._active_route is None or not 0 <= offset < len(numbers) <= 4096:
      raise ValueError("Open a recording before downloading its files")
    route = self._active_route
    if operation == ROUTE_FILES:
      page = numbers[offset:offset + 12]
      sources = self._resolve_active_clips(page)
      segments = []
      for number in page:
        if number not in sources:
          return self._start_document({"error": "A segment disappeared. Reopen this drive."})
        try:
          files = original_files(sources[number][0])
        except (ValueError, OSError):
          return self._start_document({"error": f"Check the original files in segment {number} on the comma."})
        segments.append({"number": number, "files": files})
      end = offset + len(page)
      return self._start_document({"route": route, "segments": segments, "nextOffset": end if end < len(numbers) else None})

    number, slot, part = numbers[offset], (argument >> 8) & 15, argument & 255
    if slot >= len(ORIGINAL_NAMES):
      raise ValueError("Invalid recording file")
    source = self._resolve_active_clips([number]).get(number)
    if source is None:
      return self._start_document({"error": "Recording unavailable"})
    try:
      chunk = original_chunk(source[0], ORIGINAL_NAMES[slot], part)
    except (ValueError, OSError):
      return self._start_document({"error": "Recording changed"})
    origin, proof_key = self._download_peer()
    if origin is None or proof_key is None:
      return self._start_document({"address": None})
    grant = grant_clip(source[0], self._trusted, chunk)
    if self._hotspot is not None and (seconds := self._hotspot.renew_download(origin)):
      grant["hotspotSeconds"] = seconds
    return self._start_document({"address": origin, "proofKey": proof_key.hex(), "route": route, "clip": number,
                                 "file": chunk.metadata(), "part": part, **grant})

  def _set_recording_retention(self, index, keep):
    from bluepilot.system.recording_retention import prioritize

    route = self._route_name(index)
    with pairing.pairing_lock():
      if not self._media_authorized() or not self._params.get_bool("IsOffroad"):
        raise PermissionError("Park and pair before changing recording priority")
      if route != self._active_route or not self._resolve_active_clips(self._active_clips):
        raise ValueError("Reopen this recording before changing its priority")
      return json.dumps({"route": route, "keepLonger": prioritize(route, keep)}, separators=(",", ":")).encode()

  def _pinned_files_page(self, offset):
    """A page of every raw file of every pinned recording. Offset 0 lists them again; PINNED_FILE grants by position
    in that listing, so a grant names a file the phone saw. Not on a remote session (REMOTE_COMMANDS): gigabytes don't
    go over a phone's cellular data."""
    from bluepilot.backend.companion_route_files import listing_page, pinned_files

    if not self._media_authorized() or not self._params.get_bool("IsOffroad"):
      raise PermissionError("Park and pair before copying pinned recordings")
    if offset == 0 or self._pinned_files is None:
      self._pinned_files = pinned_files()
    return self._start_document(listing_page(self._pinned_files, offset))

  def _pinned_file_grant(self, index):
    from bluepilot.backend.companion_route_files import grant_file

    if not self._media_authorized() or not self._params.get_bool("IsOffroad"):
      raise PermissionError("Park and pair before copying pinned recordings")
    if self._pinned_files is None or not 0 <= index < len(self._pinned_files):
      raise ValueError("List pinned recordings again")
    file = self._pinned_files[index]
    if file.current() != file:
      raise ValueError("The recording changed. List pinned recordings again")
    origin, proof_key = self._download_peer()
    if origin is None or proof_key is None:
      return self._start_document({"address": None})
    return self._start_document({"address": origin, "proofKey": proof_key.hex(), **grant_file(file, self._trusted)})

  def _route_storage(self, index):
    if not self._media_authorized() or not self._params.get_bool("IsOffroad"):
      raise PermissionError("Park and pair before checking recording storage")
    route = self._route_name(index)
    if route != self._active_route or not self._active_clips:
      raise ValueError("Reopen this recording before checking its storage")
    if self._route_storage_job is None:
      cancelled = Event()
      future = STORAGE_WORKER.submit(_review_route_storage, route, set(self._active_clips), self._opened_external_volume, cancelled)
      self._route_storage_job = cancelled, future
    _, future = self._route_storage_job
    if not future.done():
      return self._start_document({"route": route, "pending": True})
    self._route_storage_job = None
    return self._start_document(future.result())

  def _cancel_route_storage(self):
    if self._route_storage_job is not None:
      cancelled, future = self._route_storage_job
      cancelled.set()
      future.cancel()
      self._route_storage_job = None

  def _check_removal(self, cancelled=None):
    if (cancelled is not None and cancelled.is_set()) or not self._media_authorized() or not self._params.get_bool("IsOffroad"):
      raise PermissionError("Park and pair before removing a recording")

  def _prepare_removal(self, index):
    from bluepilot.backend.companion import external_recording_root
    from bluepilot.backend.config import ROUTES_DIR
    from bluepilot.backend.recording_removal import prepare_removal

    self._check_removal()
    route = self._route_name(index)
    if route != self._active_route or not self._active_clips:
      raise ValueError("Reopen this recording before reviewing removal")
    if self._pending_removal is not None and self._pending_removal.future is not None and not self._pending_removal.future.done():
      return self._start_document({"route": route, "error": "Recording removal is already in progress."})
    if self._removal_review_job is None:
      self._pending_removal = None
      cancelled = Event()
      future = STORAGE_WORKER.submit(prepare_removal, ROUTES_DIR, external_recording_root(), route, set(self._active_clips),
                                     lambda: self._check_removal(cancelled), opened_external_volume=self._opened_external_volume)
      self._removal_review_job = cancelled, future
    _, future = self._removal_review_job
    if not future.done():
      return self._start_document({"route": route, "pending": True})
    self._removal_review_job = None
    try:
      review = future.result()
    except BlockingIOError:
      return self._start_document({"route": route, "error": "Recording storage is busy. Try again."})
    except ValueError as error:
      return self._start_document({"route": route, "error": str(error)})
    except OSError:
      return self._start_document({"route": route, "error": "Could not verify recording storage. Reopen the drive and try again."})
    if self._next_removal_token >= 1 << 24:
      raise ValueError("Reconnect before reviewing another recording")
    token = self._next_removal_token
    self._next_removal_token += 1
    self._pending_removal = _PendingRemoval(token, review, time.monotonic() + REMOVAL_REVIEW_SECONDS)
    copies = [copy for volume in review.volumes for copy in volume.copies]
    return self._start_document({"route": route, "token": token, "segments": len({copy.number for copy in copies}),
                                 "copies": len(copies), "bytes": sum(copy.bytes for copy in copies), "expiresIn": REMOVAL_REVIEW_SECONDS})

  def _confirm_removal(self, token):
    from bluepilot.backend.companion import external_recording_root
    from bluepilot.backend.config import ROUTES_DIR
    from bluepilot.backend.recording_removal import remove_reviewed_recording

    self._check_removal()
    pending = self._pending_removal
    if pending is None or pending.token != token or pending.review.route != self._active_route:
      raise ValueError("Review the current recording before confirming removal")
    route = pending.review.route
    if pending.future is None:
      if time.monotonic() >= pending.expires:
        self._pending_removal = None
        return self._start_document({"route": route, "error": "The removal review expired. Review the drive again."})
      self._cancel_route_timing()
      self._cancel_route_storage()
      pending.cancelled = cancelled = Event()
      pending.future = STORAGE_WORKER.submit(remove_reviewed_recording, ROUTES_DIR, external_recording_root, pending.review,
                                             lambda: self._check_removal(cancelled))
    if not pending.future.done():
      return self._start_document({"route": route, "pending": True})
    try:
      result = pending.future.result()
    except BlockingIOError:
      return self._start_document({"route": route, "error": "Recording storage is busy. Review the drive and try again."})
    except ValueError as error:
      return self._start_document({"route": route, "error": str(error)})
    except OSError:
      return self._start_document({"route": route, "error": "Could not remove the reviewed recording. Reopen the drive and check its storage."})
    return self._start_document({"route": route, "removed": result.removed, "reviewed": result.reviewed})

  def _cancel_route_removal(self):
    if self._removal_review_job is not None:
      cancelled, future = self._removal_review_job
      cancelled.set()
      future.cancel()
      self._removal_review_job = None
    if self._pending_removal is not None:
      pending, self._pending_removal = self._pending_removal, None
      if pending.cancelled is not None:
        pending.cancelled.set()
      if pending.future is not None:
        pending.future.cancel()

  def close(self):
    self._closed = True
    self._map_copy = None
    links.drop(id(self))
    self.close_terminal()
    if self._diagnostics is not None:
      self._diagnostics.close()
    if self._screen is not None:
      self._screen.close()
      self._screen = None
    self._level.close()
    self._stop_parked_cameras()
    self._cancel_route_timing()
    self._cancel_route_storage()
    self._cancel_route_removal()
    self._stop_hotspot(wait=True)
    self._close_lan_media()

  def maintain_terminal(self):
    if self._terminal is not None:
      self._terminal.maintain()

  def terminal_active(self):
    return self._terminal is not None and self._terminal.state in (terminal.WAITING, terminal.RUNNING)

  def close_terminal(self):
    if self._terminal is not None:
      self._terminal.close()
      self._terminal = None

  def _stop_hotspot(self, wait=False):
    if self._hotspot is None:
      return True
    self._hotspot.cancel()
    if wait:
      self._hotspot.wait_for_stop(8)
    if self._hotspot.finished:
      self._hotspot = None
      return True
    return False

  def _close_lan_media(self):
    if self._lan_media is not None:
      self._lan_media.close()
      self._lan_media = None

  def network_expired(self):
    return self._lan_media is not None and self._lan_media.origin is None

  def close_expired_networks(self):
    if self.network_expired():
      self._close_lan_media()
    for name in [name for name, server in self._parked_cameras.items() if server.camera.expired]:
      self._stop_parked_cameras(name)

  def _media_authorized(self):
    return (self._trusted is not None and not self._revoked and pairing.parked()
            and time.monotonic() < self.expires and self.credential_valid())

  def _start_hotspot(self, polling=False):
    from bluepilot.system.bluetooth.hotspot import HotspotWorker

    if not self._media_authorized():
      raise PermissionError("Pair before starting the hotspot")
    if self.tailnet_host is not None:
      return b'{"error":"The comma\'s hotspot is for a phone beside it.","code":"remote_access"}'
    self.close_expired_networks()
    previous = self._hotspot
    if previous is not None:
      if previous.cancelled and not previous.finished:
        return b'{"pending":true}' if polling else b'{"error":"The comma is restoring its Wi-Fi connection."}'
      if previous.finished and (previous.cancelled or previous.activated):
        self._hotspot = None
    if self._hotspot is None:
      self._close_lan_media()
      self._hotspot = HotspotWorker(self._media_authorized, params=self._params)
    return json.dumps(self._hotspot.result if polling else self._hotspot.wait_for_start(20)).encode()

  def _download_peer(self):
    from bluepilot.backend.network.utils import get_wifi_ip
    from bluepilot.system.bluetooth.hotspot import WIFI_LEASE
    from bluepilot.system.bluetooth.media import MediaServer

    self.close_expired_networks()
    host = self.tailnet_host
    if host is not None:
      # Remote access: the phone reaches loopback at the comma's tailnet address (bluepilot/system/companion_tailnet)
      address = "127.0.0.1"
    else:
      if self._hotspot is not None and not self._hotspot.finished:
        origin = self._hotspot.origin
        return origin, self._hotspot.proof_key if origin else None
      if WIFI_LEASE.locked():
        return None, None
      address = get_wifi_ip()
      if address and not ip_address(address).is_private:
        address = None
    if self._lan_media is not None and self._lan_media.server_address[0] != address:
      self._close_lan_media()
    if not address:
      return None, None
    if self._lan_media is None:
      try:
        self._lan_media = MediaServer((address, 0), self._media_authorized, MEDIA_LEASE_SECONDS, secrets.token_bytes(32),
                                      host=host)
      except (OSError, RuntimeError):
        return None, None
    else:
      self._lan_media.renew(MEDIA_LEASE_SECONDS)
    return self._lan_media.origin, self._lan_media.proof_key

  def _tailnet(self, argument):
    if self._trusted is None or not self._params.get_bool("IsOffroad"):
      raise PermissionError("Pair and park the comma to set up remote access")
    if argument == 1:
      self._params.put_bool(tailnet.PARAM, True)
    elif argument in (2, 3):
      # Turning it off over remote access ends this session once the node stops.
      self._params.put_bool(tailnet.PARAM, False)
      if argument == 3:
        self._params.put_bool(tailnet.SIGN_OUT, True)
    from bluepilot.backend.companion_settings import REMOTE_REFUSED_KEYS, handle_for

    # The settings a remote session may never change, by handle, for the app to gray out
    return {**tailnet.document(self._params), "remoteRefused": sorted(handle_for(key) for key in REMOTE_REFUSED_KEYS)}

  def _screen_grant(self):
    from bluepilot.system.bluetooth.screen import ScreenGrant

    if not self._media_authorized():
      raise PermissionError("Pair before mirroring the screen")
    origin, proof_key = self._download_peer()
    if origin is None or proof_key is None:
      return {"address": None}
    if self._screen is None:
      # Parked, the phone may touch the screen too (screen_touch.py); _media_authorized holds only while parked. A remote
      # access session only watches, as a driving one does.
      self._screen = ScreenGrant(self._media_authorized, touch=self._media_authorized if self.tailnet_host is None else None)
    return {"address": origin, "proofKey": proof_key.hex(), **self._screen.credentials()}

  def _cameras_authorized(self):
    # The paired phone may already download every recording parked, cabin video included; watching needs no more.
    return self._media_authorized()

  def _start_replay(self, first):
    from bluepilot.backend.companion import full_log
    from bluepilot.system.bluetooth.route_replay import RouteReplay

    if not self._media_authorized() or not self._active_route or first not in self._active_clips:
      raise PermissionError("Open the recording while paired and parked")
    clips = {n: p for n, (p, cameras) in self._resolve_active_clips(self._active_clips).items()
             if "lq" in cameras and full_log(p)}
    if first not in clips:
      raise ValueError("This clip needs road video and a full log")
    return {**self._start_parked_camera("replay", RouteReplay(clips, first)), "route": self._active_route, "clips": list(clips)}

  def _start_parked_camera(self, name, replay=None):
    from bluepilot.backend.network.utils import get_wifi_ip
    from bluepilot.system.bluetooth import parked_cameras
    from bluepilot.system.bluetooth.camera import OFFER_SECONDS, CameraGrant
    from bluepilot.system.bluetooth.hotspot import ADDRESS as HOTSPOT_ADDRESS, WIFI_LEASE
    from bluepilot.system.bluetooth.media import MediaServer

    if not self._media_authorized():
      raise PermissionError("Pair before watching the cameras")
    if self.tailnet_host is not None:
      # WebRTC: the comma would send UDP to the phone's tailnet address, which only a kernel-mode node routes
      return {"error": "Live video needs the phone on the comma's Wi-Fi or hotspot.", "code": "remote_access"}
    self._stop_parked_cameras(name, release=False)
    self.close_expired_networks()
    if self._hotspot is not None and not self._hotspot.finished and self._hotspot.origin:
      # The phone joined the comma's own hotspot for downloads: the cameras come the same way.
      address = HOTSPOT_ADDRESS
    elif WIFI_LEASE.locked():
      return {"error": "The comma is restoring its Wi-Fi connection.", "code": "wifi_restoring"}
    else:
      address = get_wifi_ip()
      if not address or not ip_address(address).is_private:
        return {"error": "The comma has no shared Wi-Fi connection.", "code": "wifi_unavailable"}
    if replay is None and not parked_cameras.request():
      limit = parked_cameras.MAX_SECONDS // 60
      return {"error": f"The cameras stop after {limit} minutes parked. Start them again in a few seconds.",
              "code": "camera_time_limit"}
    asked = [time.monotonic()]

    def keep_running():
      # Called by the stream every tenth of a second; the manager needs a fresh ask every few seconds.
      now = time.monotonic()
      if now - asked[0] < 1:
        return True
      asked[0] = now
      return parked_cameras.request()

    if replay is not None:
      grant = CameraGrant(self._cameras_authorized, replay=replay)
    else:
      grant = CameraGrant(self._cameras_authorized, topic=parked_cameras.TOPICS[name], first_frame_seconds=20, tick=keep_running)
    try:
      server = MediaServer((address, 0), self._cameras_authorized, OFFER_SECONDS, camera=grant)
    except (OSError, RuntimeError):
      grant.close()
      return {"error": "The comma has no shared Wi-Fi connection.", "code": "wifi_unavailable"}
    self._parked_cameras[name] = server
    return {"address": server.origin, "key": grant.key.hex(), "camera": name}

  def _stop_parked_cameras(self, name=None, release=True):
    from bluepilot.system.bluetooth import parked_cameras

    for camera in list(self._parked_cameras) if name is None else [name]:
      server = self._parked_cameras.pop(camera, None)
      if server is not None:
        server.close()
    if release and not any(camera in self._parked_cameras for camera in PARKED_CAMERAS):
      parked_cameras.stop()

  def _download(self, number, bounds=None, overlay_units=None):
    from bluepilot.backend.companion_download import CameraPreview, ClipSpan, full_resolution_available, grant_clip

    camera = bounds.camera if isinstance(bounds, (ClipSpan, CameraPreview)) else "lq"
    clip = self._resolve_active_clips([number]).get(number) if self._media_authorized() else None
    if clip is None or camera not in clip[1]:
      raise ValueError("Camera recording unavailable")
    if isinstance(bounds, CameraPreview) and not full_resolution_available():
      raise ValueError("Camera previews are unavailable on this comma")
    origin, proof_key = self._download_peer()
    if not origin:
      return b'{"address":null}'
    grant = grant_clip(clip[0], self._trusted, bounds, overlay_units)
    if proof_key is not None:
      grant["proofKey"] = proof_key.hex()
    return json.dumps({"address": origin, **grant}, separators=(",", ":")).encode()

  def _settings_command(self, operation, argument, sequence, fragment=b""):
    from bluepilot.backend import companion_settings

    model = setup.read(setup.MODEL).rstrip("\x00")
    if operation in SETTINGS_WRITES:
      if operation != SETTINGS_TEXT and len(fragment) != 4:
        raise ValueError("Invalid settings write")
      if operation == SETTINGS_TEXT and len(fragment) > companion_settings.MAX_TEXT_BYTES:
        raise ValueError("Invalid settings write")
      value = int.from_bytes(fragment, "big", signed=True) if operation != SETTINGS_TEXT else 0
      with pairing.pairing_lock():
        if not pairing.parked() or not self.credential_valid() or self._trusted is None:
          raise PermissionError("Park and pair before editing device settings")
        catalog = companion_settings.build(self._params, model)
        if argument not in catalog.items:
          raise PermissionError(companion_settings.UNAVAILABLE)
        if self.tailnet_host is not None and catalog.items[argument].key in companion_settings.REMOTE_REFUSED_KEYS:
          raise PermissionError("Only with the phone near the comma")
        expected = self._settings_values.get(argument)
        # Stale when the setting changed since this session read it, or another session (another phone's) wrote any
        # setting since: the app reads the settings again before the driver chooses.
        if (sequence != self._settings_guard_sequence or expected is None or expected != catalog.item_state(argument)
            or self._settings_seen != pairing.settings_writes()):
          return self._start_document(None)
        self._settings_guard_sequence = None
        if operation == SETTINGS_COLOR:
          companion_settings.write_custom_color(self._params, model, argument, value, catalog=catalog)
        elif operation == SETTINGS_TEXT:
          companion_settings.write_text(self._params, model, argument, fragment, catalog=catalog)
        else:
          companion_settings.write(self._params, model, argument, value, restoring=operation == SETTINGS_RESTORE, catalog=catalog)
        pairing.count_settings_write()
    if operation == 17 and argument:
      # One panel of the catalog the index read built, so every panel matches the values it returned.
      catalog = self._settings_catalog or companion_settings.build(self._params, model)
      if argument > len(catalog.panels):
        raise ValueError("Unknown settings panel")
      return self._start_document(catalog.panel(argument - 1))
    self._settings_revision += 1
    # Read before the settings, so a write that lands while they are read makes them stale, not current
    self._settings_seen = pairing.settings_writes()
    catalog = companion_settings.build(self._params, model)
    rows = catalog.state()
    self._settings_values = {row[0]: (row[1], row[2]) for row in rows}
    if operation == 17:
      self._settings_catalog = catalog
      return self._start_document({**catalog.index(), "writeRevision": self._settings_revision})
    return self._start_document({"writeRevision": self._settings_revision, "values": rows, "blocks": catalog.blocks()})

  def _model_command(self, operation, argument):
    from bluepilot.system.bluetooth.models import ModelCatalog, SOURCES

    if self._trusted is None:
      raise PermissionError("Pair before managing models")
    if self._models is None:
      self._models = ModelCatalog(self._params)
    if operation == 22:
      offset, slot = divmod(argument, len(SOURCES))
      return self._start_document(self._models.page(SOURCES[slot], offset))
    if operation == 24 and argument == 0:
      return self._start_document(self._models.status())
    if operation == MODEL_SIZES:
      if self.tailnet_host is not None or not self._params.get_bool("IsOffroad") or argument >= len(SOURCES):
        raise PermissionError("Park near the comma to check model sizes")
      return self._start_document(self._models.sizes(SOURCES[argument]))
    with pairing.pairing_lock():
      def can_write():
        return pairing.parked() and self._params.get_bool("IsOffroad") and self.credential_valid()

      if operation == 23:
        self._models.select(argument, can_write)
      elif operation == 25 and argument < len(SOURCES):
        source = SOURCES[argument]
        now = time.monotonic()
        if now - self._model_refresh.get(source, -float("inf")) < 20:
          raise PermissionError("Wait for the comma to refresh its models")
        self._models.refresh(source, can_write)
        self._model_refresh[source] = now
      else:
        raise ValueError("Unknown model command")
    return b""

  def command(self, request):
    if (self._revoked or not pairing.parked() or not self.credential_valid() or time.monotonic() >= self.expires
        or not 20 <= len(request) <= 512):
      raise PermissionError("Bluetooth session unavailable")
    body, tag = request[:-12], request[-12:]
    expected = hmac.digest(self._command_key, body, "sha256")[:12]
    sequence, operation = struct.unpack(">IB", body[:5])
    if not hmac.compare_digest(tag, expected) or sequence <= self._sequence:
      raise PermissionError("Invalid Bluetooth command")
    argument = int.from_bytes(body[5:8], "big")
    if first_boot.restricted(self._params) and (self.over_wifi or operation not in (0, 6, 7, PHONE_NAME)):
      raise PermissionError("Finish setup on the comma")
    if self.tailnet_host is not None and not self._remote_allowed(operation, argument):
      raise PermissionError("Only with the phone near the comma")
    fragment = body[8:]
    if fragment and operation not in FRAGMENT_OPERATIONS:
      raise ValueError("Unexpected Bluetooth command data")

    reply_limit = MAX_PAYLOAD
    previous_document = self._document
    route_work = self._trusted is not None and operation in ROUTE_WORK
    if route_work:
      route_power.note()

    if operation == 0 and argument == 0:
      result = self.settings()
    elif 1 <= operation <= len(SETTINGS) and argument in (0, 1):
      from bluepilot.backend.companion import set_display_setting

      if not pairing.parked() or not self._params.get_bool("IsOffroad"):
        raise PermissionError("Park the comma before editing display settings")
      set_display_setting(self._params, SETTINGS[operation - 1], bool(argument))
      result = self.settings()
    elif operation == CAN_DEFINITIONS:
      if self._trusted is None or not self._params.get_bool("IsOffroad") or self.tailnet_host is not None:
        raise PermissionError("Pair locally and park before reading definitions")
      if not 6 <= len(fragment) <= 21:
        raise ValueError("Invalid CAN query")
      address, length = struct.unpack(">IB", fragment[:5])
      brand = dbc_brand.normalize(fragment[5:].decode("ascii"))
      if not brand or address > 0x1fffffff or not 1 <= length <= 64:
        raise ValueError("Invalid CAN query")
      result = self._can_definitions.page(address, argument, brand, frozenset({(address, length)}))
    elif operation == 4:
      result = self._route_page(argument)
    elif operation == 6 and len(fragment) == (16 if argument == 1 else 0) and argument in (0, 1) and self._enrollment is not None:
      if self._trusted is None:
        retire = None
        if argument == 1:
          def retire(saved):
            return bond.prover(saved, lambda secret: hmac.digest(secret, RETIRE_REQUEST + self._nonce, "sha256")[:16], fragment)
        self._trusted = bond.enroll(self._enrollment, retire=retire, during_first_boot=self._early_enrollment)
      result = json.dumps(self._trusted.payload()).encode()
    elif operation == 7 and argument == 0 and self._trusted is not None:
      bond.forget(self._trusted)
      self._revoked = True
      self.close()
      result = b""
    elif operation == 8 and argument == 0:
      from bluepilot.system.bluetooth.diagnostics import device_status

      result = self._start_document(device_status())
    elif operation == 9:
      result = self._route_index(argument)
    elif operation == 10:
      result = self._clip(argument)
    elif operation == 11 and 0 < argument < len(self._document):
      if self._route_document:
        route_power.note()
      result = self._document[argument:argument + MAX_PAYLOAD]
    elif operation == 12 and argument == 0:
      result = self._display_preferences()
    elif operation == 13:
      result = self._display_preferences(argument)
    elif operation == 14:
      result = self._download(argument)
    elif operation == 15:
      number, offset = argument >> 9, argument & 511
      self._trim_start = (number, offset) if number in self._active_clips else None
      if self._trim_start is None:
        raise ValueError("Clip is not in the selected route")
      result = b""
    elif operation in (16, 32) and self._trim_start is not None:
      from bluepilot.backend.companion_download import validate_range

      number, start = self._trim_start
      self._trim_start = None
      bounds = validate_range(start, argument)
      if operation == 32:
        units = "metric" if self._params.get_bool("IsMetric") else "imperial"
        result = self._download(number, bounds, units)
      else:
        result = self._download(number, bounds)
    elif operation in SPAN_CAMERAS:
      from bluepilot.backend.companion_download import full_resolution_available

      number, frame = divmod(argument, 2048)
      self._span_start = None
      if not self._media_authorized() or number not in self._active_clips:
        raise PermissionError("Pair and open a recording before trimming")
      camera = SPAN_CAMERAS[operation]
      if camera not in self._active_clips[number][1] or (camera != "lq" and not full_resolution_available()):
        raise ValueError("Camera export is unavailable")
      self._span_start = number, frame, camera
      result = b""
    elif operation == 40 and argument and self._media_authorized():
      self._export_id = argument
      result = b""
    elif operation in (35, 36, 41, 42, ONROAD_EXPORT) and self._span_start is not None:
      from bluepilot.backend.companion_download import MAX_SPAN_FILES, span_for_recording

      first, start, camera = self._span_start
      self._span_start = None
      export_id, self._export_id = self._export_id, None
      if not self._media_authorized():
        raise PermissionError("Park and pair before trimming recordings")
      overlay = operation in (36, 42)
      if (overlay or operation == ONROAD_EXPORT) and camera != "lq":
        raise ValueError("Driving overlay requires low-bandwidth road footage")
      last, end = divmod(argument, 2048)
      clips = self._resolve_active_clips(range(first, min(last + 1, first + MAX_SPAN_FILES)))
      units = ("metric" if self._params.get_bool("IsMetric") else "imperial") if overlay else None
      if operation in (41, 42, ONROAD_EXPORT):
        from bluepilot.backend.companion_exports import submit

        if export_id is None:
          raise ValueError("Select an export identifier first")
        try:
          bounds = span_for_recording(clips, first, start, last, end, camera)
          job = submit(export_id, bounds, clips[first][0], self._trusted, units,
                       render="onroad" if operation == ONROAD_EXPORT else None)
        except ValueError as error:
          job = {"error": str(error)}
        result = json.dumps(job, separators=(",", ":")).encode()
      else:
        bounds = span_for_recording(clips, first, start, last, end, camera)
        result = self._download(first, bounds, units)
    elif operation == 43 and argument == 0:
      from bluepilot.backend.companion_exports import list_exports

      document = list_exports(self._trusted)
      self._export_receipts.clear()
      for job in document["jobs"]:
        if job["state"] == "ready" and self._next_export_receipt < 1 << 24:
          handle = self._next_export_receipt
          self._next_export_receipt += 1
          self._export_receipts[handle] = job["id"], job["created"]
          job["receipt"] = handle
      result = self._start_document(document)
    elif operation == 44 and self._media_authorized():
      from bluepilot.backend.companion_download import grant_clip
      from bluepilot.backend.companion_exports import download_source

      clip = download_source(argument, self._trusted)
      origin, proof_key = self._download_peer()
      document = {"address": origin}
      if origin:
        document.update(grant_clip(Path(clip), self._trusted, export_id=argument))
        if proof_key is not None:
          document["proofKey"] = proof_key.hex()
      result = json.dumps(document, separators=(",", ":")).encode()
    elif operation in (45, 46):
      from bluepilot.backend.companion_exports import finish

      finish(argument, self._trusted, saved=operation == 46)
      result = b""
    elif operation == 56 and argument in self._export_receipts:
      from bluepilot.backend.companion_exports import finish

      job_id, created = self._export_receipts[argument]
      finish(job_id, self._trusted, saved=True, expected_created=created)
      result = b""
    elif (operation == 17 and argument < 256) or (operation == 61 and argument == 0) or operation in SETTINGS_WRITES:
      result = self._settings_command(operation, argument, sequence, fragment)
    elif operation == 60:
      armed = self._trusted is not None and 0 < argument == self._settings_revision
      self._settings_guard_sequence = sequence + 1 if armed else None
      result = bytes([armed])
    elif operation == 19 and argument == 0:
      from bluepilot.system.bluetooth.software import snapshot

      result = self._start_document(snapshot(self._params, self._trusted.service if self._trusted else None))
    elif operation == 20 and argument in (0, 1):
      from bluepilot.system.bluetooth.software import request_update

      with pairing.pairing_lock():
        if self._trusted is None or not self.credential_valid():
          raise PermissionError("Pair before requesting an update")
        request_update(self._params, argument, self._trusted.service)
      result = b""
    elif operation == PHONE_NAME and argument == 0:
      if self._trusted is None or not self.credential_valid() or len(fragment) > 4 * bond.MAX_PHONE_NAME:
        raise PermissionError("Pair before naming the phone")
      bond.set_phone_name(self._trusted, fragment)
      result = b""
    elif operation == MAP_TILES:
      from bluepilot.system.bluetooth import map_tiles

      if (not self.over_wifi or self.tailnet_host is not None or self._closed or
          not self._media_authorized() or not self._params.get_bool("IsOffroad")):
        raise PermissionError("Pair locally and park before reading maps")
      if argument == 0:
        self._map_copy = map_tiles.Copy(self._params)
      result = self._map_copy.read(argument) if self._map_copy is not None else b""
      if len(result) <= 1:
        self._map_copy = None
      if self._closed or not self._media_authorized() or not self._params.get_bool("IsOffroad"):
        self._map_copy = None
        raise PermissionError("Map copy stopped")
      reply_limit = map_tiles.MAX_REPLY
    elif operation == MAPS and argument == 0:
      from bluepilot.system.bluetooth.maps import snapshot

      if self._trusted is None:
        raise PermissionError("Pair before reading maps")
      result = self._start_document(snapshot(self._params))
    elif (operation == MAPS_SELECT and argument == 0) or (operation == MAPS_REQUEST and argument in (0, 1)):
      from bluepilot.system.bluetooth import maps

      with pairing.pairing_lock():
        if self._trusted is None or not self.credential_valid():
          raise PermissionError("Pair before changing maps")
        result = bytes([maps.select(self._params, fragment) if operation == MAPS_SELECT else maps.request(self._params, argument)])
    elif operation == SUBMODULES and argument == 0:
      from bluepilot.system.bluetooth.software import submodule_listing

      if self._trusted is None:
        raise PermissionError("Pair before reading submodules")
      result = self._start_document(submodule_listing())
    elif operation == SUBMODULE_SYNC and argument < 64:
      from bluepilot.system.bluetooth.software import sync_submodules

      with pairing.pairing_lock():
        if self._trusted is None or not self.credential_valid():
          raise PermissionError("Pair before syncing submodules")
      sync_submodules(self._params, argument)
      result = b""
    elif operation == 21 and argument == 0:
      from bluepilot.system.bluetooth.big_model import snapshot

      if self._trusted is None:
        raise PermissionError("Pair before reading accelerator diagnostics")
      result = self._start_document(snapshot(self._params))
    elif operation == STEERING_DATABASE and argument == 0:
      from bluepilot.system.bluetooth import steering_database

      if self._trusted is None:
        raise PermissionError("Pair before reading the steering database")
      result = self._start_document(steering_database.snapshot(self._params))
    elif operation in MODEL_COMMANDS:
      result = self._model_command(operation, argument)
    elif operation == 26 and argument in (0, 1):
      result = self._start_hotspot(polling=argument == 1)
    elif operation == 27 and argument == 0:
      self.close()
      result = b""
    elif operation == 27 and argument == 1:
      result = b'{}' if self._stop_hotspot() else b'{"pending":true}'
    elif operation == 28:
      result = self._route_thumbnail(argument)
    elif operation == 33:
      result = self._route_timing(argument)
    elif operation == 72:
      result = self._clip_thumbnail(argument)
    elif operation in (48, 49):
      result = self._search_route_page(sequence, operation, argument, fragment)
    elif operation == 62 and argument == 0:
      result = self._refresh_route_search()
    elif operation == 63:
      number, log_type = divmod(argument, 2)
      result = self._route_log(number, "rlog" if log_type else "qlog")
    elif operation == 64:
      result = self._route_log(argument)
    elif operation in (ROUTE_FILES, ROUTE_PART):
      result = self._route_originals(operation, argument)
    elif operation == 65:
      result = self._route_storage(argument)
    elif operation == 66:
      result = self._prepare_removal(argument)
    elif operation == 67:
      result = self._confirm_removal(argument)
    elif operation in terminal.COMMANDS:
      if not terminal.available() or not self._media_authorized() or not self._params.get_bool("IsOffroad"):
        self.close_terminal()
        raise PermissionError("Park and pair before using the terminal")
      if self._terminal is None:
        self._terminal = terminal.Terminal(lambda: self._media_authorized() and self._params.get_bool("IsOffroad"),
                                           identity=self._trusted)
      result = self._terminal.command(operation, argument, fragment)
    elif operation in software_tools.COMMANDS:
      if self._trusted is None or self.tailnet_host is not None:
        raise PermissionError("Pair nearby to manage software")
      if self._software_tools is None:
        self._software_tools = software_tools.Tools(self._params, self._media_authorized, self._trusted.service)
      result = self._start_document(self._software_tools.command(operation, argument))
    elif operation in repairs.COMMANDS:
      if self._trusted is None:
        raise PermissionError("Pair before repairing software")
      if self._repairs is None:
        self._repairs = repairs.Repairs(self._params, self._media_authorized)
      result = self._repairs.command(operation, argument, self._start_document)
    elif operation in history.COMMANDS:
      if self._trusted is None:
        raise PermissionError("Pair before using History")
      if self._history is None:
        self._history = history.History(self._params, self._media_authorized)
      result = self._history.command(operation, argument, fragment, self._start_document)
    elif operation == PINNED_FILES:
      result = self._pinned_files_page(argument)
    elif operation == PINNED_FILE:
      result = self._pinned_file_grant(argument)
    elif operation == TAILNET and argument in (0, 1, 2, 3):
      result = self._start_document(self._tailnet(argument))
    elif operation == MOUNT_LEVEL and argument in (0, 1):
      if self._trusted is None or not self._params.get_bool("IsOffroad"):
        raise PermissionError("Pair and park the comma to use the mounting level")
      if argument == 1:
        self._level.close()
        result = b""
      else:
        result = self._level.sample()
    elif operation == REPLAY_START:
      result = self._start_document(self._start_replay(argument))
    elif operation in (REPLAY_SEEK, REPLAY_CONTROL) and self._media_authorized():
      if operation == REPLAY_CONTROL and argument == 0:
        self._stop_parked_cameras("replay", release=False)
      else:
        server = self._parked_cameras.get("replay")
        if server is None or server.camera.expired:
          raise ValueError("No recording is playing")
        server.camera.replay.control(operation == REPLAY_SEEK, argument)
      result = b""
    elif operation == CAMERA_START and argument < len(PARKED_CAMERAS):
      result = self._start_document(self._start_parked_camera(PARKED_CAMERAS[argument]))
    elif operation == CAMERA_STOP and (argument < len(PARKED_CAMERAS) or argument == 255):
      self._stop_parked_cameras(None if argument == 255 else PARKED_CAMERAS[argument])
      result = b""
    elif operation == SCREEN_GRANT and argument == 0:
      result = self._start_document(self._screen_grant())
    elif operation == PHONE_HOTSPOT and argument in (0, 1, 2, 3, 4, 5):
      result = self._phone_hotspot(argument)
    elif operation in (PHONE_HOTSPOT_SAVE, PHONE_HOTSPOT_MORE):
      result = self._phone_hotspot_save(sequence, operation, argument, fragment)
    elif (operation == WIFI and argument in (0, 1)) or operation in (WIFI_RESULT, WIFI_CANCEL):
      result = self._wifi(operation, argument)
    elif operation in (WIFI_CHANGE, WIFI_MORE):
      result = self._wifi_change(sequence, operation, argument, fragment)
    elif operation in diagnostic_tools.COMMANDS:
      if self._trusted is None:
        raise PermissionError("Pair before reading diagnostics")
      if self._diagnostics is None:
        self._diagnostics = diagnostic_tools.DiagnosticTools(self._params, self._media_authorized, self._start_document, self._download_peer)
      result = self._diagnostics.command(operation, argument)
    elif operation in (50, 51):
      result = self._set_recording_retention(argument, keep=operation == 50)
    elif operation == ACCELERATOR_OVERVIEW and argument == 0:
      from bluepilot.system.bluetooth import accelerator

      if self._trusted is None:
        raise PermissionError("Pair before reading accelerator status")
      if self._accelerator is None:
        self._accelerator = accelerator.OverviewReader(self._params)
      result = self._start_document(self._accelerator.snapshot(), limit=accelerator.DOCUMENT_LIMIT)
    elif operation == 53 and argument == 0:
      from bluepilot.system.bluetooth.diagnostics import SUPPORT_LIMIT, support_report

      if self._trusted is None:
        raise PermissionError("Pair before collecting support details")
      result = self._start_document(support_report(self._params), limit=SUPPORT_LIMIT)
    elif operation == 54:
      from bluepilot.backend.companion_download import CameraPreview

      result = self._download(argument >> 2, CameraPreview(CAMERAS[argument & 3]))
    elif operation == 55 and argument in (0, 1):
      from bluepilot.system.bluetooth.storage import report

      if argument == 1 and not self._params.get_bool("IsOffroad"):
        raise PermissionError("Park the comma before clearing previews")
      result = self._start_document(report(self._trusted, clear_previews=argument == 1))
    else:
      raise ValueError("Unknown Bluetooth command")

    if not pairing.parked() or not self.credential_valid():
      if operation in (21, 22, 24):
        self._document = b""
      raise PermissionError("Bluetooth session unavailable")
    # Command 11 also pages settings and diagnostics. Intervening pings do not replace the document.
    if self._document is not previous_document:
      self._route_document = route_work
    self._sequence = sequence
    self.expires = time.monotonic() + (3 if operation == 7 else IDLE_SECONDS)
    if isinstance(phone := getattr(self._trusted, "id", None), str) and phone and not self._revoked and not self._closed:
      links.note(id(self), phone, links.TAILSCALE if self.tailnet_host else links.WIFI if self.over_wifi else links.BLUETOOTH)
    return self.reply(result, limit=reply_limit)

  def _remote_allowed(self, operation, argument):
    if remote_allowed(operation, argument):
      return True
    return operation in REMOTE_SETTINGS_COMMANDS and self._params.get_bool(tailnet.REMOTE_SETTINGS)
