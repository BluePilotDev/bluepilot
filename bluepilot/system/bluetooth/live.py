"""Driving snapshots, and the settings the comma applies while driving, for an already paired phone.

Op 0 returns the live permissions and hotspot support. Older phones ignore its payload. The profile hello stays v1.
Commands are fixed size: sequence, operation and a 3-byte argument, then a 12-byte tag. A settings write (ops 6 and 8)
adds the setting's 4-byte signed value. Ops 0-4: ping, snapshot and the live cameras: op 2 starts one and op 3 stops
one, their argument naming it (LIVE_CAMERAS: 0 road, 1 wide road, 2 cabin; 255 stops them all), and op 4 brings the
road camera over the comma's hotspot. The road camera is the low-res stream the comma records anyway; the wide road
and cabin cameras run the livestream encoder while a phone watches (parked_cameras.py). Apps send a camera other than
the road one only to a comma whose parked hello has session.LIVE_CAMERAS_CAPABILITY. Op 5 starts the settings document
(companion_settings.Catalog.onroad_document). Op 6 writes one setting after every check a parked write makes, except
parked, and starts a document of {"rows": [[handle, value, disabled reason], ...]} for every setting that may change
while driving, or {"error": reason}. Op 8 is the same write after the driver confirmed it: the comma refuses op 6 for a
setting marked confirm (companion_settings.CONFIRM_KEYS), so an app that does not ask cannot change one. Op 7 reads the
current document on from an offset; a document is framed as the parked session's are: a 2-byte length, then the JSON.
Op 9 opens a mirror of the comma's screen on its shared Wi-Fi (screen.py) and returns {"address", "proofKey", "token",
"key"} or {"error", "code"}; op 10 closes it. Apps learn the comma has them from the parked hello
(session.SCREEN_CAPABILITY).

If op 2 cannot use shared Wi-Fi, it returns wifi_unavailable without requesting a network switch.
Op 11 asks the comma to join the phone's own hotspot now (phone_hotspot.py), when the phone saved it parked; it returns
phone_hotspot.Joiner.request's reply and never waits on the radio. With a phone hotspot saved, op 4 is refused: the comma
starting its own hotspot would drop the phone's, and a phone whose Wi-Fi radio serves wireless CarPlay cannot join it. Apps
learn the comma has op 11 from the live ping or the parked hello (session.PHONE_HOTSPOT_CAPABILITY).

Op 12 is BP view's bookmark button (BOOKMARK); apps learn the comma has it from the live ping's "bookmark".

Ops 13 to 16 check readiness, poll, stop and begin read-only CAN discovery (can_discovery.py). Require the live
ping's "canDiscovery" revision 1. The worker separately requires Park, standstill and disengagement throughout.
Op 17 (canDefinitions: 1) reads installed DBC matches for the completed run. Its extra word is the page offset.
Op 18 (canTrace: 1) reads relative transition times of unique matches for this run and its vehicle digest.
Op 19 (canReplay: 1) checks the run's matched received header again for local playback on the phone.
Op 20 (canPassive: 1) observes a saved six-byte bus/ID/length header in Park. Op 21 rechecks that run.
Ops 22 and 23 (canEvents: 1) enable guided event detection and verify three saved periodic references on the same bus.

Ops 80 to 83 read the comma's logs while driving, as the parked session's Diagnostics do (diagnostic_tools.py, same
numbers): 80 the list of logs, 81 opens the log its argument indexes, 82 the next lines, 83 older ones. Read only, in
the parked session's Bluetooth-sized pages, each a document read on with op 7, and only with Live view while driving on.
Nothing else from Diagnostics (health, params, device actions) runs while driving. Apps learn the comma has them from
the live ping's "logs".
"""
import hmac
from ipaddress import IPv4Address
import json
import math
import secrets
import struct
import time

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system.bluetooth import bond, can_discovery, link_log, pairing, phone_bookmark, phone_hotspot, setup

DOMAIN = b"BluePilot Companion live v1"
CHALLENGE_VERSION = 1
STALE_MS = 500
SETTINGS_LIST, SETTINGS_WRITE, SETTINGS_PAGE, SETTINGS_WRITE_CONFIRMED = 5, 6, 7, 8
SETTINGS_WRITES = (SETTINGS_WRITE, SETTINGS_WRITE_CONFIRMED)
SCREEN_START, SCREEN_STOP = 9, 10
PHONE_HOTSPOT_JOIN = 11
# BP view's bookmark button: the comma's UI bookmarks this moment of the drive (phone_bookmark.py). Changes nothing the
# car does. Returns {"ok": true}, or {"error", "code"} when one came in the last phone_bookmark.MIN_GAP_SECONDS.
BOOKMARK = 12
# Logs while driving: diagnostic_tools.LOG_SOURCES, LOG_OPEN, LOG_FOLLOW and LOG_OLDER
LOG_SOURCES, LOG_OPEN, LOG_FOLLOW, LOG_OLDER = 80, 81, 82, 83
LOG_READS = (LOG_SOURCES, LOG_OPEN, LOG_FOLLOW, LOG_OLDER)
CAMERA_START, CAMERA_STOP, CAMERA_HOTSPOT = 2, 3, 4
LIVE_CAMERAS = ("road", "wide", "driver")
ALL_CAMERAS = 255
OPERATIONS = (0, 1, 2, 3, 4, SETTINGS_LIST, SETTINGS_WRITE, SETTINGS_PAGE, SETTINGS_WRITE_CONFIRMED, SCREEN_START, SCREEN_STOP,
              PHONE_HOTSPOT_JOIN, BOOKMARK, *LOG_READS, *can_discovery.OPERATIONS)
MAX_REPLY = 496  # one Bluetooth reply, less the AES-GCM tag
DOCUMENT_LIMIT = 60_000  # the 2-byte length in front of a document
WRITE_INTERVAL = .25
IDLE_SECONDS = 180
SERVICES = ["carState", "selfdriveState", "modelV2", "radarState", "carStateBP"]
DISTANCES = (5, 10, 15, 20, 30, 45, 60, 80)


def challenge() -> bytes:
  return bytes([CHALLENGE_VERSION]) + secrets.token_bytes(16)


def _bounded(value, minimum, maximum, scale=1):
  return round(value * scale) if math.isfinite(value) and minimum <= value <= maximum else None


def _lateral_samples(line):
  # Share a fixed forward grid. Gaps and the end of the observed line stay empty.
  pairs = list(zip(line.x, line.y, strict=False))
  values = []
  cursor = 0
  for forward in DISTANCES:
    while cursor + 1 < len(pairs) and (not math.isfinite(pairs[cursor + 1][0]) or pairs[cursor + 1][0] < forward):
      cursor += 1
    if cursor + 1 < len(pairs):
      x0, y0 = pairs[cursor]
      x1, y1 = pairs[cursor + 1]
      if x0 <= forward <= x1 and x1 > x0 and math.isfinite(y0) and math.isfinite(y1):
        values.append(_bounded(y0 + (y1 - y0) * (forward - x0) / (x1 - x0), -100, 100, 100))
        continue
    values.append(None)
  return values


def snapshot(sm, now_ms, sequence, metric):
  """Encode bounded fields with the original publisher's age in milliseconds."""
  data = {"v": 1, "q": sequence, "t": now_ms, "m": metric}

  def age(service):
    value = now_ms - sm.logMonoTime[service] // 1_000_000
    return value if sm.seen[service] and sm.valid[service] and sm.alive[service] and 0 <= value < STALE_MS else None

  if (elapsed := age("carState")) is not None:
    car = sm["carState"]
    data["c"] = [elapsed, _bounded(car.vEgo, -30, 120, 100),
                 _bounded(car.vCruiseCluster, .01, 254.99, 10)]
  if (elapsed := age("selfdriveState")) is not None:
    state = sm["selfdriveState"]
    data["s"] = [elapsed, 2 if state.active else 1 if state.enabled else 0]
  if (elapsed := age("modelV2")) is not None:
    model = sm["modelV2"]
    lanes = [_lateral_samples(model.laneLines[i]) if len(model.laneLines) > i and
             len(model.laneLineProbs) > i and model.laneLineProbs[i] >= .35 else None for i in (1, 2)]
    data["r"] = [elapsed, _lateral_samples(model.position), *lanes]
  if (elapsed := age("radarState")) is not None:
    lead = sm["radarState"].leadOne
    # Radar lateral position uses the opposite sign to model space.
    if lead.present and (distance := _bounded(lead.dRel, 0, 250, 10)) is not None:
      data["l"] = [elapsed, distance, _bounded(-lead.yRel, -30, 30, 100)]
  if (elapsed := age("carStateBP")) is not None:
    battery = sm["carStateBP"].hybridBattery
    if battery.dataAvailable and (charge := _bounded(battery.socActual, 0, 100)) is not None:
      data["b"] = [elapsed, charge]
  encoded = json.dumps(data, separators=(",", ":"), allow_nan=False).encode()
  if len(encoded) > 496:
    raise ValueError("Live snapshot exceeds one Bluetooth reply")
  return encoded


class LiveSession:
  def __init__(self, identity, transcript):
    self.identity = identity
    self._key = hmac.digest(identity.secret, DOMAIN + b" command\0" + transcript, "sha256")
    self._cipher = AESGCM(hmac.digest(identity.secret, DOMAIN + b" response\0" + transcript, "sha256"))
    self._sequence = 0
    self._streams = None
    self._last_sample = -math.inf
    self._metric = False
    self._camera_servers = {}
    self._camera_hotspot = None
    self._screen_server = None
    self._screen = None
    self._document = b""
    self._last_write = -math.inf
    self._last_join_state = None
    self._last_bookmark = -math.inf
    self._discovery = can_discovery.Discovery(self._live_authorized)
    self._logs = None
    self.expires = time.monotonic() + IDLE_SECONDS

  def credential_valid(self):
    return pairing.onroad() and bond.trusted(self.identity)

  def _reply(self, body):
    return self._cipher.encrypt(self._sequence.to_bytes(12, "big"), body, DOMAIN)

  def command(self, request):
    now = time.monotonic()
    if now >= self.expires or len(request) not in (20, 24, 26, 41) or not self.credential_valid():
      raise PermissionError("Live Bluetooth session unavailable")
    body, tag = request[:-12], request[-12:]
    sequence, word = struct.unpack(">II", body[:8])
    operation, argument, data = word >> 24, word & 0xFFFFFF, body[8:]
    takes_argument = operation in (*SETTINGS_WRITES, SETTINGS_PAGE, CAMERA_START, CAMERA_STOP, LOG_OPEN, *can_discovery.OPERATIONS)
    data_size = 4 if operation in (*SETTINGS_WRITES, can_discovery.DEFINITIONS) else 0
    if operation in (can_discovery.PASSIVE, can_discovery.PASSIVE_EVENT):
      data_size = 21 if operation == can_discovery.PASSIVE_EVENT else 6
    if (not hmac.compare_digest(tag, hmac.digest(self._key, body, "sha256")[:12]) or sequence <= self._sequence
        or operation not in OPERATIONS or (argument and not takes_argument)
        or len(data) != data_size
        or (operation == CAMERA_START and argument >= len(LIVE_CAMERAS))
        or (operation == CAMERA_STOP and argument >= len(LIVE_CAMERAS) and argument != ALL_CAMERAS)):
      raise PermissionError("Invalid live Bluetooth command")

    result = b""
    if operation == 0:
      enabled = setup.live_preview_enabled()
      profile = {"v": 1, "livePreview": enabled, "cameraPreview": enabled and setup.camera_preview_enabled(), "phoneHotspot": enabled,
                 "bookmark": enabled, "logs": enabled}
      if enabled:
        profile["canDiscovery"] = 1
        profile["canDefinitions"] = 1
        profile["canTrace"] = 1
        profile["canReplay"] = 1
        profile["canPassive"] = 1
        profile["canEvents"] = 1
        # BP view gets video and overlays together, without the road model's separate telemetry poll.
        profile["metric"] = setup.read(pairing.PARAMS / "IsMetric") == "1"
      result = json.dumps(profile, separators=(",", ":")).encode()
    elif operation == can_discovery.DEFINITIONS:
      result = self._discovery.definitions(argument, int.from_bytes(data, "big"))
    elif operation in can_discovery.OPERATIONS:
      result = self._discovery.command(operation, argument, data)
    elif operation in (1, SCREEN_START, PHONE_HOTSPOT_JOIN, BOOKMARK) and not setup.live_preview_enabled():
      self._streams = None
      result = b'{"error":"Live view while driving is off on this comma.","code":"live_disabled"}'
    elif operation in (SETTINGS_LIST, SETTINGS_PAGE, *SETTINGS_WRITES, *LOG_READS) and not setup.live_preview_enabled():
      # Keeping a paired radio up must not expand access to the driving controls.
      raise PermissionError("Live view while driving is off")
    elif operation == 1:
      if now - self._last_sample < .075:
        raise PermissionError("Live snapshot requested too soon")
      if self._streams is None:
        from openpilot.cereal import messaging
        from openpilot.common.params import Params

        self._streams = messaging.SubMaster(SERVICES, frequency=10)
        self._metric = Params().get_bool("IsMetric")
      self._streams.update(0)
      result = snapshot(self._streams, time.monotonic_ns() // 1_000_000, sequence, self._metric)
      self._last_sample = now
    elif operation in (CAMERA_START, CAMERA_HOTSPOT) and not setup.camera_preview_enabled():
      result = b'{"error":"Live cameras are off on this comma.","code":"camera_disabled"}'
    elif operation == CAMERA_START:
      result = self._start_camera(LIVE_CAMERAS[argument])
    elif operation == CAMERA_STOP:
      self._stop_camera(None if argument == ALL_CAMERAS else LIVE_CAMERAS[argument])
    elif operation == CAMERA_HOTSPOT and phone_hotspot.configured():
      link_log.note("live: refused the comma's own hotspot, a phone hotspot is saved")
      result = json.dumps({"error": "This comma joins your phone's hotspot instead of starting its own.",
                           "code": "phone_hotspot"}, separators=(",", ":")).encode()
    elif operation == CAMERA_HOTSPOT:
      result = self._poll_camera_hotspot()
    elif operation == PHONE_HOTSPOT_JOIN:
      result = self._join_phone_hotspot()
    elif operation == BOOKMARK:
      result = self._bookmark(now)
    elif operation == SCREEN_START:
      result = self._start_screen()
    elif operation == SCREEN_STOP:
      self._stop_screen()
    elif operation == SETTINGS_LIST:
      result = self._start_document(self._catalog().onroad_document())
    elif operation == SETTINGS_PAGE:
      if not 0 < argument < len(self._document):
        raise PermissionError("Invalid live settings page")
      result = self._document[argument:argument + MAX_REPLY]
    elif operation in LOG_READS:
      result = self._start_document(self._read_log(operation, argument))
    elif operation in SETTINGS_WRITES:
      result = self._write_setting(argument, int.from_bytes(data, "big", signed=True), now,
                                   confirmed=operation == SETTINGS_WRITE_CONFIRMED)
    if not self.credential_valid():
      raise PermissionError("Live Bluetooth session unavailable")
    self._sequence = sequence
    self.expires = now + IDLE_SECONDS
    return self._reply(result)

  def _bookmark(self, now):
    if now - self._last_bookmark < phone_bookmark.MIN_GAP_SECONDS:
      return b'{"error":"Bookmarked a moment ago.","code":"too_soon"}'
    if not phone_bookmark.request():
      return b'{"error":"The comma could not bookmark.","code":"failed"}'
    self._last_bookmark = now
    link_log.note("live: bookmark from BP view")
    return b'{"ok":true}'

  def _read_log(self, operation, argument):
    if self._logs is None:
      from openpilot.common.params import Params

      from bluepilot.system.bluetooth.diagnostic_tools import LogSession
      from bluepilot.system.bluetooth.log_redaction import device_identifiers

      self._logs = LogSession(device_identifiers(Params()))
    if operation == LOG_SOURCES:
      return self._logs.catalog()
    if operation == LOG_OPEN:
      return self._logs.open(argument, "ble")
    if operation == LOG_FOLLOW:
      return self._logs.follow("ble")
    return self._logs.older("ble")

  def _catalog(self):
    from openpilot.common.params import Params

    from bluepilot.backend import companion_settings

    return companion_settings.build(Params(), setup.read(setup.MODEL).rstrip("\x00"))

  def _start_document(self, value):
    body = json.dumps(value, separators=(",", ":"), allow_nan=False).encode()
    if len(body) > DOCUMENT_LIMIT:
      raise ValueError("Live document exceeds the transfer limit")
    self._document = body
    return len(body).to_bytes(2, "big") + body[:MAX_REPLY - 2]

  def _write_setting(self, handle, wire, now, confirmed=False):
    """The first page of the new state of every setting that may change while driving, or of {"error": reason}."""
    from openpilot.common.params import Params

    from bluepilot.backend import companion_settings

    if now - self._last_write < WRITE_INTERVAL:
      raise PermissionError("Settings changed too quickly")
    self._last_write = now
    params = Params()
    model = setup.read(setup.MODEL).rstrip("\x00")
    try:
      with pairing.pairing_lock():
        if not self.credential_valid() or not setup.live_preview_enabled():
          raise PermissionError("Live Bluetooth session unavailable")
        companion_settings.write(params, model, handle, wire, confirmed=confirmed)
        pairing.count_settings_write()
    except (PermissionError, ValueError) as error:
      if not self.credential_valid():
        raise
      return self._start_document({"error": str(error)})
    catalog = companion_settings.build(params, model)
    return self._start_document({"rows": catalog.onroad_state(), "blocks": catalog.blocks(onroad=True)})

  def release_idle_streams(self):
    if self._streams is not None and time.monotonic() - self._last_sample > 1:
      self._streams = None
    for name, server in list(self._camera_servers.items()):
      if server.camera.expired:
        self._stop_camera(name)
    if self._screen_server is not None and self._screen_server.origin is None:
      self._stop_screen()

  def _camera_authorized(self):
    return time.monotonic() < self.expires and self.credential_valid() and setup.camera_preview_enabled()

  def _start_camera(self, name):
    from bluepilot.backend.network.utils import get_wifi_ip
    from bluepilot.system.bluetooth import parked_cameras
    from bluepilot.system.bluetooth.camera import CameraGrant, OFFER_SECONDS
    from bluepilot.system.bluetooth.hotspot import WIFI_LEASE
    from bluepilot.system.bluetooth.media import MediaServer

    self._stop_camera(name, release=False)
    if WIFI_LEASE.locked() or (self._camera_hotspot is not None and not self._camera_hotspot.finished):
      return b'{"error":"The comma is restoring its Wi-Fi connection.","code":"wifi_restoring"}'
    if name == "road":
      grant = CameraGrant(self._camera_authorized)
    else:
      # The livestream encoder runs while this keeps asking (parked_cameras.wanted); it takes a few seconds to start.
      parked_cameras.request(limited=False)
      asked = [time.monotonic()]

      def keep_running():
        now = time.monotonic()
        if now - asked[0] >= 1:
          asked[0] = now
          parked_cameras.request(limited=False)
        return True

      grant = CameraGrant(self._camera_authorized, topic=parked_cameras.TOPICS[name], first_frame_seconds=20,
                          tick=keep_running)
    try:
      address = IPv4Address(get_wifi_ip() or "0.0.0.0")
      if not address.is_private or address.is_loopback or address.is_unspecified or address.is_link_local:
        raise OSError("No local Wi-Fi")
      proof_key = secrets.token_bytes(32)
      server = MediaServer((str(address), 0), self._camera_authorized, OFFER_SECONDS, proof_key=proof_key, camera=grant)
    except (OSError, ValueError, RuntimeError) as error:
      grant.close()
      self._release_cameras()
      # Only op 11 requests a switch. A shared-network probe can fail while the phone is keeping its current Wi-Fi.
      link_log.note(f"live: {name} camera, no Wi-Fi address ({error})")
      return b'{"error":"The comma has no shared Wi-Fi connection.","code":"wifi_unavailable"}'
    self._camera_servers[name] = server
    link_log.note(f"live: {name} camera granted on {server.origin}")
    return json.dumps({"address": server.origin, "key": grant.key.hex(), "proofKey": proof_key.hex(), "camera": name},
                      separators=(",", ":")).encode()

  def _live_authorized(self):
    return time.monotonic() < self.expires and self.credential_valid() and setup.live_preview_enabled()

  def _start_screen(self):
    from bluepilot.backend.network.utils import get_wifi_ip
    from bluepilot.system.bluetooth.hotspot import WIFI_LEASE
    from bluepilot.system.bluetooth.media import MediaServer
    from bluepilot.system.bluetooth.screen import LEASE_SECONDS, ScreenGrant

    if self._screen_server is not None and self._screen_server.origin is not None and self._screen is not None:
      self._screen_server.renew(LEASE_SECONDS)
      return self._screen_reply()
    self._stop_screen()
    if WIFI_LEASE.locked():
      return b'{"error":"The comma is restoring its Wi-Fi connection.","code":"wifi_restoring"}'
    try:
      address = IPv4Address(get_wifi_ip() or "0.0.0.0")
      if not address.is_private or address.is_loopback or address.is_unspecified or address.is_link_local:
        raise OSError("No local Wi-Fi")
      self._screen_server = MediaServer((str(address), 0), self._live_authorized, LEASE_SECONDS, secrets.token_bytes(32),
                                        screen_only=True)
    except (OSError, ValueError, RuntimeError):
      return b'{"error":"The comma has no shared Wi-Fi connection.","code":"wifi_unavailable"}'
    self._screen = ScreenGrant(self._live_authorized)
    return self._screen_reply()

  def _screen_reply(self):
    server, grant = self._screen_server, self._screen
    assert server is not None and server.proof_key is not None and grant is not None
    return json.dumps({"address": server.origin, "proofKey": server.proof_key.hex(), **grant.credentials()},
                      separators=(",", ":")).encode()

  def _stop_screen(self):
    if self._screen is not None:
      self._screen.close()
      self._screen = None
    if self._screen_server is not None:
      self._screen_server.close()
      self._screen_server = None

  def _stop_camera(self, name=None, release=True):
    if name in (None, "road") and self._camera_hotspot is not None:
      self._camera_hotspot.cancel()
    for camera in list(self._camera_servers) if name is None else [name]:
      server = self._camera_servers.pop(camera, None)
      if server is not None:
        server.close()
    if release:
      self._release_cameras()

  def _release_cameras(self):
    """Lets the livestream encoder stop once no wide road or cabin stream is left."""
    from bluepilot.system.bluetooth import parked_cameras

    if not any(name != "road" for name in self._camera_servers):
      parked_cameras.stop()

  def _join_phone_hotspot(self):
    reply = phone_hotspot.JOINER.request("phone", self._live_authorized)
    state = reply.get("state", reply.get("code"))
    if state != self._last_join_state:
      link_log.note(f"live: phone asked to join its hotspot: {state}")
      self._last_join_state = state
    return json.dumps(reply, separators=(",", ":")).encode()

  def _poll_camera_hotspot(self):
    from bluepilot.system.bluetooth.hotspot import HotspotWorker

    previous = self._camera_hotspot
    if previous is not None and previous.cancelled and not previous.finished:
      return b'{"pending":true}'
    if previous is None or previous.cancelled:
      road = self._camera_servers.pop("road", None)
      if road is not None:
        road.close()
      previous = self._camera_hotspot = HotspotWorker(self._camera_authorized, camera=True)
    return json.dumps(previous.result, separators=(",", ":")).encode()

  def close(self):
    self.expires = 0
    self._discovery.close()
    self._streams = None
    self._stop_camera()
    self._stop_screen()
    if self._logs is not None:
      self._logs.close()


def reconnect(candidates, offered, request):
  """A live session for the saved phone whose secret made the proof. candidates is every saved phone (or one)."""
  if len(request) != 20 or len(offered) != 17 or offered[0] != CHALLENGE_VERSION or not pairing.onroad():
    raise PermissionError("Invalid live Bluetooth proof")
  transcript = offered + request[:8]
  identity = bond.prover(candidates, lambda secret: hmac.digest(secret, DOMAIN + b" reconnect\0" + transcript, "sha256")[:12],
                         request[8:])
  if identity is None or not bond.trusted(identity):
    raise PermissionError("Invalid live Bluetooth proof")
  connection = LiveSession(identity, transcript)
  link_log.note("live: Bluetooth session opened")
  return connection, connection._reply(bytes([CHALLENGE_VERSION]))
