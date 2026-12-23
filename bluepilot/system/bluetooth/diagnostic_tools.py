"""Companion Diagnostics commands: logs, device health, params and parked-only device actions.

Commands 80 to 88 arrive over the paired Bluetooth session. Log and health reads can also travel over Wi-Fi: command
88 returns the media listener's address, its proof key, a request token and a response key. The phone then sends
GET /api/companion/logs?op=<80..85>&arg=<n> with the token in X-Companion-Token and gets
{"nonce": hex, "data": base64} back, the JSON document sealed with AES-GCM. Device actions are Bluetooth only.

Bluetooth pages are small (BLE_PAGE) and the phone asks for the next page only after the last one arrives, so a busy
log cannot queue more than one page. A file reader that falls far behind skips ahead and reports what it skipped.
"""
from base64 import b64encode
import hmac
import json
import secrets
from threading import Lock
from urllib.parse import parse_qs, urlsplit

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system.bluetooth import device_actions, device_health, log_sources
from bluepilot.system.bluetooth.log_redaction import device_identifiers, redact

LOG_SOURCES, LOG_OPEN, LOG_FOLLOW, LOG_OLDER, HEALTH, PARAMS, ACTION_ARM, ACTION_CONFIRM, WIFI_GRANT = range(80, 89)
COMMANDS = range(80, 89)
READ_COMMANDS = (LOG_SOURCES, LOG_OPEN, LOG_FOLLOW, LOG_OLDER, HEALTH, PARAMS)
LOG_AAD = b"BluePilot Companion logs"
# (lines, bytes) per page.
BLE_TAIL, BLE_PAGE = (150, 12_000), (60, 3_500)
WIFI_TAIL, WIFI_PAGE = (3_000, 400_000), (2_000, 200_000)
WIFI_PARAMS_PAGE = 2_000
MEDIA_LEASE_SECONDS = 120
_GRANTS: dict[bytes, "DiagnosticTools"] = {}
_GRANTS_LOCK = Lock()


class LogSession:
  def __init__(self, identifiers=()):
    self.identifiers = identifiers
    self.sources = None
    self.reader = None
    self.source = None
    self.lock = Lock()

  def catalog(self):
    with self.lock:
      self._close_reader()
      self.sources = log_sources.discover()
      return {"revision": 1, "sources": [{key: source[key] for key in ("id", "label", "group", "follow")} for source in self.sources]}

  def _close_reader(self):
    if self.reader is not None:
      self.reader.close()
    self.reader = self.source = None

  def _page(self, lines, link, **extra):
    clean = [[when, level, redact(text, self.identifiers)] for when, level, text in lines]
    return {"source": self.source["id"] if self.source else None, "lines": clean, "link": link, **extra}

  def open(self, index, link):
    with self.lock:
      if self.sources is None or not 0 <= index < len(self.sources):
        raise ValueError("Read the log list first")
      self._close_reader()
      self.source = self.sources[index]
      count, budget = WIFI_TAIL if link == "wifi" else BLE_TAIL
      try:
        self.reader = self.source["open"]()
        lines = self.reader.tail(count, budget)
      except OSError:
        self.reader = None
        return self._page([], link, error="This log is no longer available.", more=False, older=False, skipped=0)
      return self._page(lines, link, more=False, older=self.reader.has_older(), skipped=0)

  def follow(self, link):
    with self.lock:
      if self.reader is None:
        raise ValueError("Open a log first")
      count, budget = WIFI_PAGE if link == "wifi" else BLE_PAGE
      try:
        lines, more, skipped = self.reader.follow(count, budget)
      except OSError:
        return self._page([], link, error="This log stopped. Open it again.", more=False, skipped=0)
      return self._page(lines, link, more=more, skipped=skipped)

  def older(self, link):
    with self.lock:
      if self.reader is None:
        raise ValueError("Open a log first")
      count, budget = WIFI_PAGE if link == "wifi" else BLE_PAGE
      try:
        lines, remaining = self.reader.older(count, budget)
      except OSError:
        lines, remaining = [], False
      return self._page(lines, link, older=remaining)

  def close(self):
    with self.lock:
      self._close_reader()


class DiagnosticTools:
  def __init__(self, params, authorized, start_document, download_peer):
    self.params = params
    self.authorized = authorized
    self.start_document = start_document
    self.download_peer = download_peer
    self.logs = LogSession(device_identifiers(params))
    self.health = device_health.HealthReader(params)
    self.actions = device_actions.Actions(params, authorized, lambda: self.health.restartable)
    self.health_lock = Lock()
    self.token = None
    self.key = None

  def _read(self, operation, argument, link):
    if operation == LOG_SOURCES and argument == 0:
      return self.logs.catalog()
    if operation == LOG_OPEN:
      return self.logs.open(argument, link)
    if operation == LOG_FOLLOW and argument == 0:
      return self.logs.follow(link)
    if operation == LOG_OLDER and argument == 0:
      return self.logs.older(link)
    if operation == HEALTH and argument == 0:
      with self.health_lock:
        snapshot = self.health.snapshot()
      return {**snapshot, "actions": device_actions.availability(self.params)}
    if operation == PARAMS:
      size = WIFI_PARAMS_PAGE if link == "wifi" else device_health.PARAMS_PAGE
      return device_health.params_page(self.params, argument, self.logs.identifiers, size)
    raise ValueError("Unknown diagnostics command")

  def command(self, operation, argument):
    if not self.authorized():
      raise PermissionError("Park and pair before reading diagnostics")
    if operation in READ_COMMANDS:
      return self.start_document(self._read(operation, argument, "ble"))
    if operation == ACTION_ARM:
      return self.start_document(self.actions.arm(argument))
    if operation == ACTION_CONFIRM:
      return self.start_document(self.actions.confirm(argument))
    if operation == WIFI_GRANT and argument == 0:
      return self.start_document(self._wifi_grant())
    raise ValueError("Unknown diagnostics command")

  def _wifi_grant(self):
    origin, proof_key = self.download_peer()
    if origin is None or proof_key is None:
      return {"address": None}
    with _GRANTS_LOCK:
      if self.token is None:
        self.token, self.key = secrets.token_bytes(32), secrets.token_bytes(32)
        _GRANTS[self.token] = self
    return {"address": origin, "proofKey": proof_key.hex(), "token": self.token.hex(), "key": self.key.hex()}

  def wifi_read(self, operation, argument):
    # close() runs on the session's thread and can clear the key while a read is still going: an ended grant
    # answers 403, as before the read, instead of failing the request
    key = self.key
    if not self.authorized() or operation not in READ_COMMANDS or key is None:
      raise PermissionError("Diagnostics over Wi-Fi ended")
    body = json.dumps(self._read(operation, argument, "wifi"), separators=(",", ":"), allow_nan=False).encode()
    if self.key is not key:
      raise PermissionError("Diagnostics over Wi-Fi ended")
    nonce = secrets.token_bytes(12)
    return {"nonce": nonce.hex(), "data": b64encode(AESGCM(key).encrypt(nonce, body, LOG_AAD)).decode("ascii")}

  def close(self):
    with _GRANTS_LOCK:
      if self.token is not None:
        _GRANTS.pop(self.token, None)
      self.token = self.key = None
    self.logs.close()
    self.actions.armed = None


def _granted(header):
  try:
    token = bytes.fromhex(header or "")
  except ValueError:
    return None
  if len(token) != 32:
    return None
  with _GRANTS_LOCK:
    for candidate, tools in _GRANTS.items():
      if hmac.compare_digest(candidate, token):
        return tools
  return None


def serve_http(handler):
  """GET /api/companion/logs on the Companion media listener."""
  tools = _granted(handler.headers.get("X-Companion-Token"))
  query = parse_qs(urlsplit(handler.path).query)
  try:
    operation = int(query.get("op", [""])[0])
    argument = int(query.get("arg", ["0"])[0])
    if tools is None or not 0 <= argument < 1 << 24:
      raise PermissionError("Unauthorized")
    response = tools.wifi_read(operation, argument)
  except PermissionError:
    handler.send_json_response({"error": "Unauthorized"}, 403)
    return
  except ValueError as error:
    handler.send_json_response({"error": str(error) or "Invalid request"}, 400)
    return
  handler.server.renew(MEDIA_LEASE_SECONDS)
  handler.send_json_response(response)
