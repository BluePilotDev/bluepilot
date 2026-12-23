"""The comma's screen, mirrored to a paired phone over Wi-Fi, parked or driving.

A grant comes from the parked session (session.SCREEN_GRANT) or the live session (live.SCREEN_START): the media
listener's address, its proof key, a request token and a response key. The phone then sends
GET /api/companion/screen?after=<sequence>&dark=<0|1> with the token in X-Companion-Token. The reply waits up to
WAIT_SECONDS for a frame newer than <sequence> and carries it as a JPEG sealed with AES-GCM under the response key:
the 12-byte nonce, then the ciphertext, with the frame's sequence in X-Screen-Sequence. 204 with X-Screen: off means
no new frame came: the comma's screen is asleep, and the UI draws nothing while it is.

dark=1 asks for the comma's own screen to go dark while driving. The UI honors it only while the phone keeps asking,
and alerts still light the screen (openpilot/selfdrive/ui/bp/lib/screen_mirror.py).

The UI copies frames (screen_frames.py); the encoding runs here, about 12 ms a frame on the comma 3X.

A parked grant may also touch the screen (screen_touch.py): POST /api/companion/screen/touch with the token and a JSON
body {"sealed": base64 of the 12-byte nonce then the touches' JSON sealed with the response key under
screen_touch.TOUCH_AAD}: JSON, because the phone's native HTTP carries text bodies, not raw bytes. Each request's counter must
rise, so a request seen on the network cannot be sent again. 204 when the touches were queued, 403 for a grant that
may not touch.
"""
import base64
import binascii
from io import BytesIO
import hmac
import json
import secrets
from threading import Lock
import time
from urllib.parse import parse_qs, urlsplit

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system.bluetooth import screen_frames, screen_touch

SCREEN_AAD = b"BluePilot Companion screen"
WAIT_SECONDS = 1.0
LEASE_SECONDS = 120
JPEG_QUALITY = 65
_GRANTS: dict[bytes, "ScreenGrant"] = {}
_LOCK = Lock()
_READER = screen_frames.FrameReader()
_ENCODED: tuple[int, bytes] | None = None


class ScreenGrant:
  def __init__(self, authorized, touch=None):
    self.authorized = authorized
    # Only the parked session passes one: a driving phone may watch the screen, never touch it.
    self.touch = touch
    self._touch_counter = 0
    self._touch_lock = Lock()
    self.token = secrets.token_bytes(32)
    self.key = secrets.token_bytes(32)
    with _LOCK:
      _GRANTS[self.token] = self

  def credentials(self):
    return {"token": self.token.hex(), "key": self.key.hex(), "touch": self.touch is not None}

  def may_touch(self):
    return self.touch is not None and self.authorized() and self.touch()

  def open_touch(self, body):
    """The touches of a sealed request, once: ValueError for one that does not open or repeats a counter."""
    from cryptography.exceptions import InvalidTag

    if len(body) < 13:
      raise ValueError("Invalid touch request")
    try:
      payload = AESGCM(self.key).decrypt(body[:12], body[12:], screen_touch.TOUCH_AAD)
    except InvalidTag:
      raise ValueError("Invalid touch request") from None
    counter, touches = screen_touch.parse(payload)
    with self._touch_lock:
      if counter <= self._touch_counter:
        raise ValueError("Repeated touch request")
      self._touch_counter = counter
    return touches

  def close(self):
    with _LOCK:
      _GRANTS.pop(self.token, None)
      last = not _GRANTS
    if last:
      screen_frames.stop()


def _granted(header):
  try:
    token = bytes.fromhex(header or "")
  except ValueError:
    return None
  if len(token) != 32:
    return None
  with _LOCK:
    for candidate, grant in _GRANTS.items():
      if hmac.compare_digest(candidate, token):
        return grant
  return None


def encode(width, height, pixels, quality=JPEG_QUALITY):
  """A JPEG of RGBA pixels whose rows run bottom-up, as the UI holds them."""
  from PIL import Image

  image = Image.frombuffer("RGB", (width, height), pixels, "raw", "RGBX", 0, -1)
  output = BytesIO()
  image.save(output, "JPEG", quality=quality)
  return output.getvalue()


def _newest_jpeg():
  """(sequence, JPEG) of the newest whole frame, encoded once however many requests want it."""
  global _ENCODED
  frame = _READER.read()
  if frame is None:
    return None
  sequence, width, height, _stamp, pixels = frame
  if _ENCODED is None or _ENCODED[0] != sequence:
    _ENCODED = sequence, encode(width, height, pixels)
  return _ENCODED


def next_frame(after, dark, wait):
  """(sequence, JPEG) of a frame newer than after, or None if none came within wait."""
  deadline = time.monotonic() + wait
  screen_frames.request(dark)
  while True:
    with _LOCK:
      head = _READER.header()
      if head is not None and head[0] % 2 == 0 and head[0] != after:
        newest = _newest_jpeg()
        if newest is not None and newest[0] != after:
          return newest
    if time.monotonic() >= deadline:
      return None
    time.sleep(.02)


MAX_TOUCH_BYTES = 4096


def serve_touch(handler):
  """POST /api/companion/screen/touch on the Companion media listener."""
  grant = _granted(handler.headers.get("X-Companion-Token"))
  if grant is None or not grant.may_touch():
    handler.send_json_response({"error": "Unauthorized"}, 403)
    return
  try:
    length = int(handler.headers.get("Content-Length", "0"))
    if not 13 <= length <= MAX_TOUCH_BYTES:
      raise ValueError("Invalid touch request")
    sealed = json.loads(handler.rfile.read(length)).get("sealed")
    if not isinstance(sealed, str):
      raise ValueError("Invalid touch request")
    touches = grant.open_touch(base64.b64decode(sealed, validate=True))
  except (ValueError, AttributeError, binascii.Error):
    handler.send_json_response({"error": "Invalid touch request"}, 400)
    return
  if not grant.may_touch():
    handler.send_json_response({"error": "Unauthorized"}, 403)
    return
  screen_touch.write(touches)
  handler.server.renew(LEASE_SECONDS)
  handler.send_response(204)
  handler.send_header("Cache-Control", "no-store")
  handler.end_headers()


def serve_http(handler):
  """GET /api/companion/screen on the Companion media listener."""
  grant = _granted(handler.headers.get("X-Companion-Token"))
  query = parse_qs(urlsplit(handler.path).query)
  try:
    after = int(query.get("after", ["0"])[0])
    dark = query.get("dark", ["0"])[0] == "1"
  except ValueError:
    handler.send_json_response({"error": "Invalid request"}, 400)
    return
  if grant is None or not grant.authorized():
    handler.send_json_response({"error": "Unauthorized"}, 403)
    return
  handler.server.renew(LEASE_SECONDS)
  frame = next_frame(after, dark, WAIT_SECONDS)
  if frame is None or not grant.authorized():
    handler.send_response(204)
    handler.send_header("X-Screen", "off")
    handler.send_header("Cache-Control", "no-store")
    handler.end_headers()
    return
  sequence, jpeg = frame
  nonce = secrets.token_bytes(12)
  body = nonce + AESGCM(grant.key).encrypt(nonce, jpeg, SCREEN_AAD + sequence.to_bytes(8, "big"))
  handler.send_response(200)
  handler.send_header("Content-Type", "application/octet-stream")
  handler.send_header("Cache-Control", "no-store")
  handler.send_header("X-Screen-Sequence", str(sequence))
  handler.send_header("Content-Length", str(len(body)))
  handler.end_headers()
  handler.wfile.write(body)
