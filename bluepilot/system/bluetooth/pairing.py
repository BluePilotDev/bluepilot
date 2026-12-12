"""One-time parked pairing and a single authenticated setting read."""
import base64
from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import hmac
import json
from pathlib import Path
import secrets
import tempfile
import time
from uuid import UUID, uuid4

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system.bluetooth import setup

CHARACTERISTIC = "5545f277-e7ea-4370-ac1d-8e4b9bd3a650"
SETTING = "BPHideOnroadBorder"
WINDOW_SECONDS = 120
READ_AAD = b"BluePilot Companion v1 BPHideOnroadBorder"
REQUEST_PREFIX = b"BluePilot Companion v1 request\0"
REPLY_KEY_LABEL = b"BluePilot Companion v1 reply key"
PAIRING = setup.STATE / "pairing.json"
LOCK = setup.STATE / "pairing.lock"
PARAMS = Path("/data/params/d")


@dataclass(frozen=True)
class Grant:
  service: UUID
  secret: bytes
  expires: float

  def qr(self) -> str:
    key = base64.urlsafe_b64encode(self.secret).decode().rstrip("=")
    return f"bluepilot-companion:v1:{self.service}:{key}"


def parked() -> bool:
  return setup.enabled() and setup.read(PARAMS / "IsOffroad") == "1"


def onroad() -> bool:
  return setup.enabled() and setup.read(PARAMS / "IsOffroad") == "0" and setup.live_preview_enabled()


@contextmanager
def pairing_lock():
  setup.STATE.mkdir(exist_ok=True)
  with LOCK.open("a") as f:
    fcntl.flock(f, fcntl.LOCK_EX)
    yield


def active_grant() -> Grant | None:
  if not parked():
    return None
  try:
    payload = json.loads(PAIRING.read_text())
    if payload["boot_id"] != setup.read(setup.BOOT_ID) or time.monotonic() >= payload["expires"]:
      return None
    secret = bytes.fromhex(payload["secret"])
    if len(secret) != 32:
      return None
    return Grant(UUID(payload["service"]), secret, payload["expires"])
  except (OSError, ValueError, TypeError, KeyError):
    return None


def open_window() -> Grant:
  if not parked():
    raise PermissionError("Pair with the car parked and Bluetooth enabled")
  grant = Grant(uuid4(), secrets.token_bytes(32), time.monotonic() + WINDOW_SECONDS)
  payload = {"service": str(grant.service), "secret": grant.secret.hex(), "expires": grant.expires,
             "boot_id": setup.read(setup.BOOT_ID)}
  with pairing_lock():
    # NamedTemporaryFile creates the QR credential with mode 0600 before any data is written.
    with tempfile.NamedTemporaryFile(mode="w", dir=setup.STATE, delete=False) as f:
      temporary = Path(f.name)
      json.dump(payload, f)
    try:
      temporary.replace(PAIRING)
    finally:
      temporary.unlink(missing_ok=True)
  return grant


def close_window(grant: Grant) -> None:
  with pairing_lock():
    try:
      if json.loads(PAIRING.read_text())["service"] == str(grant.service):
        PAIRING.unlink(missing_ok=True)
    except (OSError, ValueError, TypeError, KeyError):
      return


def read_setting(grant: Grant, request: bytes) -> bytes:
  if len(request) != 20:
    raise PermissionError("Invalid pairing request")
  nonce, tag = request[:8], request[8:]
  expected = hmac.digest(grant.secret, REQUEST_PREFIX + nonce, "sha256")[:12]
  if not hmac.compare_digest(tag, expected):
    raise PermissionError("Invalid pairing request")
  with pairing_lock():
    if active_grant() != grant:
      raise PermissionError("Pairing code is no longer available")
    value = setup.read(PARAMS / SETTING, "0")
    if value not in ("0", "1"):
      raise ValueError("Invalid onroad border setting")
    key = hmac.digest(grant.secret, REPLY_KEY_LABEL, "sha256")
    reply = AESGCM(key).encrypt(b"\0" * 4 + nonce, bytes([value == "1"]), READ_AAD)
    PAIRING.unlink()
  return reply
