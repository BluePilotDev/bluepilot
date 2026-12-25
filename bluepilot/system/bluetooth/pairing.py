"""One-time parked pairing and a single authenticated setting read."""
import base64
from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import hmac
import json
import os
from pathlib import Path
import secrets
import tempfile
import time
from uuid import UUID

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system.bluetooth import first_boot, setup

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
  first_boot: bool = False

  def window_id(self) -> str:
    return hmac.digest(self.secret, b"BluePilot discovery v1", "sha256")[:16].hex()

  def tag(self) -> str:
    return self.window_id()[:4].upper()

  def digits(self) -> str:
    number = int.from_bytes(hmac.digest(self.secret, b"BluePilot display v1", "sha256"), "big")
    return f"{number % 1_000_000:06d}"

  def qr(self) -> str:
    key = base64.urlsafe_b64encode(self.secret).decode().rstrip("=")
    return f"bluepilot-companion:v1:{self.service}:{key}"


def drive_phase() -> bool | None:
  """Read IsOffroad once. Neither profile is available when manager has no valid phase."""
  phase = setup.read(PARAMS / "IsOffroad") if setup.enabled() else ""
  return phase == "0" if phase in ("0", "1") else None


def parked() -> bool:
  return drive_phase() is False


def onroad() -> bool:
  return drive_phase() is True


@contextmanager
def pairing_lock():
  setup.STATE.mkdir(exist_ok=True)
  # Read-only: the Companion service (root) usually creates the lock first, and the screen (comma) cannot write to it.
  # flock needs no write permission.
  fd = os.open(LOCK, os.O_RDONLY | os.O_CREAT, 0o644)
  try:
    fcntl.flock(fd, fcntl.LOCK_EX)
    yield
  finally:
    os.close(fd)


# Settings writes from every Companion session in this process (each paired phone's, over Bluetooth or Wi-Fi). A
# session reads it before it reads the settings and refuses a write once another session has written since, so a phone
# never writes over state it has not seen. Read and count it holding the pairing lock.
_settings_writes = 0


def settings_writes() -> int:
  return _settings_writes


def count_settings_write() -> None:
  global _settings_writes
  _settings_writes += 1


def active_grant() -> Grant | None:
  if not parked():
    return None
  try:
    payload = json.loads(PAIRING.read_text())
    if payload["boot_id"] != setup.read(setup.BOOT_ID) or time.monotonic() >= payload["expires"]:
      return None
    # A crashed or restarted UI must not leave an invisible pairing window open.
    if not Path(f"/proc/{payload['owner']}").exists() and Path("/proc/self").exists():
      return None
    secret = bytes.fromhex(payload["secret"])
    if len(secret) != 32:
      return None
    early = payload.get("first_boot", False)
    if early and not first_boot.parked():
      return None
    return Grant(UUID(payload["service"]), secret, payload["expires"], early)
  except (OSError, ValueError, TypeError, KeyError):
    return None


def open_window(*, during_first_boot: bool = False) -> Grant:
  if not parked() or (during_first_boot and not first_boot.parked()):
    raise PermissionError("Pair with the car off and Bluetooth enabled")
  from bluepilot.system.bluetooth import bond

  with pairing_lock():
    # A phone paired next to others takes the comma's service UUID (bond.pairing_service), which also refuses a window
    # while bond.MAX_PHONES are paired.
    grant = Grant(bond.pairing_service(), secrets.token_bytes(32), time.monotonic() + WINDOW_SECONDS, during_first_boot)
    payload = {"service": str(grant.service), "secret": grant.secret.hex(), "expires": grant.expires,
               "boot_id": setup.read(setup.BOOT_ID), "owner": os.getpid(), "first_boot": during_first_boot}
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
      if json.loads(PAIRING.read_text())["secret"] == grant.secret.hex():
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
