"""Parked code entry. SPAKE2 (RFC 9382, edwards25519/SHA-256) authenticates both sides before
the normal session proof. No six-digit value or verifier goes on the radio. The QR key stays separate.
"""
import ctypes
from functools import cache
from hashlib import sha256, sha512
import hmac
import time

from cryptography.hazmat.primitives import hashes
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

from bluepilot.system.bluetooth import pairing, setup

M = bytes.fromhex("d048032c6ea0b6d697ddc2e86bda85a33adac920f1bf18e1b0c6d166a5cecdaf")
N = bytes.fromhex("d3bfb518f44f3430f29d0c92af503865a1ed3281dc69b35dd868ba85f886c4ab")
PHONE = b"BluePilot phone v1"
LIMIT = 3


@cache
def sodium():
  # AGNOS ships libsodium. Leave QR and saved-phone operation intact on images without its point API.
  for path in ("libsodium.so.23", "libsodium.so", "libsodium.dylib", "/opt/homebrew/lib/libsodium.dylib"):
    try:
      lib = ctypes.CDLL(path)
      if lib.sodium_init() < 0:
        continue
      for name in ("crypto_core_ed25519_scalar_reduce", "crypto_core_ed25519_scalar_random"):
        getattr(lib, name).restype = None
      for name in ("crypto_scalarmult_ed25519_base_noclamp", "crypto_scalarmult_ed25519_noclamp",
                   "crypto_core_ed25519_add", "crypto_core_ed25519_sub", "crypto_core_ed25519_is_valid_point"):
        getattr(lib, name)
      return lib
    except (OSError, AttributeError):
      continue
  return None


def _point(fn, *args: bytes) -> bytes:
  if any(len(arg) != 32 for arg in args):
    raise ValueError("Invalid point length")
  out = ctypes.create_string_buffer(32)
  if fn(out, *args) != 0:
    raise ValueError("Invalid pairing point")
  return out.raw


def _derive(key, info):
  return HKDF(algorithm=hashes.SHA256(), length=32, salt=None, info=info).derive(key)


def respond(service: str, digits: str, client: bytes) -> tuple[bytes, bytes, bytes, bytes]:
  lib = sodium()
  if not lib or len(client) != 32 or lib.crypto_core_ed25519_is_valid_point(client) != 1:
    raise ValueError("Invalid client point")
  w = ctypes.create_string_buffer(32)
  y = ctypes.create_string_buffer(32)
  lib.crypto_core_ed25519_scalar_reduce(w, sha512(b"BluePilot code v1\0" + service.encode() + digits.encode()).digest())
  lib.crypto_core_ed25519_scalar_random(y)
  mul = lib.crypto_scalarmult_ed25519_noclamp
  server = _point(lib.crypto_core_ed25519_add, _point(lib.crypto_scalarmult_ed25519_base_noclamp, y.raw), _point(mul, w.raw, N))
  unmasked = _point(lib.crypto_core_ed25519_sub, client, _point(mul, w.raw, M))
  # Clear the cofactor before multiplying by our ephemeral scalar, including on older libsodium.
  shared = _point(mul, y.raw, _point(mul, (8).to_bytes(32, "little"), unmasked))
  fields = (PHONE, service.encode(), client, server, shared, w.raw[::-1])
  transcript = b"".join(len(field).to_bytes(8, "little") + field for field in fields)
  digest = sha256(transcript).digest()
  keys = _derive(digest[16:], b"ConfirmationKeys")
  return (server, hmac.digest(keys[:16], transcript, "sha256"), hmac.digest(keys[16:], transcript, "sha256"),
          _derive(digest[:16], b"BluePilot enrollment v1"))


def _state():
  return setup.STATE / "code-window"


def _failures(grant):
  # Only a public window marker and failed confirmation count. Survives GATT re-registration.
  state = setup.read(_state()).split()
  if len(state) == 2 and state[0] == grant.window_id():
    return int(state[1]) if state[1] in ("0", "1", "2", "3") else LIMIT
  return None


def display(grant):
  attempts = _failures(grant)
  if attempts is None:
    return None
  return grant.digits() if attempts < LIMIT else "locked"


class Exchange:
  """One pending exchange per window. 16-byte halves fit even the minimum BLE write size."""
  def __init__(self, grant):
    self.grant = grant
    self._reset()

  def _reset(self):
    self.peer = ""
    self.reply = b""
    self.key = None
    self.partial = b""
    self.step = 1
    self.expected = self.confirmation = self.pending_key = b""

  def write(self, peer: str, packet: bytes):
    with pairing.pairing_lock():
      if pairing.active_grant() != self.grant or not sodium():
        raise PermissionError("Pairing unavailable")
      failures = _failures(self.grant) or 0
      if failures >= LIMIT:
        raise PermissionError("Open a new pairing window")
      if packet == b"\x01":
        self._reset()
        self.peer = peer
        self.step = 2
        setup.put(_state(), f"{self.grant.window_id()} {failures}")
        remaining = max(0, min(pairing.WINDOW_SECONDS, int(self.grant.expires - time.monotonic())))
        self.reply = bytes([1, remaining]) + self.grant.tag().encode()
        return
      if not self.peer or peer != self.peer or len(packet) != 17 or packet[0] != self.step:
        raise PermissionError("Unexpected pairing step")
      self.reply = b""
      if self.step in (2, 4):
        self.partial = packet[1:]
      elif self.step == 3:
        self.reply, self.expected, self.confirmation, self.pending_key = respond(
          str(self.grant.service), self.grant.digits(), self.partial + packet[1:])
      elif self.step == 5:
        if not hmac.compare_digest(self.expected, self.partial + packet[1:]):
          self._reset()
          setup.put(_state(), f"{self.grant.window_id()} {failures + 1}")
          raise PermissionError("Incorrect code")
        self.reply, self.key = self.confirmation, self.pending_key
      else:
        raise PermissionError("Pairing already complete")
      self.step += 1

  def read(self, peer: str) -> bytes:
    if not self.reply or peer != self.peer or pairing.active_grant() != self.grant:
      raise PermissionError("Pairing unavailable")
    return self.reply
