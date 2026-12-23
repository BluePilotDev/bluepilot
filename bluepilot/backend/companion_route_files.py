"""The raw files of pinned recordings, which Companion copies to the owner's iCloud Drive.

A recording is pinned with the Keep longer marker (bluepilot/system/recording_retention.py). The session lists every
raw file of every pinned recording (commands 124 and 125 in session.py), and the media listener sends a granted file one
chunk per request (/api/companion/file). Chunks keep a camera file out of memory: the Bluetooth service runs under a
128 MiB limit (heap.py), and one minute of a comma 3X road camera is about 75 MB.

Each chunk is sealed with the grant's key. Its additional data names the segment, the file, the chunk and the count, so
a chunk can't stand in for another or for another file, and the phone can't be given a file cut short.
"""
from contextlib import suppress
from dataclasses import dataclass
import hmac
import os
import re
import secrets
import stat
from threading import BoundedSemaphore, Lock
import time
from urllib.parse import parse_qs

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.backend.companion import QLOG_NAMES, RLOG_NAMES, ROUTE, external_recording_root, recording_directory, route_clips
from bluepilot.backend.config import CAMERA_FILES, ROUTES_DIR
from bluepilot.system.bluetooth import bond, pairing, route_power

FILE_AAD = b"BluePilot Companion v1 route file\0"
CHUNK_BYTES = 4 * 1024 * 1024
# Rejects what isn't a recording; a camera file is far smaller.
MAX_FILE_BYTES = 2 * 1024 * 1024 * 1024
MAX_CHUNKS = -(-MAX_FILE_BYTES // CHUNK_BYTES)
# Every raw file of a segment, in the order Companion shows them. Thumbnails, caches and the comma's own metadata aren't
# recordings and stay on the comma.
FILE_NAMES = (CAMERA_FILES["front"], CAMERA_FILES["wide"], CAMERA_FILES["driver"], CAMERA_FILES["lq"], *RLOG_NAMES, *QLOG_NAMES)
# Files in one page of the listing: well under the Bluetooth document limit with the longest segment names.
PAGE_FILES = 120
# A grant lasts while its chunks keep coming, for an hour at most.
IDLE_SECONDS = 120
LIFETIME_SECONDS = 3600
MAX_GRANTS = 4
# One chunk is read and sealed at a time: about 8 MiB of the service's memory.
SEND_SLOT = BoundedSemaphore(1)
SEND_WAIT_SECONDS = 10

_lock = Lock()
_grants: dict[str, "FileGrant"] = {}


def _signature(info):
  if not stat.S_ISREG(info.st_mode) or not 0 < info.st_size <= MAX_FILE_BYTES:
    return None
  return info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns


@dataclass(frozen=True)
class RouteFile:
  segment: str
  name: str
  signature: tuple[int, int, int, int]

  def __post_init__(self):
    if not ROUTE.fullmatch(self.segment) or self.name not in FILE_NAMES or len(self.signature) != 4:
      raise ValueError("Invalid recording file")

  @property
  def route(self):
    return self.segment.rpartition("--")[0]

  @property
  def size(self):
    return self.signature[2]

  @property
  def chunks(self):
    return -(-self.size // CHUNK_BYTES)

  def wire(self):
    return [self.segment, self.name, self.size]

  def current(self):
    """This file as it is now, or None when it is gone or isn't a recording any more."""
    directory = recording_directory(ROUTES_DIR, self.segment, external=external_recording_root())
    if directory is None:
      return None
    with suppress(OSError):
      if signature := _signature((directory / self.name).lstat()):
        return RouteFile(self.segment, self.name, signature)
    return None


def pinned_files() -> list[RouteFile]:
  """Every raw file of every pinned recording, oldest recording first, then by segment."""
  from bluepilot.system.recording_retention import pinned_routes

  external = external_recording_root()
  files = []
  for route in sorted(pinned_routes()):
    for directory, _ in route_clips(ROUTES_DIR, route, external=external).values():
      for name in FILE_NAMES:
        with suppress(OSError):
          if signature := _signature((directory / name).lstat()):
            files.append(RouteFile(directory.name, name, signature))
  return files


def listing_page(files: list[RouteFile], offset: int) -> dict:
  if not 0 <= offset <= len(files):
    raise ValueError("List pinned recordings again")
  page = files[offset:offset + PAGE_FILES]
  end = offset + len(page)
  return {"revision": 1, "first": offset, "files": [file.wire() for file in page],
          "nextOffset": end if end < len(files) else None, "total": len(files), "chunkBytes": CHUNK_BYTES}


@dataclass
class FileGrant:
  file: RouteFile
  key: bytes
  bond: int
  issued: float
  used: float


def _expire(now):
  for token in [token for token, grant in _grants.items()
                if now - grant.used >= IDLE_SECONDS or now - grant.issued >= LIFETIME_SECONDS]:
    del _grants[token]


def grant_file(file: RouteFile, identity: bond.Bond) -> dict:
  """A grant for one file's chunks, while the comma stays parked and the phone stays paired."""
  from bluepilot.system.recording_retention import is_prioritized

  with pairing.pairing_lock():
    if not pairing.parked() or not bond.trusted(identity):
      raise PermissionError("Park and pair before copying recordings")
    generation = bond.generation(identity, initialize=True)
  if not is_prioritized(file.route):
    raise ValueError("The recording is no longer pinned")
  token = secrets.token_urlsafe(32)
  key = secrets.token_bytes(32)
  now = time.monotonic()
  with _lock:
    _expire(now)
    while len(_grants) >= MAX_GRANTS:
      del _grants[next(iter(_grants))]
    _grants[token] = FileGrant(file, key, generation, now, now)
  return {"token": token, "key": key.hex(), "segment": file.segment, "name": file.name, "bytes": file.size,
          "chunkBytes": CHUNK_BYTES}


def revoke_grants():
  with _lock:
    _grants.clear()


def redeem(header) -> FileGrant:
  if not isinstance(header, str) or not re.fullmatch(r"Bearer [A-Za-z0-9_-]{43}", header):
    raise PermissionError("Pair before copying recordings")
  now = time.monotonic()
  with _lock:
    _expire(now)
    issued = None
    for token, grant in _grants.items():
      if hmac.compare_digest(token, header[7:]):
        issued = token, grant
  if issued is None:
    raise PermissionError("Copy authorization expired")
  token, grant = issued
  try:
    current = grant.bond in bond.generations()
  except (OSError, ValueError):
    current = False
  if not pairing.parked() or not current:
    with _lock:
      _grants.pop(token, None)
    raise PermissionError("Copy authorization expired")
  grant.used = now
  return grant


def chunk_aad(file: RouteFile, index: int) -> bytes:
  return FILE_AAD + f"{file.segment}/{file.name}".encode() + b"\0" + index.to_bytes(4, "big") + file.chunks.to_bytes(4, "big")


def seal_chunk(grant: FileGrant, index: int) -> bytes:
  file = grant.file
  if not 0 <= index < file.chunks:
    raise ValueError("Invalid chunk")
  directory = recording_directory(ROUTES_DIR, file.segment, external=external_recording_root())
  if directory is None:
    raise FileNotFoundError("Recording unavailable")
  start = index * CHUNK_BYTES
  length = min(CHUNK_BYTES, file.size - start)
  try:
    source = os.open(directory / file.name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(source, "rb") as handle:
      if _signature(os.fstat(handle.fileno())) != file.signature:
        raise FileNotFoundError("Recording changed")
      handle.seek(start)
      data = handle.read(length)
      if len(data) != length or _signature(os.fstat(handle.fileno())) != file.signature:
        raise FileNotFoundError("Recording changed")
  except OSError as error:
    raise FileNotFoundError("Recording unavailable") from error
  nonce = secrets.token_bytes(12)
  return nonce + AESGCM(grant.key).encrypt(nonce, data, chunk_aad(file, index))


def chunk_index(query: str) -> int:
  values = parse_qs(query, strict_parsing=True).get("chunk", [])
  if len(values) != 1 or not re.fullmatch(r"0|[1-9][0-9]{0,6}", values[0]) or int(values[0]) >= MAX_CHUNKS:
    raise ValueError("Invalid chunk")
  return int(values[0])


def send_route_file(handler, query: str):
  try:
    index = chunk_index(query)
  except ValueError:
    handler.send_json_response({"error": "Invalid chunk"}, 400)
    return
  if not SEND_SLOT.acquire(timeout=SEND_WAIT_SECONDS):
    handler.send_json_response({"error": "A recording is already copying"}, 409)
    return
  try:
    grant = redeem(handler.headers.get("Authorization"))
    route_power.note()
    payload = seal_chunk(grant, index)
    if not pairing.parked():
      raise PermissionError("Park before copying recordings")
    handler.send_response(200)
    handler.send_header("Content-Type", "application/octet-stream")
    handler.send_header("Content-Length", str(len(payload)))
    handler.send_header("Cache-Control", "no-store")
    handler.end_headers()
    with suppress(BrokenPipeError, ConnectionResetError):
      handler.wfile.write(payload)
  except PermissionError:
    handler.send_json_response({"error": "Copy authorization unavailable"}, 403)
  except FileNotFoundError:
    handler.send_json_response({"error": "Recording unavailable"}, 404)
  except ValueError:
    handler.send_json_response({"error": "Invalid chunk"}, 409)
  finally:
    SEND_SLOT.release()
