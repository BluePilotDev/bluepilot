"""The Companion app's web bundle, served from the comma so the app's screens match the backend they talk to.

The app ships its own copy of the web bundle and falls back to it. After it connects, it reads this comma's manifest
over Bluetooth (session.WEB_BUNDLE) and, when it has no copy of that build, downloads `bundle.zip` from the parked
media listener. The app checks the manifest's signature with a public key built into it and the zip's SHA-256
against the manifest before loading it, so the comma passes the manifest and signature on unchanged and never signs.
"""
from base64 import b64decode
from binascii import Error as Base64Error
from contextlib import suppress
import hashlib
import json
from pathlib import Path
import re
import shutil
from threading import Lock

WEB_DIR = Path(__file__).parent / "companion_web"
MANIFEST_LIMIT = 4096
SIGNATURE_LIMIT = 256
BUNDLE_LIMIT = 16 * 1024 * 1024
FORMAT = 1

_cache_lock = Lock()
_cache: tuple[tuple, dict | None] | None = None


def _bundle_digest(path, size):
  digest, read = hashlib.sha256(), 0
  with open(path, "rb") as bundle:
    for chunk in iter(lambda: bundle.read(65536), b""):
      digest.update(chunk)
      read += len(chunk)
  return digest.hexdigest() if read == size else None


def _read(directory):
  manifest_path, signature_path, bundle_path = directory / "manifest.json", directory / "manifest.sig", directory / "bundle.zip"
  try:
    text = manifest_path.read_bytes()
    signature = signature_path.read_bytes().strip()
    size = bundle_path.stat().st_size
  except OSError:
    return None
  if len(text) > MANIFEST_LIMIT or not 0 < len(signature) <= SIGNATURE_LIMIT or not 0 < size <= BUNDLE_LIMIT:
    return None
  try:
    manifest = json.loads(text)
    b64decode(signature, validate=True)
    text = text.decode()
    signature = signature.decode("ascii")
  except (ValueError, Base64Error):
    return None
  if not (isinstance(manifest, dict) and manifest.get("format") == FORMAT and isinstance(manifest.get("version"), str)
          and isinstance(manifest.get("nativeApi"), int) and manifest.get("size") == size
          and isinstance(manifest.get("sha256"), str) and re.fullmatch(r"[0-9a-f]{64}", manifest["sha256"])):
    return None
  try:
    if _bundle_digest(bundle_path, size) != manifest["sha256"]:
      return None
  except OSError:
    return None
  return {"manifest": text, "signature": signature, "sha256": manifest["sha256"], "size": size, "path": bundle_path}


def _stamp(directory):
  stamp = []
  for name in ("manifest.json", "manifest.sig", "bundle.zip"):
    try:
      status = (directory / name).stat()
    except OSError:
      stamp.append(None)
    else:
      stamp.append((status.st_mtime_ns, status.st_size, status.st_ino))
  return (str(directory), *stamp)


def current(directory=None):
  """The shipped bundle, checked against its manifest, or None when there is none or it does not match."""
  global _cache
  directory = WEB_DIR if directory is None else Path(directory)
  stamp = _stamp(directory)
  with _cache_lock:
    if _cache is None or _cache[0] != stamp:
      _cache = (stamp, _read(directory))
    return _cache[1]


def document(peer=None):
  """The WEB_BUNDLE reply: the manifest and its signature as shipped, and with a peer, where to download the zip."""
  bundle = current()
  if bundle is None:
    return {"manifest": None}
  reply = {"manifest": bundle["manifest"], "signature": bundle["signature"]}
  if peer is not None:
    origin, proof_key = peer
    reply["address"] = origin if origin is not None and proof_key is not None else None
    if reply["address"] is not None:
      reply["proofKey"] = proof_key.hex()
  return reply


def send_bundle(handler):
  bundle = current()
  if bundle is None:
    handler.send_json_response({"error": "No web bundle on this comma"}, 404)
    return
  try:
    source = open(bundle["path"], "rb")
  except OSError:
    handler.send_json_response({"error": "No web bundle on this comma"}, 404)
    return
  with source:
    handler.send_response(200)
    handler.send_header("Content-Type", "application/zip")
    handler.send_header("Content-Length", str(bundle["size"]))
    handler.send_header("ETag", f'"{bundle["sha256"]}"')
    handler.send_header("Cache-Control", "no-store")
    handler.end_headers()
    with suppress(BrokenPipeError, ConnectionResetError):
      shutil.copyfileobj(source, handler.wfile, 65536)
