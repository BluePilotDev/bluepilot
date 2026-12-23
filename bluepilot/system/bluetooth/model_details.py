"""Read-only metadata for the parked model picker. Never transfer a model, a URL, a ref or a path to the phone."""
import json
import math
import re
import stat
import time
from pathlib import Path
from threading import Lock, Thread

import requests

from openpilot.bluepilot import jetlink_adapter
from openpilot.common.hardware.hw import Paths

_DATASET = "sunnypilot/sunnypilot_models_v1"
_DIRECTORY = re.compile(rf"https://huggingface\.co/datasets/{_DATASET}/resolve/main/models/(recompiled[0-9]{{1,5}})/")
_MAX_BYTES = 2**53 - 1
_lock = Lock()
_indexes: dict[str, tuple[float, dict]] = {}
_loading: set[str] = set()


def _size(value):
  return value if type(value) is int and 0 < value <= _MAX_BYTES else None


def _fetch_sizes(directory):
  # Use only fixed-host directory metadata. Match the content hash, never just a model name.
  url = f"https://huggingface.co/api/datasets/{_DATASET}/tree/main/models/{directory}"
  with requests.get(url, params={"recursive": "true", "limit": 1000}, timeout=(3, 5), stream=True, allow_redirects=False) as response:
    if response.status_code != 200:
      return {}
    raw = bytearray()
    for block in response.iter_content(16384):
      raw.extend(block)
      if len(raw) > 1024 * 1024:
        return {}
  rows = json.loads(raw)
  if not isinstance(rows, list):
    return {}
  return {lfs["oid"]: row["size"] for row in rows if isinstance(row, dict) and isinstance(lfs := row.get("lfs"), dict)
          and isinstance(lfs.get("oid"), str) and _size(row.get("size"))}


def _load(directory):
  sizes = {}
  try:
    sizes = _fetch_sizes(directory)
  except (ValueError, OSError, RecursionError):
    pass  # offline or missing metadata never prevents selecting a model
  finally:
    with _lock:
      _indexes[directory] = (time.monotonic() + (3600 if sizes else 60), sizes)
      _loading.discard(directory)


def _index(directory):
  # Never block the Bluetooth command loop on DNS or HTTP. Share work between reconnects.
  with _lock:
    expiry, sizes = _indexes.get(directory, (0, {}))
    if expiry > time.monotonic():
      return sizes
    if directory not in _loading and len(_loading) < 2:
      if len(_indexes) >= 16:
        _indexes.pop(next(iter(_indexes)))
      _loading.add(directory)
      Thread(target=_load, args=(directory,), daemon=True).start()
    return None


def jetlink_index():
  try:
    with (Path(Paths.model_root()) / "jetlink" / "index.json").open("rb") as index:
      data = json.loads(index.read(2**20))
    return {item["ref"]: item["size"] for item in data["models"] if isinstance(item, dict)
            and isinstance(item.get("ref"), str) and _size(item.get("size"))}
  except (ValueError, KeyError, TypeError, OSError, RecursionError):
    return {}


def artifacts(bundle):
  # The manager processes each distinct filename once, even if two model roles share it.
  files = {}
  for model in bundle.models:
    artifact = model.artifact
    if artifact.fileName and artifact.downloadUri.uri:
      files.setdefault(artifact.fileName, artifact)
  return list(files.values())


def _local(name):
  # A resumable target is preallocated to its full length, even at zero progress.
  if not name or Path(name).name != name or name in (".", "..") or "\0" in name:
    return None, False
  path = Path(Paths.model_root()) / name
  try:
    partial = Path(f"{path}.download").exists()
    info = path.lstat()
    return _size(info.st_size) if stat.S_ISREG(info.st_mode) else None, partial
  except OSError:
    return None, False


def model_sizes(bundles, handles, jetlink):
  rows = []
  pending = False
  sizes = jetlink_index() if jetlink else {}
  directories = {}
  for bundle in bundles:
    handle = handles.pop(bundle.ref, None)
    if not handle or len(rows) >= 512:
      continue
    if jetlink:
      state = jetlink_adapter.model_state(bundle.ref)
      size = sizes.get(bundle.ref)
      rows.append({"handle": handle, "bytes": size, "missing": 0 if state in ("ready", "downloaded") else None,
                   "state": state if state in ("ready", "downloaded") else None})
      continue
    files = artifacts(bundle)
    if not files:
      continue
    total = missing = 0
    known = True
    partial = False
    for artifact in files:
      local, interrupted = _local(artifact.fileName)
      partial |= interrupted
      size = None
      if match := _DIRECTORY.match(artifact.downloadUri.uri):
        directory = match[1]
        if directory not in directories and len(directories) < 4:
          directories[directory] = _index(directory)
        index = directories.get(directory, {})
        pending |= index is None
        size = (index or {}).get(artifact.downloadUri.sha256)
      size = size or (local if not interrupted else None)
      if size is None:
        known = False
      else:
        total += size
        if local != size:
          missing += size
    rows.append({"handle": handle, "bytes": _size(total) if known else None,
                 "missing": missing if known and not partial and _size(total) else None,
                 "state": "partial" if partial else "present" if known and not missing else None})
  return {"revision": 1, "pending": pending, "items": rows}


def _rate(value):
  return round(value) if type(value) in (float, int) and 0 < value <= _MAX_BYTES else 0


def manager_transfer(bundle, name):
  files = artifacts(bundle)
  for index, artifact in enumerate(files):
    progress = artifact.downloadProgress
    phase = str(progress.status)
    if phase in ("cached", "downloaded", "notDownloading"):
      continue
    if phase not in ("downloading", "verifying", "failed"):
      return None
    if progress.canceling:
      phase = "canceling"
    elif phase == "downloading" and progress.resuming:
      phase = "resuming"
    speed = _rate(progress.speed) if phase == "downloading" else 0
    percent = int(progress.progress) if 0 <= progress.progress <= 100 else None
    return {"name": name, "phase": phase, "index": index + 1, "files": len(files), "percent": percent,
            "speed": speed, "eta": progress.eta if speed and progress.eta else None, "bytes": None}
  return None


def jetlink_transfer(status, name):
  fetch = getattr(status, "fetch", None)
  if not isinstance(fetch, dict) or fetch.get("name") != name:
    return None
  phase = fetch.get("state")
  if phase not in ("downloading", "offline", "retrying", "verifying", "failed"):
    return None
  total, got = _size(fetch.get("total")), fetch.get("got")
  if not total or type(got) is not int or not 0 <= got <= total:
    return None
  rate = _rate(fetch.get("speed")) if phase == "downloading" else 0
  return {"name": name, "phase": phase, "index": 1, "files": 1, "percent": got * 100 // total, "bytes": total,
          "speed": rate, "eta": math.ceil((total - got) / rate) if rate and total > got else None}
