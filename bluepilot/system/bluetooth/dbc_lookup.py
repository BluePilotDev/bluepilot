"""Read matching definitions under the installed openDBC tree. No path or query text from the phone."""
from concurrent.futures import Future, ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import stat
import struct
import threading
import zlib

from bluepilot.system.bluetooth import dbc_brand

ROOT = Path(__file__).resolve().parents[3] / "opendbc_repo" / "opendbc" / "dbc"
MAX_FILES = 1024
MAX_FILE = 4 * 1024 * 1024
MAX_SCAN = 32 * 1024 * 1024
MAX_RAW = 512 * 1024
MAX_WIRE = 128 * 1024
CHUNK = 484
FAILED = 0xffffffff
_POOL = ThreadPoolExecutor(max_workers=1, thread_name_prefix="companion-dbc")
_IDLE = threading.Lock()
_MESSAGE = re.compile(r"BO_\s+(\d{1,10})\s+\w+\s*:\s*(\d{1,3})\b")
_DETAIL = re.compile(r"(?:CM_\s+(?:BO_|SG_)|VAL_|SIG_VALTYPE_|SG_MUL_VAL_)\s+(\d{1,10})\s")
Targets = frozenset[tuple[int, int]]


def _address(number: str) -> int:
  value = int(number)
  return value - 0x80000000 if 0x80000000 <= value <= 0x9fffffff else value


def _subset(text: str, targets: Targets) -> str:
  """Keep signal layout, mux metadata, comments and value tables. Never follow include directives."""
  lines = []
  metadata = []
  selected = set()
  inside = False
  for original in text.splitlines():
    line = original.strip()
    if line.startswith(("BO_ ", "BO_\t")):
      match = _MESSAGE.match(line)
      inside = False
      if match:
        key = _address(match[1]), int(match[2])
        if key in targets:
          inside = True
          selected.add(key[0])
          lines.append(line)
    elif inside and line.startswith(("SG_ ", "SG_\t")):
      lines.append(line)
    elif line.startswith(("CM_", "VAL_", "SIG_VALTYPE_", "SG_MUL_VAL_")):
      match = _DETAIL.match(line)
      if match:
        metadata.append((_address(match[1]), line))
  lines.extend(line for address, line in metadata if address in selected)
  return "\n".join(lines)


def _read(path: Path, remaining: int) -> bytes:
  # Recheck the open descriptor so a replaced leaf cannot redirect reads or block on a pipe.
  fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
  with os.fdopen(fd, "rb") as stream:
    info = os.fstat(fd)
    if not stat.S_ISREG(info.st_mode) or not 0 < info.st_size <= min(MAX_FILE, remaining):
      raise ValueError("Invalid definition file")
    body = stream.read(info.st_size + 1)
    if len(body) != info.st_size:
      raise ValueError("Definition changed")
    return body


def search(brand: str, targets: Targets) -> bytes:
  if brand not in dbc_brand.BRANDS or not targets or len(targets) > 8 or not ROOT.is_dir() or ROOT.is_symlink():
    raise ValueError("No definitions available")
  files = skipped = scanned = used = 0
  sources = []
  truncated = False

  def unreadable(_error):
    nonlocal skipped
    skipped += 1

  for folder, subdirs, names in os.walk(ROOT, onerror=unreadable, followlinks=False):
    subdirs[:] = sorted(d for d in subdirs if dbc_brand.normalize(d) in ("", brand) and not (Path(folder) / d).is_symlink())
    for name in sorted(names):
      if not name.lower().endswith(".dbc"):
        continue
      path = Path(folder) / name
      if not dbc_brand.includes(brand, path.relative_to(ROOT)):
        continue
      if files + skipped >= MAX_FILES or scanned >= MAX_SCAN:
        truncated = True
        break
      source = path.relative_to(ROOT).as_posix()
      try:
        if not re.fullmatch(r"[\w ./()+-]{1,190}", source):
          raise ValueError("Unsupported name")
        body = _read(path, MAX_SCAN - scanned)
        scanned += len(body)
        try:
          text = body.decode("utf-8-sig")
        except UnicodeDecodeError:
          text = body.decode("cp1252", errors="replace")
        subset = _subset(text, targets)
      except (OSError, ValueError):
        skipped += 1
        continue
      files += 1
      if subset:
        row = [source, subset]
        size = len(json.dumps(row, ensure_ascii=False).encode()) + 1
        if used + size > MAX_RAW - 256:
          truncated = True
          continue
        used += size
        sources.append(row)
    if files + skipped >= MAX_FILES or scanned >= MAX_SCAN:
      truncated = True
      break

  while True:
    result = {"v": 1, "brand": brand, "files": files, "skipped": skipped, "truncated": truncated, "sources": sources}
    data = json.dumps(result, ensure_ascii=False, separators=(",", ":")).encode()
    packed = zlib.compress(data, level=3)
    if len(packed) <= MAX_WIRE and len(data) <= MAX_RAW:
      return packed
    truncated = True
    del sources[len(sources) // 2:]


def failure(identifier: int, offset: int) -> bytes:
  return struct.pack(">III", identifier, offset, FAILED)


class Lookup:
  """One bounded result per session. A busy request never queues work behind a different scan."""
  def __init__(self):
    self.targets: Targets = frozenset()
    self.brand = ""
    self.job: Future[bytes] | None = None

  def page(self, identifier: int, offset: int, brand: str, targets: Targets) -> bytes:
    if brand != self.brand or targets != self.targets or self.job is None:
      if offset or not targets or brand not in dbc_brand.BRANDS:
        return failure(identifier, offset)
      if not _IDLE.acquire(blocking=False):
        return struct.pack(">III", identifier, 0, 0)
      try:
        self.job = _POOL.submit(search, brand, targets)
      except RuntimeError:
        _IDLE.release()
        return failure(identifier, offset)
      self.targets = targets
      self.brand = brand
      self.job.add_done_callback(lambda _: _IDLE.release())
    if not self.job.done():
      return struct.pack(">III", identifier, 0, 0)
    try:
      data = self.job.result()
    except Exception:
      return failure(identifier, offset)
    if offset >= len(data) or offset % CHUNK:
      return failure(identifier, offset)
    return struct.pack(">III", identifier, offset, len(data)) + data[offset:offset + CHUNK]
