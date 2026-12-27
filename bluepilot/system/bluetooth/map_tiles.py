"""Read only complete mapd downloads over a parked, paired local Wi-Fi session.

Command 133 takes no path. Argument zero starts a snapshot and returns its manifest.
Consecutive arguments return a big-endian tile number, size, offset and packed data.
After the last block a final read confirms the download is still current. An empty
reply abandons the copy without closing the phone's other parked tools.
"""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import stat
import struct

from bluepilot.system.bluetooth import maps

BLOCK = 256 * 1024
HEADER = struct.Struct(">III")
MAX_REPLY = BLOCK + HEADER.size
MAX_TILE = 32 << 20
MAX_TILES = 65536
MAX_BYTES = 16 << 30


@contextmanager
def _directory(name, parent=None):
  fd = os.open(name, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=parent)
  try:
    yield fd
  finally:
    os.close(fd)


def _stamp(info):
  if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or not 0 < info.st_size <= MAX_TILE:
    raise ValueError("Unavailable map tile")
  return info.st_dev, info.st_ino, info.st_mtime_ns, info.st_size


def _groups(parent, limit):
  with os.scandir(parent) as entries:
    for entry in entries:
      if entry.name.lstrip("-").isdigit() and len(entry.name) <= 4:
        number = int(entry.name)
        if str(number) == entry.name and -limit <= number < limit and number % 2 == 0:
          yield number


def _path(number):
  y, x = divmod(number, 1440)
  lat, lon = y / 4 - 90, x / 4 - 180
  return str(y // 8 * 2 - 90), str(x // 8 * 2 - 180), f"{lat:.6f}_{lon:.6f}_{lat + .25:.6f}_{lon + .25:.6f}"


def _inventory(root):
  tiles = {}
  with _directory(root) as base:
    for lat in _groups(base, 90):
      with _directory(str(lat), base) as row:
        for lon in _groups(row, 180):
          with _directory(str(lon), row) as folder, os.scandir(folder) as entries:
            for entry in entries:
              fields = entry.name.split("_")
              if len(fields) != 4:
                continue
              y, x = float(fields[0]), float(fields[1])
              if not lat <= y < lat + 2 or not lon <= x < lon + 2:
                continue
              number = int((y + 90) * 4) * 1440 + int((x + 180) * 4)
              if _path(number)[2] != entry.name:
                continue
              tiles[number] = _stamp(entry.stat(follow_symlinks=False))
              if len(tiles) > MAX_TILES:
                raise ValueError("Too many tiles")
  return tiles


def _revision(params):
  status = maps.snapshot(params)
  if (not status["parked"] or not status["downloadedAt"] or not status["country"] or
      any(status[key] for key in ("pending", "downloading", "deleting", "failed", "outdated"))):
    raise ValueError("Download unavailable")
  return status["country"]["code"], (status["state"] or {}).get("code"), status["downloadedAt"], status["version"]


def _read(root, number, stamp, offset):
  lat, lon, name = _path(number)
  with _directory(root) as base, _directory(lat, base) as row, _directory(lon, row) as folder:
    fd = os.open(name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=folder)
    try:
      if _stamp(os.fstat(fd)) != stamp:
        raise ValueError("Tile changed")
      size = min(BLOCK, stamp[-1] - offset)
      block = os.pread(fd, size, offset)
      if len(block) != size or _stamp(os.fstat(fd)) != stamp:
        raise ValueError("Tile changed")
      return HEADER.pack(number, stamp[-1], offset) + block
    finally:
      os.close(fd)


def _stream(params, root: Path):
  revision = _revision(params)
  tiles = _inventory(root)
  total = sum(stamp[-1] for stamp in tiles.values())
  if not 0 < total <= MAX_BYTES or _revision(params) != revision:
    raise ValueError("Download unavailable")
  country, state, downloaded, version = revision
  yield json.dumps({"revision": 1, "country": country, "state": state, "downloadedAt": downloaded, "version": version,
                    "tiles": len(tiles), "bytes": total}, allow_nan=False).encode()
  for number, stamp in sorted(tiles.items()):
    for offset in range(0, stamp[-1], BLOCK):
      if _revision(params) != revision:
        raise ValueError("Download changed")
      block = _read(root, number, stamp, offset)
      if _revision(params) != revision:
        raise ValueError("Download changed")
      yield block
  if _inventory(root) != tiles or _revision(params) != revision:
    raise ValueError("Download changed")
  yield b"\x01"


class Copy:
  def __init__(self, params):
    self.stream = _stream(params, maps._offline())
    self.page = 0

  def read(self, page):
    if page == self.page:
      self.page += 1
      try:
        return next(self.stream)
      except (StopIteration, ValueError, OSError):
        pass
    self.stream.close()
    return b""
