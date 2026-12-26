"""Recent camera previews held by the parked Companion process."""
from collections import OrderedDict
from mmap import mmap
from threading import Lock

PreviewKey = tuple[str, str, bytes]


class PreviewCache:
  def __init__(self, byte_limit=24 * 1024 * 1024):
    self._files: OrderedDict[PreviewKey, bytes | mmap] = OrderedDict()
    self._bytes = 0
    self._limit = byte_limit
    self._lock = Lock()

  def get(self, key: PreviewKey) -> bytes | mmap | None:
    with self._lock:
      data = self._files.get(key)
      if data is not None:
        self._files.move_to_end(key)
      return data

  def put(self, key: PreviewKey, data: bytes | mmap) -> None:
    if len(data) > self._limit:
      return
    with self._lock:
      self._bytes -= len(self._files.pop(key, b""))
      self._files[key] = data
      self._bytes += len(data)
      while self._bytes > self._limit:
        _, evicted = self._files.popitem(last=False)
        self._bytes -= len(evicted)

  def usage(self) -> dict[str, int]:
    with self._lock:
      return {"count": len(self._files), "bytes": self._bytes, "limit": self._limit}

  def clear(self) -> dict[str, int]:
    with self._lock:
      removed = {"count": len(self._files), "bytes": self._bytes}
      self._files.clear()
      self._bytes = 0
      return removed


PREVIEWS = PreviewCache()
