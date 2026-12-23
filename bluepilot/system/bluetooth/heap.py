"""Give the Companion service's freed memory back to the system.

AGNOS caps every background service at 128 MiB (/usr/lib/systemd/system/service.d/background.conf) and the Companion
service idles near 70 MiB. glibc keeps what a thread frees in that thread's arena, for the next allocation there: every
BP View stream runs on a thread of its own and frees tens of MiB when it ends (two minutes of playback, the WebRTC
buffers), and on 2026-12-17 five parked playbacks in a row left the service at its cap with nothing in use. It could not
start a thread to answer the phone on Wi-Fi, on the tailnet or over Bluetooth, so the phone went from one to the next,
until the kernel killed the service 18 minutes later. malloc_trim(0) returns the free pages of every arena.
"""
import ctypes
from threading import Lock
import time

TRIM_SECONDS = 60.

_lock = Lock()
_libc: ctypes.CDLL | bool | None = None
_last = 0.


def _trim_function():
  global _libc
  if _libc is None:
    try:
      _libc = ctypes.CDLL("libc.so.6")
      _libc.malloc_trim.argtypes = [ctypes.c_size_t]
    except (OSError, AttributeError):  # not glibc: macOS in tests, or musl
      _libc = False
  return _libc.malloc_trim if _libc else None


def release() -> bool:
  """Return the free pages now. False where there is no malloc_trim."""
  trim = _trim_function()
  if trim is None:
    return False
  global _last
  with _lock:
    trim(0)
    _last = time.monotonic()
  return True


def release_now_and_then(now: float | None = None) -> bool:
  """For a loop: return the free pages at most once every TRIM_SECONDS."""
  if (time.monotonic() if now is None else now) - _last < TRIM_SECONDS:
    return False
  return release()
