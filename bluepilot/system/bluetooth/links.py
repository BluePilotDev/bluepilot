"""Which paired phones are connected to the parked comma right now, and how, for the comma's Companion page.

The Companion service notes a session each time it answers a command for a paired phone, and drops it when the session
closes. LINKS, in shared memory, holds the list. The service runs as root and the UI as the openpilot user, so the file
is readable by all. A session that stops sending commands drops out after IDLE_SECONDS, as the session itself does.
"""
import json
import os
import tempfile
import time
from threading import Lock

BLUETOOTH, WIFI, TAILSCALE = "bluetooth", "wifi", "tailscale"
IDLE_SECONDS = 180  # session.IDLE_SECONDS: how long a quiet session stays open
REFRESH_SECONDS = 20  # while nothing changes, rewrite no more often than this, to keep `seen` current

_lock = Lock()
_open: dict[int, dict] = {}
_written = 0.0


def path() -> str:
  """BP_COMPANION_LINKS moves it for tests."""
  return os.environ.get("BP_COMPANION_LINKS", "/dev/shm/bp_companion_links.json")


def _write(now: float) -> None:
  global _written
  entries = sorted(_open.values(), key=lambda entry: (entry["phone"], entry["via"]))
  target = path()
  folder = os.path.dirname(target) or "."
  try:
    fd, tmp = tempfile.mkstemp(prefix=".links", dir=folder)
  except OSError:
    return
  try:
    with os.fdopen(fd, "w") as f:
      json.dump(entries, f)
    os.chmod(tmp, 0o644)
    os.replace(tmp, target)
  except OSError:
    try:
      os.unlink(tmp)
    except OSError:
      pass
    return
  _written = now


def note(key: int, phone: str, via: str, now: float | None = None) -> None:
  """Session `key` (its id()) just answered a command for `phone` over `via`."""
  now = time.monotonic() if now is None else now
  with _lock:
    previous = _open.get(key)
    _open[key] = {"phone": phone, "via": via, "seen": now}
    if previous is None or previous["phone"] != phone or previous["via"] != via or now - _written >= REFRESH_SECONDS:
      _write(now)


def drop(key: int, now: float | None = None) -> None:
  with _lock:
    if _open.pop(key, None) is not None:
      _write(time.monotonic() if now is None else now)


def read(now: float | None = None) -> list[dict]:
  """The phones connected now: [{"phone", "via"}], one entry for each phone and link. Never raises."""
  now = time.monotonic() if now is None else now
  try:
    with open(path()) as f:
      entries = json.load(f)
  except (OSError, ValueError):
    return []
  if not isinstance(entries, list):
    return []
  result, seen = [], set()
  for entry in entries:
    if not isinstance(entry, dict):
      continue
    phone, via, when = entry.get("phone"), entry.get("via"), entry.get("seen")
    if (isinstance(phone, str) and via in (BLUETOOTH, WIFI, TAILSCALE) and isinstance(when, (int, float))
        and now - when <= IDLE_SECONDS + REFRESH_SECONDS and (phone, via) not in seen):
      seen.add((phone, via))
      result.append({"phone": phone, "via": via})
  return result
