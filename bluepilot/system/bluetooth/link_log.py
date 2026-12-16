"""A short record, kept across reboots, of how a phone reached the comma while driving.

The journal is held in memory and a reboot clears it, so a drive whose BP view never connected left nothing to read. Each
line is one step: a Bluetooth session, a camera grant or why there was none, the phone's hotspot join, the camera offer and
how its stream ended. The Companion log viewer lists this file (log_sources.LOG_FILE_PATTERNS). Lines carry no network
names, keys or locations: only addresses on the local network, reasons and counts.
"""
from datetime import UTC, datetime
import os
from threading import Lock

from bluepilot.system.bluetooth import setup

PATH = setup.STATE / "companion-link.log"
MAX_BYTES = 128 * 1024
_LOCK = Lock()


def note(text, path=None):
  """Append one line; never raises, so a full disk or a missing folder cannot stop a camera or a join."""
  target = path or PATH
  line = f"{datetime.now(UTC).strftime('%Y-%m-%dT%H:%M:%SZ')} {text.replace(chr(10), ' ')}\n"
  try:
    with _LOCK:
      try:
        size = target.stat().st_size
      except FileNotFoundError:
        size = 0
      if size + len(line) > MAX_BYTES:
        # Keep the newer half: whole lines only.
        data = target.read_bytes()[-MAX_BYTES // 2:]
        data = data[data.find(b"\n") + 1:]
        temporary = target.with_suffix(".tmp")
        with os.fdopen(os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "wb") as handle:
          handle.write(data)
        os.replace(temporary, target)
      descriptor = os.open(target, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o600)
      with os.fdopen(descriptor, "a") as handle:
        handle.write(line)
  except OSError:
    pass
