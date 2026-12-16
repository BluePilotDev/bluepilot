"""The comma's external GPU badge (chestnut or JetLink, selfdrive/ui/bp/lib/egpu_badge.py), passed to BP view.

The UI decides the badge from its own state of the chestnut, which the Companion's root service can't build without
subscribing to the UI's services itself. So the UI shares what it draws (Share, from EgpuBadgeBP.update) while BP view
streams, and the Companion reads it into the onroad frame (read). The phone then shows the comma's own badge, with the
comma's badge setting (off, always, warnings only) already applied: None means no badge.
"""
import json
import time

from . import shm_note  # relative: the UI imports this as openpilot.bluepilot.system.bluetooth
from .bpview_streaming import bp_view_streaming

NOTE = "/dev/shm/bp_egpu_badge"
SHARE_SECONDS = 1.
FRESH_SECONDS = 3.
LEVELS = ("idle", "ready", "good", "warn", "fault")  # egpu_badge.Level, by value


def as_dict(badge) -> dict | None:
  """egpu_badge.Badge as the phone reads it."""
  if badge is None:
    return None
  fill = badge.fill
  return {"level": LEVELS[int(badge.level)] if 0 <= int(badge.level) < len(LEVELS) else "idle",
          "text": str(badge.text)[:12], "label": str(badge.label)[:16],
          "fill": round(min(max(float(fill), 0.), 1.), 3) if fill is not None else None, "outline": bool(badge.outline)}


class Share:
  """The UI's side: update(badge) every frame; the note is written at most once a SHARE_SECONDS, only while BP view
  streams."""

  def __init__(self, path: str = NOTE, streaming=bp_view_streaming):
    self.path = path
    self._streaming = streaming
    self._next = 0.

  def update(self, badge, now: float | None = None) -> None:
    now = time.monotonic() if now is None else now
    if now < self._next:
      return
    self._next = now + SHARE_SECONDS
    if not self._streaming():
      return
    shm_note.write(self.path, json.dumps({"at": now, "badge": as_dict(badge)}, separators=(",", ":")))


def read(path: str = NOTE, now: float | None = None) -> dict | None:
  """The Companion's side: the badge the UI last shared, if it shared one in the last FRESH_SECONDS."""
  text = shm_note.read(path)
  if text is None:
    return None
  try:
    note = json.loads(text)
    age = (time.monotonic() if now is None else now) - float(note["at"])
    badge = note["badge"]
  except (ValueError, TypeError, KeyError):
    return None
  if not 0. <= age < FRESH_SECONDS or not isinstance(badge, dict):
    return None
  level, fill = badge.get("level"), badge.get("fill")
  if level not in LEVELS:
    return None
  return {"level": level, "text": str(badge.get("text", ""))[:12], "label": str(badge.get("label", ""))[:16],
          "fill": round(min(max(float(fill), 0.), 1.), 3) if isinstance(fill, (int, float)) else None,
          "outline": bool(badge.get("outline"))}
