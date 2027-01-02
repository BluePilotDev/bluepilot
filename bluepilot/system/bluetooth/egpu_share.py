"""The comma's external GPU badge (chestnut or JetLink, selfdrive/ui/bp/lib/egpu_badge.py), passed to BP view.

The UI decides the badge from its own state of the chestnut, which the Companion's root service can't build without
subscribing to the UI's services itself. So the UI shares what it draws (Share, from EgpuBadgeBP.update) while BP view
streams, and the Companion reads it into the onroad frame (read). The phone then shows the comma's own badge, with the
comma's badge setting (off, always, warnings only) already applied: None means no badge. In the icon style
(BPEgpuBadgeStyle) the UI also shares the eGPU icon's view (IconShare, from egpu_watts_icon.py), and the badge's
note says which style it draws, so the phone draws the same.
"""
import json
import re
import time

from . import shm_note  # relative: the UI imports this as openpilot.bluepilot.system.bluetooth
from .bpview_streaming import bp_view_streaming

NOTE = "/dev/shm/bp_egpu_badge"
ICON_NOTE = "/dev/shm/bp_egpu_icon"  # the eGPU icon's view, in the icon style
SHARE_SECONDS = 1.
FRESH_SECONDS = 3.
LEVELS = ("idle", "ready", "good", "warn", "fault")  # egpu_badge.Level, by value
STYLES = ("badge", "icon")  # egpu_badge.BadgeStyle, by value
ICON_MODES = ("running", "loading", "failed")


def as_dict(badge) -> dict | None:
  """egpu_badge.Badge as the phone reads it."""
  if badge is None:
    return None
  fill = badge.fill
  return {"level": LEVELS[int(badge.level)] if 0 <= int(badge.level) < len(LEVELS) else "idle",
          "text": str(badge.text)[:12], "label": str(badge.label)[:16],
          "fill": round(min(max(float(fill), 0.), 1.), 3) if fill is not None else None, "outline": bool(badge.outline)}


class _Writer:
  """A note written at most once a SHARE_SECONDS, only while BP view streams."""

  def __init__(self, path: str, streaming):
    self.path = path
    self._streaming = streaming
    self._next = 0.

  def write(self, payload: dict, now: float | None) -> None:
    now = time.monotonic() if now is None else now
    if now < self._next:
      return
    self._next = now + SHARE_SECONDS
    if not self._streaming():
      return
    shm_note.write(self.path, json.dumps({"at": now, **payload}, separators=(",", ":")))


class Share:
  """The UI's side of the badge: update(badge, style) every frame. The badge goes in either style (BPEgpuBadgeStyle),
  and the style with it, so BP view draws what the comma draws: the badge, or the icon IconShare sends."""

  def __init__(self, path: str = NOTE, streaming=bp_view_streaming):
    self._writer = _Writer(path, streaming)

  def update(self, badge, now: float | None = None, style: str = "badge") -> None:
    self._writer.write({"badge": as_dict(badge), "style": style if style in STYLES else "badge"}, now)


class IconShare:
  """The UI's side of the eGPU icon (mici/onroad/egpu_watts_icon.py): update(view) every frame with
  egpu_watts.icon_view's dict, or None while it shows nothing (the badge style, or nothing to show)."""

  def __init__(self, path: str = ICON_NOTE, streaming=bp_view_streaming):
    self._writer = _Writer(path, streaming)

  def update(self, view: dict | None, now: float | None = None) -> None:
    self._writer.write({"icon": view}, now)


def _fresh(path: str, now: float | None) -> dict | None:
  """The note at `path`, if it was shared in the last FRESH_SECONDS."""
  text = shm_note.read(path)
  if text is None:
    return None
  try:
    note = json.loads(text)
    age = (time.monotonic() if now is None else now) - float(note["at"])
  except (ValueError, TypeError, KeyError):
    return None
  return note if isinstance(note, dict) and 0. <= age < FRESH_SECONDS else None


def read(path: str = NOTE, now: float | None = None) -> dict | None:
  """The Companion's side: the badge the UI last shared, if it shared one in the last FRESH_SECONDS."""
  note = _fresh(path, now)
  badge = note.get("badge") if note is not None else None
  if not isinstance(badge, dict):
    return None
  level, fill = badge.get("level"), badge.get("fill")
  if level not in LEVELS:
    return None
  return {"level": level, "text": str(badge.get("text", ""))[:12], "label": str(badge.get("label", ""))[:16],
          "fill": round(min(max(float(fill), 0.), 1.), 3) if isinstance(fill, (int, float)) else None,
          "outline": bool(badge.get("outline"))}


def read_style(path: str = NOTE, now: float | None = None) -> str:
  """The style the comma draws its external GPU in, "badge" or "icon"; "badge" without a fresh note (as older UIs)."""
  note = _fresh(path, now)
  style = note.get("style") if note is not None else None
  return style if style in STYLES else "badge"


def read_icon(path: str = ICON_NOTE, now: float | None = None) -> dict | None:
  """The eGPU icon the UI last shared, if fresh: mode (running, loading, failed), link (JetLink's), text (the wattage,
  LINK, or what JetLink connects to), temp and tempColor (the temperature, or JetLink's USB line), usage (the load bar, 0-1, None without one) and
  caption (under the icon: why it failed, LOADING, or JetLink's state)."""
  note = _fresh(path, now)
  view = note.get("icon") if note is not None else None
  if not isinstance(view, dict) or view.get("mode") not in ICON_MODES:
    return None
  color, usage = view.get("tempColor"), view.get("usage")
  return {"mode": view["mode"], "link": bool(view.get("link")), "text": str(view.get("text", ""))[:8],
          "temp": str(view.get("temp", ""))[:12],
          "tempColor": color if isinstance(color, str) and re.fullmatch(r"#[0-9a-f]{6}", color) else "#ffffff",
          "usage": round(min(max(float(usage), 0.), 1.), 3) if isinstance(usage, (int, float)) else None,
          "caption": str(view.get("caption", ""))[:16]}
