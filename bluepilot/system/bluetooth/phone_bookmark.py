"""BP view's bookmark button: the phone marks this moment of the drive, as the comma's own bookmark button does.

A bookmark changes nothing the car does: the comma's UI publishes bookmarkButton and userBookmark, and loggerd keeps
the segment. Only the UI may publish them: msgq allows one publisher per service, and a second one (this root service)
would take the queue from the UI, whose next bookmark would then fail. So the Companion leaves a request in /dev/shm
(request) and the UI, which reads it every frame (Watch), presses its own button.

The note holds the request's time on the monotonic clock, which every process on the comma shares. The UI takes a
request once, and only while it is fresh: a stale note left behind never bookmarks a later drive.
"""
import time

from . import shm_note  # relative: the UI imports this as openpilot.bluepilot.system.bluetooth

NOTE = "/dev/shm/bp_view_bookmark"
MIN_GAP_SECONDS = 2.  # one bookmark per press, however the phone repeats it
FRESH_SECONDS = 3.
POLL_SECONDS = .2


def request(path: str = NOTE, now: float | None = None) -> bool:
  """The Companion's side: asks the UI to bookmark now."""
  now = time.monotonic() if now is None else now
  return shm_note.write(path, f"{now!r}\n")


def _stamp(path: str) -> float | None:
  text = shm_note.read(path)
  try:
    return float(text) if text is not None else None
  except ValueError:
    return None


class Watch:
  """The UI's side: poll() once a frame is True once for each fresh request."""

  def __init__(self, path: str = NOTE, now: float | None = None):
    self.path = path
    self._next = 0.
    self._taken = _stamp(path)  # whatever is there already was for an earlier run of the UI

  def poll(self, now: float | None = None) -> bool:
    now = time.monotonic() if now is None else now
    if now < self._next:
      return False
    self._next = now + POLL_SECONDS
    stamp = _stamp(self.path)
    if stamp is None or stamp == self._taken:
      return False
    self._taken = stamp
    return 0. <= now - stamp < FRESH_SECONDS
