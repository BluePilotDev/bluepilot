"""Whether BP view is streaming, and separately whether the paired phone is showing the drive.

The camera stream (camera.py, in the Companion's root service) refreshes one marker while sending frames. The onroad
view reads a second marker refreshed only with recent foreground receipts. Each holds the time of its last refresh on
the monotonic clock, which every process on the comma shares, and one older than FRESH_SECONDS counts as no stream: a
worker that dies mid-stream can't leave the screen dimmed. It is in /dev/shm, memory: refreshing it every second never
writes to the comma's storage.
"""
import os
import stat
import time

MARKER = "/dev/shm/bp_view_streaming"
PRESENTING = "/dev/shm/bp_view_presenting"
BEAT_SECONDS = 1.
FRESH_SECONDS = 3.


class StreamingBeat:
  """The camera stream's side: beat() for each frame sent (the marker is refreshed at most once a BEAT_SECONDS),
  end() when the stream ends."""

  def __init__(self, path=MARKER):
    self.path = path
    self._last = None
    self._made = False

  def beat(self, now=None):
    now = time.monotonic() if now is None else now
    if self._last is not None and now - self._last < BEAT_SECONDS:
      return
    self._last = now
    tmp = f"{self.path}.{os.getpid()}.tmp"
    try:
      # A new file put in place whole: a reader never sees half of it. The stream runs as root and /dev/shm is
      # everyone's: O_EXCL and O_NOFOLLOW never write through a link left there, and a rename replaces a link, not
      # what it points to.
      try:
        os.unlink(tmp)
      except FileNotFoundError:
        pass
      fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o644)
      try:
        os.write(fd, f"{now!r}\n".encode())  # whole: rounded up, a fresh marker would read as from the future
      finally:
        os.close(fd)
      os.replace(tmp, self.path)
      self._made = True
    except OSError:
      pass  # the comma's screen keeps its usual view: nothing the stream needs

  def end(self):
    """Removes the marker this stream made; another stream's is left alone."""
    self._last = None
    if not self._made:
      return
    self._made = False
    try:
      os.unlink(self.path)
    except OSError:
      pass


def bp_view_presenting(path=PRESENTING, now=None) -> bool:
  """A stopped sender cannot keep the display hidden even if it never cleans up its marker."""
  return bp_view_streaming(path, now, fresh_seconds=2.)


def bp_view_streaming(path=MARKER, now=None, *, fresh_seconds=FRESH_SECONDS, owner=None) -> bool:
  """True while the marker was refreshed in the freshness window."""
  try:
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
  except OSError:
    return False
  try:
    info = os.fstat(fd)
    if not stat.S_ISREG(info.st_mode) or (owner is not None and info.st_uid != owner):
      return False
    refreshed = float(os.read(fd, 64))
  except (OSError, ValueError):
    return False
  finally:
    os.close(fd)
  age = (time.monotonic() if now is None else now) - refreshed
  return 0. <= age < fresh_seconds
