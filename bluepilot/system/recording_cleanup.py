"""Coordinate recording moves and removals across device processes."""
from contextlib import contextmanager
import fcntl
import os
import shutil
import stat


def _lock_path():
  from bluepilot.system.recording_retention import MARKERS

  return MARKERS.parent / "recording-changes.lock"


@contextmanager
def recording_change_lock(*, blocking: bool = True):
  path = _lock_path()
  path.parent.mkdir(parents=True, exist_ok=True)
  fd = os.open(path, os.O_CREAT | os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, 0o644)
  try:
    if not stat.S_ISREG(os.fstat(fd).st_mode):
      raise OSError("Recording change lock is not a regular file")
    flags = fcntl.LOCK_EX if blocking else fcntl.LOCK_EX | fcntl.LOCK_NB
    fcntl.flock(fd, flags)
    yield
  finally:
    os.close(fd)


def segment_busy(path):
  try:
    return any(name.endswith(".lock") for name in os.listdir(path))
  except FileNotFoundError:
    return True


def cleanup_remove(path):
  with recording_change_lock():
    if segment_busy(path):
      raise OSError("Recording segment changed or is in use")
    shutil.rmtree(path)


def cleanup_move(path, destination):
  with recording_change_lock():
    if segment_busy(path):
      raise OSError("Recording segment changed or is in use")
    shutil.move(path, destination)
