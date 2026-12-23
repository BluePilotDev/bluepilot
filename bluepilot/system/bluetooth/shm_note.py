"""Small notes between the Companion's root service and the comma's UI (comma user), in /dev/shm.

One process writes a note whole (a new file renamed into place), the other reads it. /dev/shm is memory, so a note
never writes to the comma's storage, and everyone can write there: the writer never writes through a link left in its
place (O_EXCL, O_NOFOLLOW, and a rename replaces a link rather than what it points to), and the reader opens only a
regular file without following a link, reading at most LIMIT bytes. bpview_streaming.py's marker is written the same
way.
"""
import os
import stat

LIMIT = 4096


def write(path: str, text: str) -> bool:
  """Puts text at path whole. False when it could not."""
  tmp = f"{path}.{os.getpid()}.tmp"
  try:
    try:
      os.unlink(tmp)
    except FileNotFoundError:
      pass
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o644)
    try:
      os.write(fd, text.encode())
    finally:
      os.close(fd)
    os.replace(tmp, path)
    return True
  except OSError:
    return False


def read(path: str) -> str | None:
  """The note at path, or None: missing, not a regular file, or unreadable."""
  try:
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
  except OSError:
    return None
  try:
    if not stat.S_ISREG(os.fstat(fd).st_mode):
      return None
    return os.read(fd, LIMIT).decode(errors="replace")
  except OSError:
    return None
  finally:
    os.close(fd)


def remove(path: str) -> None:
  try:
    os.unlink(path)
  except OSError:
    pass
