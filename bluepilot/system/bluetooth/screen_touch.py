"""Taps and drags from a paired Companion phone on the comma's screen, while parked.

The phone draws the screen mirror (screen.py) and sends what its finger does to the same Wi-Fi listener:
POST /api/companion/screen/touch with the grant's token, its body sealed with the grant's key (open_touch). Only a
grant from the parked session may touch, and only while that session holds (ScreenGrant's touch check), so a driving
session's mirror stays look-only.

The Companion service appends each touch to QUEUE in shared memory: a header (magic, how many touches were ever
written), then a ring of RING touches. The UI reads the new ones every frame (TouchReader, hooked into
application.py) and hands them to its widgets as touches on the first touch slot, so buttons, scrolling and the
keyboard work as they do under a finger. Only a QUEUE owned by root, as the Companion service runs, counts, and a touch
older than MAX_AGE_SECONDS is dropped, so nothing queued before the UI started replays.

Positions are fractions of the screen's width and height, so one phone gesture fits the comma 3X and the comma four.
"""
import errno
import json
import os
import struct
import time

QUEUE = "/dev/shm/bp_screen_touch"
MAGIC = b"BPST"
HEADER = struct.Struct("<4sQ")  # magic, touches ever written
TOUCH = struct.Struct("<QffB7x")  # CLOCK_MONOTONIC ns, x and y as fractions, kind
RING = 64
DOWN, MOVE, UP = 0, 1, 2
MAX_AGE_SECONDS = 1.0
MAX_TOUCHES = 64  # in one request
MAX_SPAN_MS = 2_000  # the earliest touch of a request, before its last
TOUCH_AAD = b"BluePilot Companion screen touch"
SIZE = HEADER.size + RING * TOUCH.size


def _open(path, flags, mode=0o644):
  try:
    return os.open(path, flags | os.O_NOFOLLOW | os.O_CLOEXEC, mode)
  except OSError as error:
    if error.errno != errno.ELOOP:
      raise
  # A link someone left in /dev/shm: never follow it.
  os.unlink(path)
  return os.open(path, flags | os.O_NOFOLLOW | os.O_CLOEXEC, mode)


def parse(payload):
  """(counter, [(kind, x, y, offset ms), ...]) from the phone's opened JSON, or ValueError.

  offset ms is each touch's time before the request's last one: a batch arrives at once, and scrolling reads speed from
  the spacing of the touches."""
  value = json.loads(payload)
  counter, touches = value.get("n"), value.get("touches")
  if not isinstance(counter, int) or isinstance(counter, bool) or counter < 1 or not isinstance(touches, list):
    raise ValueError("Invalid touch request")
  if not 0 < len(touches) <= MAX_TOUCHES:
    raise ValueError("Invalid touch request")
  parsed = []
  for touch in touches:
    if not isinstance(touch, list) or len(touch) != 4:
      raise ValueError("Invalid touch")
    kind, x, y, offset = touch
    if kind not in (DOWN, MOVE, UP) or isinstance(kind, bool):
      raise ValueError("Invalid touch")
    if not all(isinstance(value, (int, float)) and not isinstance(value, bool) for value in (x, y, offset)):
      raise ValueError("Invalid touch")
    if not (0 <= x <= 1 and 0 <= y <= 1 and 0 <= offset <= MAX_SPAN_MS):
      raise ValueError("Invalid touch")
    parsed.append((kind, float(x), float(y), float(offset)))
  return counter, parsed


def write(touches, path=None, now_ns=None):
  """Append (kind, x, y, offset ms) touches to the queue, stamped back from now by their offsets."""
  now = time.monotonic_ns() if now_ns is None else now_ns
  fd = _open(path or QUEUE, os.O_RDWR | os.O_CREAT)
  try:
    if os.fstat(fd).st_size != SIZE:
      os.ftruncate(fd, SIZE)
    head = os.pread(fd, HEADER.size, 0)
    magic, count = HEADER.unpack(head) if len(head) == HEADER.size else (b"", 0)
    if magic != MAGIC:
      count = 0
    for kind, x, y, offset in touches:
      stamp = now - int(offset * 1_000_000)
      os.pwrite(fd, TOUCH.pack(stamp, x, y, kind), HEADER.size + (count % RING) * TOUCH.size)
      count += 1
    # The count goes last: a reader never sees a touch before it is whole.
    os.pwrite(fd, HEADER.pack(MAGIC, count), 0)
  finally:
    os.close(fd)


class TouchReader:
  """The UI's side: the phone's touches since the last read, as (pressed, released, down, x, y, seconds).

  It never raises into the render loop. With no queue it looks again every REOPEN_SECONDS."""
  REOPEN_SECONDS = 0.5

  def __init__(self, path=None, root_uid=0):
    self.local_only = False
    self._path = path or QUEUE
    self._root_uid = root_uid
    self._fd = None
    self._inode = None
    self._seen = None
    self._next_open = 0.

  def _reopen(self, now):
    if self._fd is not None and now < self._next_open:
      return
    self._next_open = now + self.REOPEN_SECONDS
    try:
      stat = os.stat(self._path, follow_symlinks=False)
    except OSError:
      self.close()
      return
    if self._fd is not None and stat.st_ino == self._inode:
      return
    self.close()
    try:
      fd = os.open(self._path, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC)
    except OSError:
      return
    opened = os.fstat(fd)
    if opened.st_uid != self._root_uid:
      os.close(fd)
      return
    self._fd, self._inode, self._seen = fd, opened.st_ino, None

  def close(self):
    if self._fd is not None:
      os.close(self._fd)
    self._fd = self._inode = self._seen = None

  def read(self, width, height, now_ns=None):
    try:
      return self._read(width, height, time.monotonic_ns() if now_ns is None else now_ns)
    except (OSError, struct.error):
      self.close()
      return []

  def _read(self, width, height, now):
    self._reopen(now / 1e9)
    if self._fd is None:
      return []
    magic, count = HEADER.unpack(os.pread(self._fd, HEADER.size, 0))
    if magic != MAGIC:
      return []
    if self._seen is None or count < self._seen:
      # A queue the UI has not read yet, or one the service started over: the age check below keeps only touches
      # from the last MAX_AGE_SECONDS, so the tap that made the queue still lands and nothing older replays.
      self._seen = 0
    first = max(self._seen, count - RING)
    self._seen = count
    if self.local_only:
      # Consume mirrored input during physical confirmations so it cannot replay after the prompt closes.
      return []
    events = []
    for index in range(first, count):
      stamp, x, y, kind = TOUCH.unpack(os.pread(self._fd, TOUCH.size, HEADER.size + (index % RING) * TOUCH.size))
      if not 0 <= now - stamp <= MAX_AGE_SECONDS * 1e9 or kind not in (DOWN, MOVE, UP):
        continue
      events.append((kind == DOWN, kind == UP, kind != UP, min(max(x, 0.), 1.) * width, min(max(y, 0.), 1.) * height,
                     stamp / 1e9))
    return events
