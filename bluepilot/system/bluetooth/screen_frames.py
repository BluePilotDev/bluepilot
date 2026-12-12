"""The comma's screen, handed from the UI process to the Companion service while a paired phone mirrors it.

The Companion service writes REQUEST each time the phone asks for a frame: the time it asked (CLOCK_MONOTONIC, which every
process shares) and whether it wants the comma's own screen dark while driving. For ACTIVE_SECONDS after, the UI copies its framebuffer
into FRAMES every FRAME_INTERVAL: a header, then the pixels as the UI holds them (RGBA, rows bottom-up), halved when
wider than MAX_WIDTH (the comma 3X). The UI never encodes: that runs in the Companion service, off the render thread.
The header's sequence is odd while a copy is under way, so a reader can tell a torn frame and read again.

Only a REQUEST owned by root, which is how the Companion service runs, can turn the comma's screen dark.
"""
import errno
import mmap
import os
import struct
import time

import numpy as np

REQUEST = "/dev/shm/bp_screen_mirror_request"
FRAMES = "/dev/shm/bp_screen_mirror"
ACTIVE_SECONDS = 2.0
FRAME_INTERVAL = 0.2
POLL_INTERVAL = 0.25
MAX_WIDTH = 1280
ASKED = struct.Struct("<QB")  # CLOCK_MONOTONIC ns, dark
HEADER = struct.Struct("<4sQIIQ")  # magic, sequence, width, height, CLOCK_MONOTONIC ns of the copy
MAGIC = b"BPSM"
MAX_PIXELS = 2160 * 1080


def _open(path, flags, mode=0o600):
  try:
    return os.open(path, flags | os.O_NOFOLLOW | os.O_CLOEXEC, mode)
  except OSError as error:
    if error.errno != errno.ELOOP:
      raise
  # A link someone left in /dev/shm: never follow it.
  os.unlink(path)
  return os.open(path, flags | os.O_NOFOLLOW | os.O_CLOEXEC, mode)


def request(dark, path=None, now_ns=None):
  """Ask the UI for frames for the next ACTIVE_SECONDS. Called by the Companion service on every frame request."""
  fd = _open(path or REQUEST, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
  try:
    os.write(fd, ASKED.pack(time.monotonic_ns() if now_ns is None else now_ns, bool(dark)))
  finally:
    os.close(fd)


def stop(path=None):
  try:
    os.unlink(path or REQUEST)
  except FileNotFoundError:
    pass


class Requested:
  """What the phone asked of the UI, read from REQUEST at most every POLL_INTERVAL."""

  def __init__(self, path=None, root_uid=0):
    self._path = path or REQUEST
    self._root_uid = root_uid
    self._next = 0.
    self._modified = None
    self._asked = (0, False)
    self._owner = None
    self.active = False
    self.dark = False

  def poll(self, now):
    if now < self._next:
      return self.active
    self._next = now + POLL_INTERVAL
    try:
      stat = os.stat(self._path, follow_symlinks=False)
    except OSError:
      self.active = self.dark = False
      self._modified = None
      return False
    if (stat.st_ino, stat.st_mtime_ns) != self._modified:
      self._modified = (stat.st_ino, stat.st_mtime_ns)
      self._owner = stat.st_uid
      try:
        fd = os.open(self._path, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC)
        try:
          content = os.read(fd, ASKED.size)
        finally:
          os.close(fd)
        stamp, dark = ASKED.unpack(content)
        self._asked = stamp, bool(dark)
      except (OSError, struct.error):
        self._asked = (0, False)
    stamp, dark = self._asked
    self.active = 0 <= time.monotonic_ns() - stamp < ACTIVE_SECONDS * 1e9
    self.dark = self.active and dark and self._owner == self._root_uid
    return self.active


def frame_size(width, height):
  return (width // 2, height // 2) if width > MAX_WIDTH else (width, height)


class FrameWriter:
  """The UI's side: copies a framebuffer into FRAMES."""

  def __init__(self, path=None):
    self._path = path or FRAMES
    self._map = None
    self._pixels = None
    self._size = None
    self._sequence = 0

  def write(self, screen, now_ns=None):
    height, width = screen.shape[:2]
    out_width, out_height = frame_size(width, height)
    if self._size != (out_width, out_height):
      self.close()
      fd = _open(self._path, os.O_RDWR | os.O_CREAT)
      try:
        os.ftruncate(fd, HEADER.size + out_width * out_height * 4)
        self._map = mmap.mmap(fd, HEADER.size + out_width * out_height * 4)
      finally:
        os.close(fd)
      self._pixels = np.frombuffer(self._map, np.uint32, out_width * out_height, HEADER.size).reshape(out_height, out_width)
      self._size = (out_width, out_height)
    assert self._map is not None and self._pixels is not None
    # One 32-bit pixel at a time: about ten times faster than striding over the four bytes.
    source = screen.view(np.uint32).reshape(height, width)
    stamp = time.monotonic_ns() if now_ns is None else now_ns
    HEADER.pack_into(self._map, 0, MAGIC, self._sequence + 1, out_width, out_height, stamp)
    np.copyto(self._pixels, source[::2, ::2] if out_width != width else source)
    self._sequence += 2
    HEADER.pack_into(self._map, 0, MAGIC, self._sequence, out_width, out_height, stamp)

  def close(self, remove=False):
    self._pixels = None
    if self._map is not None:
      self._map.close()
      self._map = None
    self._size = None
    if remove:
      # Leave no copy of the screen behind once nobody watches.
      try:
        os.unlink(self._path)
      except FileNotFoundError:
        pass

  @property
  def open(self):
    return self._map is not None


class FrameReader:
  """The Companion service's side: the newest whole frame in FRAMES."""

  def __init__(self, path=None):
    self._path = path or FRAMES
    self._map = None
    self._inode = None

  def _mapped(self):
    try:
      stat = os.stat(self._path, follow_symlinks=False)
    except OSError:
      self.close()
      return None
    if self._map is None or self._inode != (stat.st_ino, stat.st_size):
      self.close()
      if stat.st_size < HEADER.size:
        return None
      fd = os.open(self._path, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC)
      try:
        self._map = mmap.mmap(fd, stat.st_size, prot=mmap.PROT_READ)
      finally:
        os.close(fd)
      self._inode = (stat.st_ino, stat.st_size)
    return self._map

  def header(self):
    """(sequence, width, height, copied at ns) of the frame in FRAMES, or None."""
    mapped = self._mapped()
    if mapped is None:
      return None
    magic, sequence, width, height, stamp = HEADER.unpack_from(mapped, 0)
    if magic != MAGIC or not 0 < width * height <= MAX_PIXELS or HEADER.size + width * height * 4 > len(mapped):
      return None
    return sequence, width, height, stamp

  def read(self):
    """(sequence, width, height, copied at ns, RGBA bytes with rows bottom-up), or None while none is whole."""
    for _ in range(3):
      head = self.header()
      if head is None:
        return None
      sequence, width, height, stamp = head
      if sequence % 2 == 0:
        assert self._map is not None
        pixels = self._map[HEADER.size:HEADER.size + width * height * 4]
        if self.header() == head:
          return sequence, width, height, stamp, pixels
      time.sleep(.003)
    return None

  def close(self):
    if self._map is not None:
      self._map.close()
      self._map = None
    self._inode = None
