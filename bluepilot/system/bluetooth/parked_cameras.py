"""The comma's cameras for a paired phone, parked or driving.

Parked, the manager runs neither the cameras nor their encoders; driving, it runs the cameras but not the livestream
encoder (stream_encoderd: road, wide road and cabin, H.264 at 1152x720 on the comma 3X). While a phone watches, the
Companion service keeps REQUEST fresh, and wanted() (a process_config hook) keeps camerad and that encoder running, as
upstream's own live stream (IsLiveStreaming) does while driving. They stop within ACTIVE_SECONDS once the phone stops.
Parked, one continuous watch also stops after MAX_SECONDS: cameras running while parked draw on the car's battery. The
driving session asks with limited=False, which the time limit does not count. Only a REQUEST written by root, as the
Companion service runs, counts.

Upstream's own parked stream (IsLiveStreaming) is left alone: webrtcd clears it 30 seconds after starting unless its own
viewer connected, which would stop the cameras under a Companion viewer.
"""
import errno
import os
import struct
import time

REQUEST = "/dev/shm/bp_companion_cameras"
ACTIVE_SECONDS = 8.0
MAX_SECONDS = 20 * 60
# CLOCK_MONOTONIC ns of the latest ask, then of the first ask of this watch.
ASKED = struct.Struct("<QQ")
TOPICS = {"road": "livestreamNarrowRoadEncodeData", "wide": "livestreamWideRoadEncodeData",
          "driver": "livestreamCabinEncodeData"}


def _read(path):
  fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC)
  try:
    stat = os.fstat(fd)
    return stat.st_uid, ASKED.unpack(os.read(fd, ASKED.size))
  finally:
    os.close(fd)


def request(path=None, now_ns=None, limited=True):
  """Keep the cameras running for ACTIVE_SECONDS more. Returns False once a limited watch has run MAX_SECONDS."""
  path = path or REQUEST
  now = time.monotonic_ns() if now_ns is None else now_ns
  try:
    _owner, (latest, first) = _read(path)
    if now - latest > ACTIVE_SECONDS * 1e9 or not limited:
      first = now
  except (OSError, struct.error):
    first = now
  if now - first > MAX_SECONDS * 1e9:
    return False
  try:
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW | os.O_CLOEXEC, 0o644)
  except OSError as error:
    if error.errno != errno.ELOOP:
      raise
    os.unlink(path)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW | os.O_CLOEXEC, 0o644)
  try:
    os.write(fd, ASKED.pack(now, first))
  finally:
    os.close(fd)
  return True


def stop(path=None):
  try:
    os.unlink(path or REQUEST)
  except FileNotFoundError:
    pass


def watching(path=None, root_uid=0, now_ns=None):
  try:
    owner, (latest, first) = _read(path or REQUEST)
  except (OSError, struct.error):
    return False
  now = time.monotonic_ns() if now_ns is None else now_ns
  return owner == root_uid and 0 <= now - latest < ACTIVE_SECONDS * 1e9 and now - first <= MAX_SECONDS * 1e9


def wanted(started, params, CP):
  """process_config: camerad and stream_encoderd while a phone watches, parked or driving."""
  return watching()
