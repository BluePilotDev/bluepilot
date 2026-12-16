"""A paired phone's parked level. Only manager starts or stops sensord, including at ignition changes."""
import math
import os
import struct
import time

from bluepilot.system.bluetooth import parked_cameras

# Same bounded, root-owned lease as parked cameras, with an independent path. Never request a camera.
REQUEST = "/dev/shm/bp_companion_level"
RENEW_SECONDS = 2
MAX_AGE_NS = 350_000_000
WAITING = b"\x00"
MOVING = b"\x01"
EXPIRED = b"\x02"


def wanted(started, params, CP):
  return not started and parked_cameras.watching(path=REQUEST)


def reading(event, now_ns):
  """Match locationd's device axes [-v2, -v1, -v0]. At rest the measured acceleration points up."""
  if event is None or not event.valid:
    return WAITING
  sensor = event.accelerometer
  if sensor.which() != "acceleration" or not 0 <= now_ns - sensor.timestamp <= MAX_AGE_NS:
    return WAITING
  v = sensor.acceleration.v
  if len(v) != 3 or not all(math.isfinite(value) for value in v):
    return WAITING
  up, right, back = v
  if abs(math.hypot(up, right, back) - 9.81) > 0.8 or math.hypot(up, right) < 1:
    return MOVING
  pitch = math.degrees(math.atan2(-back, math.hypot(up, right)))
  roll = math.degrees(math.atan2(right, up))
  return struct.pack(">hh", round(pitch * 100), round(roll * 100))


class MountLevel:
  def __init__(self):
    self.socket = None
    self.renew_at = 0.0

  def sample(self):
    from bluepilot.system.bluetooth.camera import queue_path
    from openpilot.cereal import messaging

    now = time.monotonic()
    if now >= self.renew_at:
      if not parked_cameras.request(path=REQUEST):
        return EXPIRED
      self.renew_at = now + RENEW_SECONDS
    if self.socket is None:
      # Let sensord create the queue as the comma user. The Companion service runs as root.
      if not os.path.exists(queue_path("accelerometer")):
        return WAITING
      self.socket = messaging.sub_sock("accelerometer", conflate=True)
    return reading(messaging.recv_one_or_none(self.socket), time.monotonic_ns())

  def close(self):
    self.socket = None
    if self.renew_at:
      self.renew_at = 0.0
      parked_cameras.stop(path=REQUEST)
