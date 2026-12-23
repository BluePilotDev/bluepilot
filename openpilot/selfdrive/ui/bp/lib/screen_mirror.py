"""The UI's half of mirroring this screen to a paired Companion phone (bluepilot/system/bluetooth/screen.py).

tick() runs on the render thread once the widgets have drawn, before the dim overlay. While the phone keeps asking it
copies the frame into shared memory every FRAME_INTERVAL (about 2 ms on the comma 3X); otherwise it costs one stat a
quarter second. It never raises into the render loop: after a failure it stays off until the phone stops and asks again.

blanks() is the phone's "comma screen off" choice. It holds only while the phone is fetching frames, so the comma's
screen comes back within ACTIVE_SECONDS of the phone stopping, and the brightness hook still lights it for alerts.
"""
import time

import raylib_nb as rl

from openpilot.bluepilot.system.bluetooth.screen_frames import FRAME_INTERVAL, FrameWriter, Requested
from openpilot.common.swaglog import cloudlog


class ScreenMirror:
  def __init__(self, requested=None, writer=None, screen=None):
    self._requested = requested or Requested()
    self._writer = writer or FrameWriter()
    self._screen = screen or rl.cpu.screen
    self._next = 0.
    self._failed = False

  def tick(self):
    now = time.monotonic()
    try:
      if not self._requested.poll(now):
        self._failed = False
        self._next = 0.
        if self._writer.open:
          self._writer.close(remove=True)
        return
      if self._failed or now < self._next:
        return
      self._next = now + FRAME_INTERVAL
      self._writer.write(self._screen())
    except Exception:
      self._failed = True
      cloudlog.exception("screen mirror: frame copy failed")
      try:
        self._writer.close(remove=True)
      except Exception:
        pass

  def blanks(self):
    return self._requested.dark and not self._failed


screen_mirror = ScreenMirror()
