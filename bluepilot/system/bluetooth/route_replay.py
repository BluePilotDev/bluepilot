"""One parked BP View session. Keep the same WebRTC track and clock from clip to clip."""
import asyncio
from contextlib import suppress
import json
import os
from pathlib import Path
from queue import Empty, Queue
import struct
import sys
import time

from bluepilot.system.bluetooth import link_log, route_power

FPS = 20
MINUTE = 60 * FPS
RATES = (.5, 1., 2.)
START_FRAMES = 12  # 600 ms of video at 1x, before the rest of the minute finishes decoding
MAX_SEGMENT_BYTES = 16 << 20
COUNT = struct.Struct("!I")
HEADER = struct.Struct("!II?")
ROOT = Path(__file__).resolve().parents[3]


class Segment:
  def __init__(self):
    self.frames = []
    self.count = 0

  def buffered(self, position):
    return self.count > 0 and len(self.frames) >= min(position + START_FRAMES, self.count)


async def unpack(reader, segment):
  # The worker announces the exact duration before emitting pictures. A short pipe read or an
  # unfinished prefix must never be mistaken for the end of a clip.
  used = 0
  try:
    count, = COUNT.unpack(await reader.readexactly(COUNT.size))
    if not 0 < count <= 1500:
      raise ValueError("Invalid playback duration")
    segment.count = count
    for index in range(count):
      size, length, key = HEADER.unpack(await reader.readexactly(HEADER.size))
      used += size + length
      if not size or used > MAX_SEGMENT_BYTES:
        raise ValueError("Invalid playback segment")
      if index == 0 and not key:
        raise ValueError("Missing first keyframe")
      segment.frames.append((await reader.readexactly(size), (await reader.readexactly(length)).decode(), key))
    size, = COUNT.unpack(await reader.readexactly(COUNT.size))
    if size > 1 << 20:
      raise ValueError("Oversized recording state")
    carry = await reader.readexactly(size)
    if await reader.read(1):
      raise ValueError("Unexpected recording data")
    return carry
  except asyncio.IncompleteReadError as exc:
    raise ValueError("Incomplete recording") from exc


async def load_segment(directory: Path, seed: bytes, segment: Segment):
  # Parsing a full rlog can hold the GIL longer than a frame. Decode off the streaming process, as the comma user.
  # AGNOS limits the entire Bluetooth service to 128 MiB. Only the parked reader belongs in app.slice,
  # with its own finite budget. Leave Bluetooth's limit in force.
  worker = (["systemd-run", "--quiet", "--pipe", "--wait", "--collect", "--uid=comma", "--gid=comma",
             "--slice=app.slice", f"--working-directory={ROOT}", "-p", "MemoryMax=320M", "-p", "RuntimeMaxSec=30",
             "-p", "BindsTo=bluepilot-companion-ble.service", "--"] if os.geteuid() == 0 else [])
  child = await asyncio.create_subprocess_exec(*worker, sys.executable, "-B", "-m", "bluepilot.system.bluetooth.replay_segment",
                                               str(directory), stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
                                               stderr=asyncio.subprocess.DEVNULL,
                                               cwd=None if worker else ROOT)
  try:
    assert child.stdin and child.stdout
    async with asyncio.timeout(32):
      child.stdin.write(seed)
      await child.stdin.drain()
      child.stdin.close()
      carry = await unpack(child.stdout, segment)
      if await child.wait():
        raise ValueError("Unreadable recording")
      return carry
  finally:
    if child.returncode is None:
      with suppress(ProcessLookupError):
        child.terminate()
      if child.stdout is not None:
        while await child.stdout.read(65536):
          pass
      await child.wait()


def keyframe(frames, index):
  index = min(index, len(frames) - 1)
  while index and not frames[index][2]:
    index -= 1
  return index


class RouteReplay:
  def __init__(self, clips, first):
    self.clips = clips
    self.numbers = list(clips)
    self.index = list(clips).index(first)
    self.position = 0
    self.rate = 1.
    self.loop = self.paused = self.ended = False
    self.commands = Queue(maxsize=32)
    self._loads = {}

  def control(self, seek, value):
    if not (0 <= value < (len(self.clips) * MINUTE if seek else 8)) or self.commands.full():
      raise ValueError("Invalid playback control")
    self.commands.put_nowait((seek, value))

  def _controls(self):
    seek = False
    while True:
      try:
        jump, value = self.commands.get_nowait()
      except Empty:
        return seek
      if jump:
        self.index, self.position = divmod(value, MINUTE)
        self.ended = False
        seek = True
      elif value in (1, 2):
        self.paused = value == 1
        if not self.paused and self.ended:
          self.index = self.position = 0
          self.ended = False
          seek = True
      elif 3 <= value <= 5:
        self.rate = RATES[value - 3]
      elif value in (6, 7):
        self.loop = value == 7

  async def _prepare(self, index, following, carry=b""):
    for old in list(self._loads):
      if old not in (index, following):
        _, task = self._loads.pop(old)
        task.cancel()
        with suppress(asyncio.CancelledError, Exception):
          await task
    for item in (index, following):
      if item is not None and item not in self._loads:
        contiguous = item == following and self.numbers[item] == self.numbers[index] + 1
        segment = Segment()
        task = asyncio.create_task(load_segment(self.clips[self.numbers[item]], carry if contiguous else b"", segment))
        self._loads[item] = segment, task

  def _next_buffered(self, index):
    if index not in self._loads:
      return False
    segment, task = self._loads[index]
    if task.done():
      task.result()  # Propagate a failed prefetch instead of waiting for more data forever.
    return segment.buffered(0)

  async def stream(self, ready, authorized, channel, send, start, clock):
    """Read commands on the paired session. The data channel stays send-only, as in live BP View."""
    first = time.monotonic()
    next_frame = check = update = 0.
    previous = None
    sent = queued = 0
    seek = True
    prepared = None
    total = len(self.clips) * MINUTE
    last_channel = first
    try:
      while True:
        now = time.monotonic()
        if now >= check:
          if not authorized():
            break
          if not self.paused and not self.ended:
            route_power.note()
          check = now + .1
        if self._controls():
          seek = True
          next_frame = 0.
        # Start reading during the WebRTC handshake. Only one reader runs at a time. Its final
        # state seeds the following minute while the current one continues to play.
        following = self.index + 1 if self.index + 1 < len(self.clips) else 0 if self.loop else None
        if self.index not in self._loads:
          await self._prepare(self.index, None)
          prepared = None
        segment, task = self._loads[self.index]
        if task.done() and prepared != (self.index, following):
          carry = task.result()
          # At a cut the next pictures are already in memory. Keep retiring the previous
          # buffer and spawning another process out of the first two seconds of video.
          if seek or self.position >= 2 * FPS or segment.count < 16 * FPS:
            await self._prepare(self.index, following, carry)
            prepared = self.index, following
        if not ready():
          if now - last_channel > 12:
            break
          await asyncio.sleep(.02)
          continue
        last_channel = now
        if self.index == len(self.clips) - 1 and segment.count:
          total = self.index * MINUTE + segment.count
        # When seeking close to a cut, also buffer the beginning of the next clip. Never
        # clamp a seek to the last frame of an incomplete prefix.
        near_cut = seek and following is not None and segment.count - self.position < FPS * 16
        if not segment.buffered(self.position) or (near_cut and not self._next_buffered(following)):
          if now >= update:
            channel().send('{"replay":{"loading":true}}')
            update = now + .5
          next_frame = 0.
          await asyncio.sleep(.02)
          continue
        if seek:
          self.position = keyframe(segment.frames, self.position)
        playing = not self.paused and not self.ended
        if not seek and (not playing or now < next_frame):
          if not playing and now >= update:
            channel().send(self._status(total))
            update = now + .5
          await asyncio.sleep(.005 if playing else .03)
          continue

        data, overlay, _ = segment.frames[self.position]
        timestamp = (start + round((now - first) * clock)) & 0xFFFFFFFF
        if self.position == 0 and previous is not None:
          link_log.note(f"BP View replay clip transition after {(now - previous) * 1000:.1f} ms")
        if queued >= 6:
          raise RuntimeError("Playback data channel congested")
        envelope = self._status(total)[:-1] + ',"rtp":' + str(timestamp) + ',"data":' + (overlay or "null") + '}'
        queued = 0 if channel().send(envelope) else queued + 1
        send(data, timestamp)
        previous = now
        sent += 1
        seek = False
        if not playing:
          continue
        period = 1. / (FPS * self.rate)
        next_frame = max(next_frame + period, now + period * .5) if next_frame else now + period
        if self.position + 1 < segment.count:
          self.position += 1
        elif following is not None:
          self.index, self.position = following, 0
        else:
          self.ended = self.paused = True
          update = 0.
    except (ValueError, OSError, RuntimeError, TimeoutError) as exc:
      link_log.note(f"BP View replay stopped ({type(exc).__name__})")
      if ready():
        channel().send('{"replay":{"error":"Could not read or stream this clip. Check the recording and Wi-Fi."}}')
        await asyncio.sleep(.2)
    finally:
      await self._prepare(None, None)
      link_log.note(f"BP View replay ended after {sent} frames")

  def _status(self, total):
    return json.dumps({"replay": {"frame": self.index * MINUTE + self.position, "total": total, "rate": self.rate,
                                  "loop": self.loop, "paused": self.paused, "ended": self.ended}}, separators=(",", ":"))
