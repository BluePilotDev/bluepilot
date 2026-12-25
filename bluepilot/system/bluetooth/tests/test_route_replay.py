import asyncio
from itertools import pairwise
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from bluepilot.system.bluetooth import route_replay as replay


class TestRouteReplay(TestCase):
  def test_segment_requires_complete_pictures_and_a_keyframe(self):
    async def read(data):
      pipe = asyncio.StreamReader()
      pipe.feed_data(data)
      pipe.feed_eof()
      segment = replay.Segment()
      carry = await replay.unpack(pipe, segment)
      return segment.frames, carry

    first = replay.HEADER.pack(3, 2, True) + b"264{}"
    delta = replay.HEADER.pack(1, 0, False) + b"P"
    tail = replay.COUNT.pack(3) + b"end"
    encoded = replay.COUNT.pack(2) + first + delta + tail
    self.assertEqual(asyncio.run(read(encoded)), ([(b"264", "{}", True), (b"P", "", False)], b"end"))
    for broken in (b"", replay.COUNT.pack(1) + delta + tail, encoded[:-1], encoded + b"extra",
                   replay.COUNT.pack(1501), replay.COUNT.pack(2) + first, encoded[:-7] + replay.COUNT.pack(2 << 20)):
      with self.assertRaises(ValueError):
        asyncio.run(read(broken))

  def test_optional_scan_yields_to_the_normal_replay_overlay(self):
    from bluepilot.system.bluetooth.replay_segment import overlay_bytes
    data = {"frame": {"radarTracks": [[10, 2]], "radarScan": [[10, 2], [20, 15]]}}
    self.assertIn(b'"radarScan"', overlay_bytes(data, 512))
    self.assertEqual(overlay_bytes(data, 40), b'{"frame":{"radarTracks":[[10,2]]}}')

  def test_worker_emits_a_matched_prefix_before_decoding_the_tail(self):
    from bluepilot.system.bluetooth import replay_segment as worker
    from openpilot.cereal import log

    def event(name, number):
      entry = log.Event.new_message()
      value = entry.init(name)
      value.timestampEof = 1000 + number
      value.frameId = 400 + number
      if name == worker.INDEX:
        value.segmentId = number
      return entry.to_bytes()

    # The first model arrives after its index. The second precedes its index.
    data = event(worker.INDEX, 0) + event("modelV2", 0) + event("modelV2", 1) + event(worker.INDEX, 1)
    data += event("modelV2", 2) + event(worker.INDEX, 2)
    units = [b"abc", b"def", b"ghi"]
    with TemporaryDirectory() as folder:
      root = Path(folder)
      (root / "qcamera.ts").write_bytes(b"ts")
      (root / "rlog").write_bytes(data)
      with (patch.object(worker, "ts_access_units", return_value=units),
            patch.object(worker, "frame_parts", side_effect=lambda unit: (b"", unit, unit == units[0])),
            patch.object(worker, "message", side_effect=lambda latest, *_a, **_kw: {"f": latest["modelV2"].frameId}) as render):
        stream = worker.read_segment(root, b"")
        self.assertEqual(next(stream), replay.COUNT.pack(3))
        self.assertTrue(next(stream).endswith(b'abc{"f":400}'))
        self.assertLess(render.call_count, 3)
        self.assertTrue(next(stream).endswith(b'def{"f":401}'))
        self.assertTrue(next(stream).endswith(b'ghi{"f":402}'))
        self.assertTrue(all(call.kwargs["radar_debug"] for call in render.call_args_list))
        carry = next(stream)
        self.assertEqual(replay.COUNT.unpack_from(carry)[0], len(carry) - replay.COUNT.size)
        self.assertEqual(list(stream), [])

  def test_seek_uses_playable_clip_order_and_starts_at_a_keyframe(self):
    player = replay.RouteReplay({3: "a", 7: "b"}, 3)
    player.control(True, replay.MINUTE + 4)
    player.control(False, 1)
    player.control(False, 5)
    player.control(False, 7)
    self.assertTrue(player._controls())
    self.assertEqual((player.index, player.position, player.rate), (1, 4, 2.))
    self.assertTrue(player.loop and player.paused)
    frames = [(b"", "", i % 3 == 0) for i in range(5)]
    self.assertEqual(replay.keyframe(frames, player.position), 3)
    self.assertEqual(replay.keyframe(frames, 1199), 3)
    for seek, argument in ((True, -1), (True, 2400), (False, 8)):
      with self.assertRaises(ValueError):
        player.control(seek, argument)

  def test_prefetch_single_clock_loop_and_revocation(self):
    player = replay.RouteReplay({3: "a", 4: "b"}, 3)
    player.control(False, 7)
    sent, prepared, packets = [], [], []

    async def load(path, seed, segment):
      prepared.append(path)
      self.assertEqual(seed, b"" if path == "a" else b"state")
      segment.frames = [(path, "{}", True)] * 3
      segment.count = len(segment.frames)
      return b"state"

    class Channel:
      def send(self, data):
        packets.append(json.loads(data))
        return True

    def send(data, timestamp):
      self.assertEqual(packets[-1]["rtp"], timestamp)
      if len(sent) == 1:
        self.assertEqual(prepared, ["a", "b"])
      sent.append((data, timestamp))

    with patch.object(replay, "load_segment", load), patch.object(replay.link_log, "note"), patch.object(replay.route_power, "note") as activity:
      asyncio.run(asyncio.wait_for(player.stream(lambda: True, lambda: len(sent) < 7, Channel, send, 0, 90000), 3))
    self.assertGreater(activity.call_count, 1)
    self.assertEqual([d for d, _ in sent[:7]], list("aaabbba"))
    self.assertTrue(all(b[1] > a[1] for a, b in pairwise(sent)))
    self.assertEqual(player._loads, {})

  def test_starts_on_prefix_while_reader_is_still_working(self):
    player = replay.RouteReplay({1: "a"}, 1)
    started = asyncio.Event()
    finished = asyncio.Event()
    sent = []

    async def load(path, seed, segment):
      segment.count = 60
      segment.frames.extend((i, "{}", True) for i in range(replay.START_FRAMES))
      await started.wait()
      # A seek beyond the available prefix should wait, never snap to the last buffered frame.
      await asyncio.sleep(.08)
      segment.frames.extend((i, "{}", True) for i in range(replay.START_FRAMES, 60))
      finished.set()
      return b""

    def send(data, timestamp):
      if not sent:
        self.assertFalse(finished.is_set())
        player.control(True, 45)
        started.set()
      sent.append(data)

    class Channel:
      def send(self, _):
        return True

    with patch.object(replay, "load_segment", load), patch.object(replay.link_log, "note"):
      asyncio.run(asyncio.wait_for(player.stream(lambda: True, lambda: len(sent) < 2, Channel, send, 0, 90000), 2))
    self.assertEqual(sent[:2], [0, 45])
    self.assertEqual(player._loads, {})

  def test_slow_reader_never_advances_on_a_partial_clip(self):
    player = replay.RouteReplay({1: "a", 2: "b"}, 1)
    sent = []

    async def load(path, seed, segment):
      segment.count = replay.START_FRAMES + 1
      segment.frames.extend((path, "{}", True) for _ in range(replay.START_FRAMES))
      if path == "a":
        await asyncio.sleep(.1)
      segment.frames.append((path, "{}", True))
      return b"carry"

    class Channel:
      def send(self, _):
        return True

    with patch.object(replay, "load_segment", load), patch.object(replay.link_log, "note"):
      asyncio.run(asyncio.wait_for(player.stream(lambda: True, lambda: len(sent) < 14, Channel,
                                                lambda data, stamp: sent.append(data), 0, 90000), 2))
    self.assertEqual(sent[:14], ["a"] * 13 + ["b"])

  def test_end_pauses_and_play_restarts(self):
    player = replay.RouteReplay({3: "a"}, 3)
    player.paused = player.ended = True
    player.position = 42
    player.control(False, 2)
    self.assertTrue(player._controls())
    self.assertEqual(player.position, 0)
    self.assertFalse(player.paused or player.ended)

  def test_revoke_during_prefetch_cancels_reader(self):
    cancelled = []

    async def load(_, seed, segment):
      try:
        await asyncio.sleep(60)
      finally:
        cancelled.append(True)

    class Channel:
      def send(self, data):
        return True

    player = replay.RouteReplay({1: "a"}, 1)
    with patch.object(replay, "load_segment", load), patch.object(replay.link_log, "note"):
      asyncio.run(asyncio.wait_for(player.stream(lambda: True, lambda: not player._loads, Channel, self.fail, 0, 90000), 2))
    self.assertEqual(cancelled, [True])
