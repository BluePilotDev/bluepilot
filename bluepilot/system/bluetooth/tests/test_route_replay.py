import asyncio
from itertools import pairwise
import json
from unittest import TestCase
from unittest.mock import patch

from bluepilot.system.bluetooth import route_replay as replay


class TestRouteReplay(TestCase):
  def test_segment_requires_complete_pictures_and_a_keyframe(self):
    async def read(data):
      pipe = asyncio.StreamReader()
      pipe.feed_data(data)
      pipe.feed_eof()
      return await replay.unpack(pipe)

    encoded = replay.HEADER.pack(3, 2, True) + b"264{}" + replay.HEADER.pack(1, 0, False) + b"P"
    self.assertEqual(asyncio.run(read(encoded)), [(b"264", "{}", True), (b"P", "", False)])
    for broken in (b"", encoded[14:], encoded[:-1], encoded + b"extra"):
      with self.assertRaises(ValueError):
        asyncio.run(read(broken))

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

    async def load(path, seed):
      prepared.append(path)
      self.assertEqual(seed, b"" if path == "a" else b"state")
      return [(path, "{}", True)] * 3, b"state"

    class Channel:
      def send(self, data):
        packets.append(json.loads(data))
        return True

    def send(data, timestamp):
      self.assertEqual(packets[-1]["rtp"], timestamp)
      if len(sent) == 1:
        self.assertEqual(prepared, ["a", "b"])
      sent.append((data, timestamp))

    with patch.object(replay, "load_segment", load), patch.object(replay.link_log, "note"):
      asyncio.run(asyncio.wait_for(player.stream(lambda: True, lambda: len(sent) < 7, Channel, send, 0, 90000), 3))
    self.assertEqual([d for d, _ in sent[:7]], list("aaabbba"))
    self.assertTrue(all(b[1] > a[1] for a, b in pairwise(sent)))
    self.assertEqual(player._loads, {})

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

    async def load(_, seed):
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
