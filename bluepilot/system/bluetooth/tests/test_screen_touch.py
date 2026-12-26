import base64
import json
import os
from pathlib import Path
import secrets
import tempfile
import unittest
from unittest.mock import Mock, patch

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.system.bluetooth import screen, screen_touch
from bluepilot.system.bluetooth.tests.test_screen import Handler

SECOND = 1_000_000_000


def sealed(grant, counter, touches):
  nonce = secrets.token_bytes(12)
  payload = json.dumps({"n": counter, "touches": touches}).encode()
  return json.dumps({"sealed": base64.b64encode(nonce + AESGCM(grant.key).encrypt(nonce, payload, screen_touch.TOUCH_AAD))
                     .decode()}).encode()


class TouchHandler(Handler):
  def __init__(self, token, body):
    super().__init__("/api/companion/screen/touch", token)
    self.headers["Content-Length"] = str(len(body))
    self.rfile = Mock(read=Mock(return_value=body))


class TestScreenTouch(unittest.TestCase):
  def setUp(self):
    self.directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.queue = str(self.directory / "touch")
    self.enterContext(patch.object(screen_touch, "QUEUE", self.queue))
    self.enterContext(patch.dict(screen._GRANTS, clear=True))
    self.reader = screen_touch.TouchReader(self.queue, root_uid=os.getuid())

  def test_a_tap_and_a_drag_reach_the_ui_as_touches_on_the_screen(self):
    now = 100 * SECOND
    screen_touch.write([(0, .5, .5, 0)], self.queue, now_ns=now - 2 * SECOND)
    screen_touch.write([(0, .5, .5, 0), (2, .5, .5, 0)], self.queue, now_ns=now)
    # The UI's first look takes the tap that made the queue, not one from before the last second.
    self.assertEqual([event[:3] for event in self.reader.read(2160, 1080, now_ns=now)], [(True, False, True), (False, True, False)])
    screen_touch.write([(0, .25, .5, 60), (1, .3, .5, 30), (2, .35, .5, 0)], self.queue, now_ns=now + SECOND // 10)
    events = self.reader.read(2160, 1080, now_ns=now + SECOND // 10)
    self.assertEqual([event[:3] for event in events], [(True, False, True), (False, False, True), (False, True, False)])
    for event, (x, y) in zip(events, [(540, 540), (648, 540), (756, 540)], strict=True):
      self.assertAlmostEqual(event[3], x, places=2)  # stored as 32-bit floats
      self.assertAlmostEqual(event[4], y, places=2)
    # Spaced by the phone's own timing, ending when the request came.
    self.assertAlmostEqual(events[2][5] - events[0][5], .06, places=6)
    self.assertAlmostEqual(events[2][5], 100.1, places=6)
    self.assertEqual(self.reader.read(2160, 1080, now_ns=now + SECOND // 5), [])

  def test_old_touches_are_dropped_and_the_ring_keeps_the_newest(self):
    now = 100 * SECOND
    screen_touch.write([(0, .1, .1, 0)], self.queue, now_ns=now)
    self.assertEqual(len(self.reader.read(536, 240, now_ns=now)), 1)
    screen_touch.write([(1, .2, .2, 0)], self.queue, now_ns=now)
    self.assertEqual(self.reader.read(536, 240, now_ns=now + 2 * SECOND), [])
    screen_touch.write([(1, index / 100, .5, 0) for index in range(screen_touch.RING + 10)], self.queue, now_ns=now)
    events = self.reader.read(536, 240, now_ns=now)
    self.assertEqual(len(events), screen_touch.RING)
    self.assertAlmostEqual(events[-1][3], (screen_touch.RING + 9) / 100 * 536, places=3)

  def test_physical_prompt_discards_mirrored_taps_without_replaying_them(self):
    self.reader.local_only = True
    screen_touch.write([(0, .5, .5, 0), (2, .5, .5, 0)], self.queue)
    self.assertEqual(self.reader.read(536, 240), [])
    self.reader.local_only = False
    self.assertEqual(self.reader.read(536, 240), [])
    screen_touch.write([(0, .5, .5, 0)], self.queue)
    self.assertEqual(len(self.reader.read(536, 240)), 1)

  def test_only_a_queue_owned_by_root_counts(self):
    screen_touch.write([(0, .5, .5, 0)], self.queue)
    other = screen_touch.TouchReader(self.queue, root_uid=os.getuid() + 1)
    self.assertEqual(other.read(100, 100), [])
    self.assertEqual(len(self.reader.read(100, 100)), 1)

  def test_the_queue_never_follows_a_link(self):
    target = self.directory / "target"
    target.write_bytes(b"keep")
    os.symlink(target, self.queue)
    screen_touch.write([(0, .5, .5, 0)], self.queue)
    self.assertEqual(target.read_bytes(), b"keep")
    self.assertFalse(os.path.islink(self.queue))

  def test_requests_are_checked_whole(self):
    for touches in ([], [[3, .5, .5, 0]], [[0, 1.5, .5, 0]], [[0, .5, .5, -1]], [[0, .5, .5]], [[True, .5, .5, 0]],
                    [[0, .5, .5, 0]] * (screen_touch.MAX_TOUCHES + 1), [[0, .5, .5, screen_touch.MAX_SPAN_MS + 1]]):
      with self.assertRaises(ValueError):
        screen_touch.parse(json.dumps({"n": 1, "touches": touches}))
    for counter in (0, -1, True, "1"):
      with self.assertRaises(ValueError):
        screen_touch.parse(json.dumps({"n": counter, "touches": [[0, .5, .5, 0]]}))

  def test_only_a_parked_grant_touches_and_each_request_counts_once(self):
    parked = Mock(return_value=True)
    grant = screen.ScreenGrant(Mock(return_value=True), touch=parked)
    self.assertTrue(grant.credentials()["touch"])
    handler = TouchHandler(grant.token.hex(), sealed(grant, 1, [[0, .5, .5, 0], [2, .5, .5, 0]]))
    screen.serve_touch(handler)
    self.assertEqual(handler.status, 204)
    handler.server.renew.assert_called_once_with(screen.LEASE_SECONDS)
    self.assertTrue(os.path.exists(self.queue))

    # The same request again, a lower counter, or a body sealed with another key: refused.
    for body in (sealed(grant, 1, [[0, .5, .5, 0]]), json.dumps({"sealed": base64.b64encode(bytes(40)).decode()}).encode(),
                 b'{"sealed": "not base64!"}', b"[1]", b"not json at all"):
      handler = TouchHandler(grant.token.hex(), body)
      screen.serve_touch(handler)
      self.assertEqual(handler.status, 400)

    parked.return_value = False
    handler = TouchHandler(grant.token.hex(), sealed(grant, 2, [[0, .5, .5, 0]]))
    screen.serve_touch(handler)
    self.assertEqual(handler.status, 403)

    # A driving session's grant watches only.
    driving = screen.ScreenGrant(Mock(return_value=True))
    self.assertFalse(driving.credentials()["touch"])
    handler = TouchHandler(driving.token.hex(), sealed(driving, 1, [[0, .5, .5, 0]]))
    screen.serve_touch(handler)
    self.assertEqual(handler.status, 403)

    handler = TouchHandler("00" * 32, sealed(grant, 3, [[0, .5, .5, 0]]))
    screen.serve_touch(handler)
    self.assertEqual(handler.status, 403)


if __name__ == "__main__":
  unittest.main()
