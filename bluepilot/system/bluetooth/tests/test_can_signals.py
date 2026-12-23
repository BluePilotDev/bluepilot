import json
from types import SimpleNamespace as NS
import unittest

from bluepilot.system.bluetooth.can_signals import Matcher
from bluepilot.system.bluetooth.live import MAX_REPLY

START = 9_876_543_210_000_000


def batch(ms, *frames):
  return NS(logMonoTime=START + ms * 1_000_000, valid=True, can=frames)


def frame(bus, data, address=0x456):
  return NS(src=bus, address=address, dat=data)


def exercise(toggle=True, missing=False, noise=False, duplicate=False, drop=False):
  matcher = Matcher(toggle, START)
  taps = [cue.start + 700 for cue in matcher.cues if cue.action != "wait"]
  if missing:
    taps.pop()
  if noise:
    pause = next(cue for cue in matcher.cues if cue.action == "wait" and cue.cycle == 1)
    taps += [pause.start + 200, pause.start + 800]
  for ms in range(0, matcher.duration, 50):
    active = sum(t <= ms for t in taps) % 2
    pulse = any(t <= ms < t + 150 for t in taps)
    data = bytes([ms // 50 % 256, 0, 4 * (1 - active)])
    frames = [frame(0, bytes([0, 32 * pulse])), frame(128, data), frame(192, data)]
    if not drop or not 3100 < ms < 3800:
      frames.append(frame(1, data))
    if duplicate:
      frames.append(frame(1, bytes(63) + bytes([active * 128])))
    if matcher.ingest(batch(ms, *frames)):
      raise AssertionError("Early completion")
  if not matcher.ingest(batch(matcher.duration)):
    raise AssertionError("Missing completion")
  return matcher.result()


class TestCanSignals(unittest.TestCase):
  def test_hold_and_toggle_keep_bus_and_polarity(self):
    for toggle in (False, True):
      result = exercise(toggle)
      self.assertEqual(result["matches"], [[1, 0x456, 3, 18, 1]])
      self.assertEqual(result["pulses"], [[0, 0x456, 2, 13, 0]] if toggle else [])
      self.assertEqual(result["series"], 2)
      self.assertIsNone(result["reason"])

  def test_rejects_missed_confirmation_noise_or_gaps(self):
    self.assertEqual(exercise(missing=True)["reason"], "confirmation")
    self.assertEqual(exercise(noise=True)["reason"], "no-match")
    result = exercise(drop=True)
    self.assertEqual(result["excluded"], 1)
    self.assertEqual(result["matches"], [])
    self.assertEqual(result["pulseTotal"], 1)
    self.assertEqual(Matcher(False, START).result()["reason"], "coverage")

  def test_ties_and_can_fd(self):
    result = exercise(duplicate=True)
    self.assertEqual(result["total"], 2)
    self.assertEqual(result["matches"][1], [1, 0x456, 64, 511, 0])

  def test_many_simultaneous_ties_still_fit_one_sealed_reply(self):
    matcher = Matcher(True, START)
    taps = [cue.start + 500 for cue in matcher.cues if cue.action != "wait"]
    for ms in range(0, matcher.duration, 50):
      active = sum(t <= ms for t in taps) % 2
      pulse = any(t <= ms < t + 150 for t in taps)
      matcher.ingest(batch(ms, frame(127, bytes([255 * active]) * 64, 0x1fffffff), frame(126, bytes([255 * pulse]) * 64, 0x1fffffff)))
    matcher.ingest(batch(matcher.duration))
    result = matcher.result()
    self.assertEqual((result["total"], result["pulseTotal"]), (512, 512))
    self.assertEqual((len(result["matches"]), len(result["pulses"])), (5, 3))
    self.assertLessEqual(len(json.dumps({"v": 1, "id": 0x7fffff, **result}, separators=(",", ":")).encode()), MAX_REPLY)

  def test_bad_batches_stop_collection(self):
    for invalid in [batch(101), NS(valid=False, logMonoTime=START), batch(0, frame(1, bytes(65))), batch(0, frame(1, b"x", 0x20000000))]:
      with self.assertRaisesRegex(ValueError, "can_gap"):
        Matcher(True, START).ingest(invalid)
    matcher = Matcher(True, START)
    matcher.ingest(batch(20))
    with self.assertRaisesRegex(ValueError, "can_gap"):
      matcher.ingest(batch(10))
    with self.assertRaisesRegex(ValueError, "capacity"):
      matcher.ingest(batch(30, *(frame(0, bytes(64), i) for i in range(129))))
