import json
from types import SimpleNamespace as NS
import unittest

from bluepilot.system.bluetooth.can_capture import PLAY_SECONDS, REVIEW_SECONDS, PassiveReplay, ReplayWindow, passive_header, traces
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


class TestPassiveReplay(unittest.TestCase):
  def test_only_exact_received_headers_are_accepted(self):
    self.assertEqual(passive_header(bytes.fromhex("7f1fffffff40")), (127, 0x1fffffff, 64))
    for raw in ("", "0000000000", "800000000001", "002000000001", "000000000000", "000000000041", "00000000000100"):
      self.assertIsNone(passive_header(bytes.fromhex(raw)))

  def test_wrong_bus_id_echo_or_queued_data_never_approves_a_match(self):
    check = PassiveReplay((1, 0x456, 3), START)
    check.observe(batch(-1, frame(1, bytes(3))), START)
    for ms in range(0, 1000, 50):
      frames = [frame(bus, bytes(3)) for bus in (0, 129, 193)] + [frame(1, bytes(3), 0x457)]
      self.assertIsNone(check.observe(batch(ms, *frames), START + ms * 1_000_000))
    self.assertEqual(check.last, 0)
    self.assertEqual(check.verify(START + 999_000_000), "not_ready")
    self.assertEqual(check.failure(START + 3_000_000_000), "no_match")

  def test_valid_continuous_header_only_and_fresh_recheck(self):
    check = PassiveReplay((1, 0x456, 3), START)
    for ms in range(0, 501, 100):
      now = START + ms * 1_000_000
      message = batch(ms, frame(1, bytes(3)), frame(1, bytes(3)))
      self.assertIsNone(check.observe(message, now))
      self.assertIsNone(check.observe(message, now))
      self.assertEqual(check.verify(now), "not_ready" if ms < 500 else None)
    self.assertIsNone(check.verify(START + 749_999_999))
    self.assertEqual(check.verify(START + 750_000_000), "signal_lost")
    self.assertEqual(check.observe(batch(751, frame(1, bytes(3))), START + 751_000_000), "signal_lost")

  def test_conflicting_length_invalid_batch_or_stale_time_blocks_even_after_a_match(self):
    for invalid, code in [(batch(510, frame(1, bytes(2))), "wrong_length"), (batch(511), "can_gap"),
                          (batch(200), "can_gap"), (NS(logMonoTime=START + 510_000_000, valid=False), "can_gap")]:
      check = PassiveReplay((1, 0x456, 3), START)
      for ms in range(0, 501, 100):
        check.observe(batch(ms, frame(1, bytes(3))), START + ms * 1_000_000)
      self.assertIsNone(check.verify(START + 500_000_000))
      self.assertEqual(check.observe(invalid, START + 510_000_000), code)


class TestCanSignals(unittest.TestCase):
  def test_playback_has_a_full_window_even_after_the_latest_start_and_cannot_extend_forever(self):
    completed = 60 + 36.4
    window = ReplayWindow({"matches": [1, 0x456, 3, 4, 0]}, completed)
    latest = completed + REVIEW_SECONDS
    self.assertEqual(window.expires, latest)
    stamp = int((latest - .01) * 1e9)
    window.observe(NS(valid=True, logMonoTime=stamp, can=[frame(1, bytes(3))]), stamp)
    self.assertIsNone(window.verify("matches", stamp))
    self.assertGreater(window.expires, latest + 36.4)
    self.assertEqual(window.verify("matches", int(latest * 1e9)), "expired")
    self.assertLessEqual(window.expires, latest + PLAY_SECONDS)

  def test_replay_rejects_wrong_header_invalid_echo_future_or_missing_received_messages(self):
    window = ReplayWindow({"pulses": [1, 0x456, 3, 4, 0]}, START / 1e9)
    for msg in [batch(-1, frame(1, bytes(3))), batch(0, frame(1, bytes(2))), batch(0, frame(0, bytes(3))), batch(0, frame(1, bytes(3), 0x457)),
                batch(0, frame(129, bytes(3))), batch(0, frame(193, bytes(3))), batch(1, frame(1, bytes(3))),
                NS(valid=False, logMonoTime=START, can=[frame(1, bytes(3))])]:
      window.observe(msg, START)
      self.assertEqual(window.verify("pulses", START), "waiting")
    window.observe(batch(0, frame(1, bytes(3))), START)
    self.assertIsNone(window.verify("pulses", START))
    self.assertTrue(window.current("pulses", START + 249_999_999))
    window.observe(batch(250, frame(1, bytes(3))), START + 250_000_000)
    self.assertFalse(window.current("pulses", START + 250_000_000))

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
    self.assertEqual(traces(matcher, result), {})
    self.assertEqual((len(result["matches"]), len(result["pulses"])), (5, 3))
    self.assertLessEqual(len(json.dumps({"v": 1, "id": 0x7fffff, **result}, separators=(",", ":")).encode()), MAX_REPLY)

  def test_trace_holds_only_measured_edges_and_fits_one_reply(self):
    matcher = Matcher(True, START)
    taps = [cue.start + 400 for cue in matcher.cues if cue.action != "wait"]
    for ms in range(0, matcher.duration, 50):
      active = sum(t <= ms for t in taps) % 2
      pulse = any(t <= ms < t + 150 for t in taps)
      matcher.ingest(batch(ms, frame(127, bytes(63) + bytes([128 * active]), 0x1fffffff),
                           frame(126, bytes(63) + bytes([128 * pulse]), 0x1fffffff)))
    result = traces(matcher, matcher.result())
    self.assertEqual(result["matches"], [127, 0x1fffffff, 64, 511, 0, taps])
    self.assertEqual(result["pulses"][-1], [ms for tap in taps for ms in (tap, tap + 150)])
    self.assertLessEqual(len(json.dumps({"v": 1, "id": 0x7fffff, "vehicle": "a" * 64, **result}).encode()), MAX_REPLY)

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
