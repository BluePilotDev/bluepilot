import json
import unittest

from bluepilot.system.bluetooth.can_capture import PassiveReplay, ReplayWindow, event_references, traces
from bluepilot.system.bluetooth.can_signals import Matcher
from bluepilot.system.bluetooth.live import MAX_REPLY
from bluepilot.system.bluetooth.tests.test_can_signals import START, batch, frame

HEADER = (1, 0x456, 3)
REFS = ((0x101, 1), (0x102, 2), (0x103, 4))


def periodic():
  return [frame(1, bytes(size), address) for address, size in REFS]


def guide(pulse=False, active_low=False, events=True, fault=None):
  matcher = Matcher(pulse, START, events)
  actions = [cue.start + 500 for cue in matcher.cues if cue.action != "wait"]
  quiet = next(cue.start + 300 for cue in matcher.cues if cue.action == "wait" and cue.cycle == 1)
  slots = {t: int(pulse or i % 2 == 0) for i, t in enumerate(actions)}
  if pulse:
    slots.update({t + 150: 0 for t in actions})
  if fault == "missing":
    del slots[actions[-1]]
  elif fault == "noise":
    slots[quiet] = 1
  elif fault == "one_shot":
    slots = dict.fromkeys(actions, 1)
  for ms in range(0, matcher.duration, 50):
    rows = periodic()
    if fault == "sparse_ref" and 2500 < ms < 2700:
      rows.pop()
    if fault == "other_bus":
      rows[0].src = 2
    if fault == "echo":
      rows[1].src = 129
    if fault == "length" and ms == quiet:
      rows.append(frame(1, bytes(4)))
    if ms in slots:
      rows.append(frame(1, bytes([0, 0, (slots[ms] ^ int(active_low)) * (6 if fault == "tie" else 4)])))
    matcher.ingest(batch(ms, *rows))
  matcher.ingest(batch(matcher.duration))
  result = matcher.result()
  return result, traces(matcher, result), actions


class TestCanEvents(unittest.TestCase):
  def test_only_explicit_event_guides_can_learn_sparse_edges(self):
    self.assertEqual(guide(events=False)[1], {})
    for pulse in (False, True):
      for low in (False, True):
        result, rows, actions = guide(pulse, low)
        kind = "pulses" if pulse else "matches"
        expected = [t for a in actions for t in (a, a + 150)] if pulse else actions
        self.assertEqual(result[kind], [[*HEADER, 18, int(low)]])
        self.assertEqual(rows[kind], [*HEADER, 18, int(low), expected, list(REFS)])
        self.assertEqual(result["excluded"], 0)

  def test_gaps_noise_duplicate_bits_missing_edges_and_wrong_bus_never_save_an_event(self):
    for fault in ("sparse_ref", "noise", "missing", "one_shot", "other_bus", "echo", "length", "tie"):
      for pulse in (False, True):
        with self.subTest(fault=fault, pulse=pulse):
          result, rows, _ = guide(pulse, fault=fault)
          self.assertEqual(rows, {})
          if fault == "tie":
            self.assertEqual(result["total"] + result["pulseTotal"], 2)

  def test_reference_packet_is_bounded_and_cannot_reuse_the_target(self):
    def packet(ids):
      return bytes([1]) + b"".join(address.to_bytes(4, "big") + bytes([size]) for address, size in ids)
    good = packet([HEADER[1:], *REFS])
    self.assertEqual(event_references(good), REFS)
    for bad in (good[:-1], good + bytes(1), bytes([128]) + good[1:], packet([*REFS, REFS[0]]),
                packet([HEADER[1:], HEADER[1:], *REFS[1:]]), packet([*REFS, (3, 65)]), packet([*REFS, (0x20000000, 1)])):
      self.assertEqual(event_references(bad), ())
    refs = [[0x1fffffff - i, 64] for i in range(1, 4)]
    row = [127, 0x1fffffff, 64, 511, 1]
    response = {"v": 1, "id": 0x7fffff, "vehicle": "a" * 64, "matches": [*row, [36000] * 8, refs],
                "pulses": [*row, [36000] * 16, refs]}
    self.assertLessEqual(len(json.dumps(response, separators=(",", ":")).encode()), MAX_REPLY)

  def test_requires_overlapping_reference_windows_and_latches_a_conflict(self):
    check = PassiveReplay(HEADER, START, REFS)
    for ms in range(0, 901, 100):
      now = START + ms * 1_000_000
      check.observe(batch(ms, *periodic()[:2 if ms < 400 else 3]), now)
      self.assertEqual(check.verify(now), "not_ready" if ms < 900 else None)
    self.assertFalse(check.event_seen)
    check.observe(batch(910, frame(129, bytes(3))), START + 910_000_000)
    self.assertFalse(check.event_seen)
    check.observe(batch(920, frame(1, bytes(3))), START + 920_000_000)
    self.assertTrue(check.event_seen)
    for ms in (930, 940):
      check.observe(batch(ms, frame(1, bytes(4 if ms == 930 else 3))), START + ms * 1_000_000)
      self.assertEqual(check.verify(START + ms * 1_000_000), "wrong_length")

  def test_event_silence_never_weakens_periodic_or_missing_reference_rules(self):
    direct = PassiveReplay(HEADER, START)
    event = PassiveReplay(HEADER, START, REFS)
    window = ReplayWindow({"matches": [*HEADER, 18, 0, [], REFS]}, START / 1e9)
    for ms in range(0, 3100, 100):
      now = START + ms * 1_000_000
      direct.observe(batch(ms, *periodic()), now)
      event.observe(batch(ms, *periodic()[:2], frame(1, bytes(3))), now)
      window.observe(batch(ms, *periodic()), now)
    self.assertEqual(direct.verify(START + 3_000_000_000), "no_match")
    self.assertEqual(event.verify(START + 3_000_000_000), "bus_mismatch")
    self.assertIsNone(window.verify("matches", START + 3_000_000_000))
    self.assertFalse(window.current("matches", START + 3_250_000_000))
