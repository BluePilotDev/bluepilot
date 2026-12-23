"""Bounded, receive-only signal matching. No DBC, payload history or persistent recordings."""
from dataclasses import dataclass
import secrets

RESPONSE_MS = 2000
GAP_MS = 250
MAX_SERIES = 1024
MAX_BITS = 65_536


@dataclass(frozen=True)
class Cue:
  start: int
  end: int
  action: str
  active: bool
  cycle: int


def prompts(toggle: bool) -> list[Cue]:
  cues: list[Cue] = []

  def add(action: str, active: bool, cycle: int) -> None:
    start = cues[-1].end if cues else 0
    dwell = 2000 if action == "wait" else RESPONSE_MS + 1200 + 100 * secrets.randbelow(7)
    cues.append(Cue(start, start + dwell, action, active, cycle))

  add("wait", False, 0)
  for cycle in range(1, 5):
    add("activate", True, cycle)
    if cycle == 2 and toggle:
      add("wait", True, cycle)
    add("deactivate", False, cycle)
    if cycle == 1 or (cycle == 2 and not toggle):
      add("wait", False, cycle)
  return cues


def compare(edges: list[int], cues: list[Cue], pulse: bool) -> str:
  """The last cycle independently verifies the prior three. A pulse must also return after each tap."""
  index = 0
  for cue in cues:
    fail = "confirmation" if cue.cycle == 4 else "no-match"
    if cue.action != "wait":
      if index >= len(edges) or not cue.start <= edges[index] <= cue.start + RESPONSE_MS:
        return fail
      index += 1
      if pulse:
        if index >= len(edges) or not 0 < edges[index] - edges[index - 1] <= 600:
          return fail
        index += 1
    if index < len(edges) and edges[index] < cue.end:
      return fail
  return "match" if index == len(edges) else "no-match"


class Series:
  """Only retain changed bits and up to two edges per action. Drop noisy bits as soon as they exceed that."""
  def __init__(self, ms: int, value: int, event: bool = False):
    self.first = self.last = self.max_gap = ms
    self.event = event
    self.gap = ms > GAP_MS
    self.initial = self.previous = value
    self.ignore = 0
    self.edges: dict[int, list[int]] = {}

  def add(self, ms: int, value: int) -> None:
    if not self.event and (self.gap or ms - self.last > GAP_MS):
      self.gap = True
      return
    self.max_gap = max(self.max_gap, ms - self.last)
    self.last = ms
    diff = (value ^ self.previous) & ~self.ignore
    self.previous = value
    while diff:
      bit = diff & -diff
      index = bit.bit_length() - 1
      times = self.edges.setdefault(index, [])
      if len(times) == 16:
        self.ignore |= bit
        del self.edges[index]
      else:
        times.append(ms)
      diff ^= bit


class Matcher:
  def __init__(self, toggle: bool, start_ns: int, events: bool = False):
    self.toggle = toggle
    self.events = events
    self.lengths: dict[tuple[int, int], int] = {}
    self.context: dict[tuple[int, int, int], list[tuple[int, int]]] = {}
    self.cues = prompts(toggle)
    self.duration = self.cues[-1].end
    self.start_ns = self.last_ns = start_ns
    self.bits = 0
    self.series: dict[tuple[int, int, int], Series] = {}

  def cue(self, ms: int) -> dict:
    cue = next(c for c in self.cues if ms < c.end)
    return {"phase": "running", "action": cue.action, "active": cue.active, "round": cue.cycle,
            "remaining": cue.end - ms, "elapsed": ms, "duration": self.duration}

  def ingest(self, batch) -> bool:
    """Feed in source order. The first batch at or past the end closes the final quiet interval."""
    timestamp = batch.logMonoTime
    if timestamp < self.start_ns:
      return False
    if not batch.valid or not 0 <= timestamp - self.last_ns <= 100_000_000:
      raise ValueError("can_gap")
    self.last_ns = timestamp
    ms = (timestamp - self.start_ns) // 1_000_000
    if ms >= self.duration:
      return True
    # Event bursts must be confined to the response windows. A tap may also contain its return edge.
    in_window = self.events and any(c.action != "wait" and c.start <= ms <= c.start + RESPONSE_MS + (600 if self.toggle else 0)
                                    for c in self.cues)
    for frame in batch.can:
      bus = frame.src
      if bus >= 0x80:  # panda returned or rejected traffic
        continue
      data = frame.dat
      length = len(data)
      if not length:
        if self.events and (bus, frame.address) in self.lengths:
          self.lengths[bus, frame.address] = 0
        continue
      if length > 64 or frame.address > 0x1fffffff:
        raise ValueError("can_gap")
      key = (bus, frame.address, length)
      if self.events:
        identity = (bus, frame.address)
        if self.lengths.setdefault(identity, length) != length:
          self.lengths[identity] = 0
      value = int.from_bytes(data, "little")
      stream = self.series.get(key)
      if stream is None:
        self.bits += 8 * length
        if self.bits > MAX_BITS or len(self.series) >= MAX_SERIES:
          raise ValueError("capacity")
        event = in_window and ms <= self.cues[1].start + RESPONSE_MS
        self.series[key] = Series(ms, value, event)
      else:
        if stream.event and not in_window:
          stream.event = False
        stream.add(ms, value)
    return False

  def _references(self) -> dict[int, list[tuple[int, int]]]:
    # Distinct, fixed-length IDs with no long gaps from baseline through the last quiet period.
    references: dict[int, list[tuple[int, int]]] = {}
    for (bus, address, length), series in sorted(self.series.items()):
      if not series.gap and max(series.max_gap, self.duration - series.last) <= 125 and self.lengths.get((bus, address)) == length:
        group = references.setdefault(bus, [])
        if len(group) < 3:
          group.append((address, length))
    return references

  def result(self) -> dict:
    matches: list[list[int]] = []
    pulses: list[list[int]] = []
    total = pulse_total = 0
    excluded = 0
    reason = "no-match"
    references = self._references() if self.events else {}
    for (bus, address, length), stream in self.series.items():
      event = stream.event and len(references.get(bus, [])) == 3 and self.lengths.get((bus, address)) == length
      if not event and (stream.gap or self.duration - stream.last > GAP_MS):
        excluded += 1
        continue
      if event:
        self.context[bus, address, length] = references[bus]
      for index, times in stream.edges.items():
        # With no idle frames, the first observed value is active. Require an actual return and
        # every later transition, including the final confirmation. Never synthesize release times.
        if event:
          times = [stream.first, *times]
        inactive = ((stream.initial >> index) & 1) ^ int(event)
        outcome = compare(times, self.cues, False)
        if outcome == "match":
          total += 1
          if len(matches) < 5:
            matches.append([bus, address, length, index, inactive])
        elif self.toggle and compare(times, self.cues, True) == "match":
          pulse_total += 1
          if len(pulses) < 3:
            pulses.append([bus, address, length, index, inactive])
        elif outcome == "confirmation":
          reason = outcome
    if excluded == len(self.series):
      reason = "coverage"
    # Keep the authenticated reply under 496 bytes. Count every match so truncation never resolves a tie.
    return {"phase": "done", "series": len(self.series), "excluded": excluded, "reason": None if matches else reason,
            "matches": matches, "total": total, "pulses": pulses, "pulseTotal": pulse_total}
