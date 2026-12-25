"""Only unique, measured signal traces from the current discovery. Never retain a frame or a raw vehicle identifier."""
from hashlib import sha256

from bluepilot.system.bluetooth import dbc_brand
from bluepilot.system.bluetooth.can_signals import GAP_MS, Matcher


def vehicle_key(cp) -> str | None:
  from opendbc.car.vin import is_valid_vin

  brand = dbc_brand.normalize(cp.brand)
  vin = cp.carVin
  if (not brand or not cp.carFingerprint or cp.carFingerprint == "MOCK" or cp.notCar or cp.fuzzyFingerprint or
      not is_valid_vin(vin) or len(set(vin)) < 2):
    return None
  parts = ("bp-can-capture-v1", brand, cp.carFingerprint, str(cp.flags), vin)
  return sha256("\0".join(parts).encode()).hexdigest()


def current_vehicle() -> str | None:
  try:
    from openpilot.common.params import Params
    from opendbc.car.structs import car

    raw = Params().get("CarParams")
    if raw:
      with car.CarParams.from_bytes(raw) as cp:
        return vehicle_key(cp)
  except Exception:
    pass
  return None


def traces(matcher: Matcher, result: dict) -> dict:
  # Even when the examples are truncated, a tie never becomes a unique signal.
  rows = {}
  for key, count in (("matches", "total"), ("pulses", "pulseTotal")):
    if result[count] == 1:
      row = result[key][0]
      bus, address, length, index, _ = row
      stream = matcher.series[bus, address, length]
      references = matcher.context.get((bus, address, length))
      times = list(stream.edges[index])
      if references:
        times.insert(0, stream.first)
      rows[key] = [*row, times, references] if references else [*row, times]
  return rows


# Setup and the guided measurement must not consume the time for reviewing a match.
# Even the last start gets a full 36.4 s recording plus transport and rendering time.
REVIEW_SECONDS = 90
PLAY_SECONDS = 45


class ReplayDeadline:
  def __init__(self, completed: float):
    self.start_until = completed + REVIEW_SECONDS
    self.expires = self.start_until

  def extend(self, now: float) -> str | None:
    if now >= self.start_until:
      return "expired"
    self.expires = max(self.expires, now + PLAY_SECONDS)
    return None


class ReplayWindow(ReplayDeadline):
  """After measurement keep only receive timestamps for the unique matched headers. No payload history."""
  def __init__(self, rows: dict, completed: float):
    super().__init__(completed)
    self.completed_ns = round(completed * 1e9)
    self.headers = {kind: tuple(row[:3]) for kind, row in rows.items()}
    self.events = {kind: PassiveReplay(self.headers[kind], self.completed_ns, tuple(row[6]))
                   for kind, row in rows.items() if len(row) == 7}
    self.last = dict.fromkeys(self.headers.values(), 0)
    self.selected: str | None = None

  def observe(self, batch, now_ns: int) -> None:
    for event in self.events.values():
      event.observe(batch, now_ns)
    stamp = batch.logMonoTime
    if not batch.valid or stamp < self.completed_ns or not 0 <= now_ns - stamp < GAP_MS * 1_000_000:
      return
    for frame in batch.can:
      key = (frame.src, frame.address, len(frame.dat))
      if key in self.last and stamp > self.last[key]:
        # A late batch must not hide a gap between worker iterations during playback.
        if self.selected and self.headers[self.selected] == key and stamp - self.last[key] >= GAP_MS * 1_000_000:
          continue
        self.last[key] = stamp

  def current(self, kind: str, now_ns: int) -> bool:
    if kind in self.events:
      event = self.events[kind]
      return event.window is not None and event.failure(now_ns) is None
    stamp = self.last[self.headers[kind]]
    return bool(stamp and 0 <= now_ns - stamp < GAP_MS * 1_000_000)

  def verify(self, kind: str, now_ns: int) -> str | None:
    now = now_ns / 1e9
    if now >= self.start_until:
      return "expired"
    if kind not in self.headers:
      return "no_match"
    if not self.current(kind, now_ns):
      return "waiting"
    self.selected = kind
    return self.extend(now)


def passive_header(data: bytes) -> tuple[int, int, int] | None:
  if len(data) != 6:
    return None
  bus, address, length = data[0], int.from_bytes(data[1:5], "big"), data[5]
  if bus >= 128 or address > 0x1fffffff or not 1 <= length <= 64:
    return None
  return bus, address, length


References = tuple[tuple[int, int], ...]


def event_references(data: bytes) -> References:
  """One bus, the event ID and three distinct periodic IDs. Lengths are part of the identity."""
  if len(data) != 21:
    return ()
  headers = [passive_header(data[:1] + data[i:i + 5]) for i in range(1, 21, 5)]
  pairs = [(header[1], header[2]) for header in headers if header is not None]
  return tuple(pairs[1:]) if len({address for address, _ in pairs}) == 4 else ()


class PassiveReplay:
  """Observe one received header after a foreground request. Do not sample or report payload values."""
  def __init__(self, header: tuple[int, int, int], opened_ns: int, references: References = ()):
    self.header = header
    self.references = references
    self.required = dict(references or (header[1:],))
    self.starts: dict[int, int] = {}
    self.received: dict[int, int] = {}
    self.event_seen = False
    self.error: str | None = None
    self.opened_ns = opened_ns
    self.window: ReplayDeadline | None = None

  @property
  def last(self) -> int:
    return min(self.received.values(), default=0)

  def observe(self, batch, now_ns: int) -> str | None:
    if not self.error:
      self.error = self._observe(batch, now_ns)
    return self.error

  def _observe(self, batch, now_ns: int) -> str | None:
    stamp = batch.logMonoTime
    if stamp < self.opened_ns:
      return None
    if not batch.valid or not 0 <= now_ns - stamp < GAP_MS * 1_000_000:
      return "can_gap"
    bus, target, length = self.header
    for frame in batch.can:
      if frame.src != bus:
        continue
      address = frame.address
      if self.references and address == target:
        if len(frame.dat) != length:
          return "wrong_length"
        self.event_seen = True
        continue
      if address not in self.required:
        continue
      if len(frame.dat) != self.required[address]:
        return "wrong_length"
      previous = self.received.get(address, 0)
      if stamp <= previous:
        continue
      if previous and stamp - previous >= GAP_MS * 1_000_000:
        return "signal_lost"
      self.starts.setdefault(address, stamp)
      self.received[address] = stamp
    # All required IDs must overlap for a full half second. Repeated frames in one batch count once.
    if self.window is None and len(self.starts) == len(self.required) and self.last - max(self.starts.values()) >= 500_000_000:
      self.window = ReplayDeadline(now_ns / 1e9)
    return None

  def failure(self, now_ns: int) -> str | None:
    if self.error:
      return self.error
    if self.last and not 0 <= now_ns - self.last < GAP_MS * 1_000_000:
      return "signal_lost"
    if not self.window and now_ns - self.opened_ns >= 3_000_000_000:
      return "bus_mismatch" if self.references else "no_match"
    if self.window and now_ns / 1e9 >= self.window.expires:
      return "expired"
    return None

  def verify(self, now_ns: int) -> str | None:
    error = self.failure(now_ns)
    if error:
      return error
    return self.window.extend(now_ns / 1e9) if self.window else "not_ready"
