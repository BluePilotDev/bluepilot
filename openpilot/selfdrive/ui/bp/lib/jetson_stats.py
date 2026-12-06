"""
The Jetson's stats as both BluePilot settings menus show them (TICI and MICI), from one of two sources:

- Driving with the big model: modelDataV2BP's host and link fields (bluepilot/jetlink_adapter/telemetry.py), from a
  SubMaster of the reader's own, opened on the first read onroad (the UI's SubMaster does not carry it).
- Parked: bp_jetson_stats' record (bluepilot/system/jetson/stats.py), which manager runs only while a menu reads it:
  every refresh here also says so (stats.touch_wanted).

StatsReader does its reads at most every READ_PERIOD_S, never per frame. The formatting below is pure.
"""
import time
from dataclasses import dataclass, field

from openpilot.bluepilot.system.jetson import stats

READ_PERIOD_S = 1.0
# a parked record older than this is the poller gone: nobody is sampling
STALE_S = 8.0

TITLE = "Jetson Stats"
DESCRIPTION = "The Jetson's temperature, power, GPU and link, read while this menu is open and while the big model drives."

REASON_LABELS = {
  'no_jetlink': "Not available",
  'link_off': "Link off",
  'not_usb': "Link not on USB",
  'no_owner': "JetLink not running",
  'no_host': "Not connected",
  'asleep': "Asleep",
  'waking': "Waking",
  'busy': "Preparing model",
  'lent': "Link busy",
  'failed': "No answer",
  'not_driving': "Small model driving",
  'stale': "No recent reading",
  'waiting': "Waiting",
}
REASON_LINES = {
  'link_off': "Set Big Model Link (JetLink) to USB to read the Jetson.",
  'not_usb': "The Jetson is read over the USB link; the iOS link is a phone.",
  'no_owner': "JetLink's service on the comma is not running.",
  'no_host': "Nothing is answering on the USB-C port.",
  'asleep': "The Jetson is asleep. It is not woken just to read it.",
  'waking': "The Jetson is waking. Stats follow in a few seconds.",
  'busy': "JetLink is preparing the big model on the Jetson. Stats return when it is done.",
  'lent': "Something else is using the link. Stats return when it is free.",
  'failed': "The Jetson did not answer. Check that JetLink runs on it (jetlink status).",
  'not_driving': "While driving, the stats come from the big model's answers.",
  'stale': "The big model's messages stopped or were marked invalid, so there is no current reading.",
}


@dataclass
class View:
  """What there is to show. `host` uses the server's own keys (temp_c, power_w, ...), from either source."""
  source: str | None = None        # 'drive', 'parked' or None
  reason: str | None = None        # why there is no fresh sample (stats.REASONS, not_driving, waiting)
  host: dict = field(default_factory=dict)
  link: dict = field(default_factory=dict)
  server: dict = field(default_factory=dict)
  engine: dict = field(default_factory=dict)
  round_trip_ms: float | None = None
  age_s: float | None = None       # of a parked sample shown with a reason


def from_model_data(data) -> View:
  """A View from a modelDataV2BP reader, or the reason it has none."""
  if str(data.acceleratorState) != 'running' or not data.host.valid:
    return View(source='drive', reason='not_driving')
  h = data.host
  host = {'temp_c': h.tempC, 'memory_temp_c': h.memoryTempC, 'power_w': h.powerW, 'power_limit_w': h.powerLimitW,
          'supply_mv': h.supplyMv, 'supply_ma': h.supplyMa, 'gpu_load_pct': h.gpuLoadPct,
          'gpu_clock_mhz': h.gpuClockMhz, 'fan_rpm': h.fanRpm}
  link = {}
  if data.link.valid:
    lk = data.link
    link = {'server_gpu_ms': lk.serverGpuMs, 'server_queue_ms': lk.serverQueueMs, 'server_total_ms': lk.serverTotalMs,
            'held': lk.heldFrames, 'over': lk.overFrames, 'lost': lk.framesLost}
  return View(source='drive', host=host, link=link)


def from_record(record: dict | None, now: float) -> View:
  """A View from bp_jetson_stats' record. No record, or a stale one, is a poller not (yet) running."""
  if not isinstance(record, dict) or not _fresh(record.get('at'), now):
    return View(source='parked', reason='waiting')
  sample = record.get('sample') if isinstance(record.get('sample'), dict) else None
  view = View(source='parked', reason=None if record.get('ok') else str(record.get('reason') or 'failed'))
  if sample is not None:
    view.host = _dict(sample.get('host'))
    view.server = _dict(sample.get('server'))
    view.engine = _dict(sample.get('engine'))
    rt = sample.get('round_trip_ms')
    view.round_trip_ms = float(rt) if isinstance(rt, (int, float)) and not isinstance(rt, bool) else None
    if view.reason is not None and isinstance(sample.get('at'), (int, float)):
      view.age_s = max(0.0, now - sample['at'])
  return view


def _fresh(at, now: float) -> bool:
  return isinstance(at, (int, float)) and not isinstance(at, bool) and -STALE_S < now - at < STALE_S


def _dict(value) -> dict:
  return value if isinstance(value, dict) else {}


def _num(d: dict, key: str) -> float | None:
  value = d.get(key)
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    return None
  return float(value)


def chip(view: View) -> str:
  """The item's value: temperature and power when there is a reading, else what stops one."""
  if has_reading(view):
    parts = []
    if (t := _num(view.host, 'temp_c')):
      parts.append(f"{t:.0f}°C")
    if (w := _num(view.host, 'power_w')):
      parts.append(f"{w:.1f} W")
    if parts:
      return " · ".join(parts)
    return "Connected"
  return REASON_LABELS.get(view.reason or 'waiting', "Waiting")


def detail_lines(view: View) -> list[str]:
  """Under the chip: why there is no fresh reading, then every reading there is."""
  lines = []
  if view.reason is not None and (line := REASON_LINES.get(view.reason)):
    lines.append(line)
  if view.age_s is not None and view.host:
    lines.append(f"Last read {view.age_s:.0f} s ago:")
  h = view.host
  if (t := _num(h, 'temp_c')) is not None:
    mem = _num(h, 'memory_temp_c')
    lines.append(f"Temperature {t:.1f}°C" + (f", SoC {mem:.1f}°C" if mem else ""))
  if (w := _num(h, 'power_w')) is not None:
    limit = _num(h, 'power_limit_w')
    mv, ma = _num(h, 'supply_mv'), _num(h, 'supply_ma')
    supply = f", supply {mv / 1e3:.2f} V {ma / 1e3:.2f} A" if mv and ma else ""
    lines.append(f"Power {w:.1f} W" + (f" of {limit:.0f} W" if limit else "") + supply)
  if (load := _num(h, 'gpu_load_pct')) is not None:
    clock = _num(h, 'gpu_clock_mhz')
    lines.append(f"GPU {load:.0f}%" + (f" at {clock:.0f} MHz" if clock else ""))
  if (fan := _num(h, 'fan_rpm')):
    lines.append(f"Fan {fan:.0f} rpm")
  lk = view.link
  if (total := _num(lk, 'server_total_ms')) is not None:
    gpu, queue = _num(lk, 'server_gpu_ms') or 0.0, _num(lk, 'server_queue_ms') or 0.0
    lines.append(f"Server {total:.1f} ms a frame (GPU {gpu:.1f}, queue {queue:.1f})")
    held, over, lost = (int(_num(lk, k) or 0) for k in ('held', 'over', 'lost'))
    lines.append(f"Frames held {held}, over 50 ms {over}, lost {lost}")
  if view.round_trip_ms is not None:
    lines.append(f"Link round trip {view.round_trip_ms:.1f} ms")
  s, e = view.server, view.engine
  if s.get('device') or s.get('backend'):
    runtime = s.get('trt_version') or s.get('runtime_version')
    lines.append(" ".join(str(x) for x in (s.get('device'), s.get('backend'), runtime) if x))
  if e.get('engine_state'):
    served = e.get('frames_served')
    lines.append(f"Model {e['engine_state']}" + (f", {served} frames served" if isinstance(served, int) else ""))
  return lines


def has_reading(view: View) -> bool:
  return bool(view.host) and view.reason is None


def card_title(view: View) -> str:
  """The comma four card's title: lower case like its other cards, but not the units."""
  label = chip(view)
  return f"jetson: {label if has_reading(view) else label.lower()}"


def headline(view: View) -> str:
  """One line for a small screen: GPU load, else the reason's line."""
  if has_reading(view) and (load := _num(view.host, 'gpu_load_pct')) is not None:
    clock = _num(view.host, 'gpu_clock_mhz')
    return f"gpu {load:.0f}%" + (f" {clock:.0f} mhz" if clock else "")
  lines = detail_lines(view)
  return lines[0].lower() if lines else ""


class StatsReader:
  """The View, at most every READ_PERIOD_S, from any number of widgets in one frame. Offroad each refresh asks
  manager to keep bp_jetson_stats running; onroad it reads modelDataV2BP from a SubMaster it opens itself."""

  def __init__(self, clock=time.monotonic, started=None, link=None, touch=stats.touch_wanted, read=stats.read_record,
               sm_factory=None):
    self._clock = clock
    self._started = started
    self._link = link
    self._touch = touch
    self._read = read
    self._sm_factory = sm_factory
    self._sm = None
    self._at = -float('inf')
    self._view = View(reason='waiting')

  def _is_started(self) -> bool:
    if self._started is not None:
      return bool(self._started())
    from openpilot.selfdrive.ui.ui_state import ui_state
    return bool(ui_state.started)

  def _link_mode(self) -> int:
    """The JetLink setting: 0 off, 1 USB, 2 iOS."""
    if self._link is not None:
      return int(self._link())
    from openpilot.selfdrive.ui.bp.lib import jetlink_settings
    from openpilot.selfdrive.ui.ui_state import ui_state
    return jetlink_settings.read_link(ui_state.params)

  def _drive_view(self) -> View:
    if self._sm is None:
      if self._sm_factory is None:
        import openpilot.cereal.messaging as messaging
        self._sm_factory = lambda: messaging.SubMaster(['modelDataV2BP'])
      self._sm = self._sm_factory()
    self._sm.update(0)
    if self._sm.recv_frame['modelDataV2BP'] == 0:
      return View(source='drive', reason='not_driving')
    # the last message stays readable after modeld stops sending: only a live, valid stream is a current reading
    if not (self._sm.alive['modelDataV2BP'] and self._sm.valid['modelDataV2BP']):
      return View(source='drive', reason='stale')
    return from_model_data(self._sm['modelDataV2BP'])

  def get(self) -> View:
    now = self._clock()
    if now - self._at < READ_PERIOD_S:
      return self._view
    self._at = now
    try:
      if self._is_started():
        self._view = self._drive_view()
      else:
        self._sm = None
        mode = self._link_mode()
        if mode != 1:
          # manager runs no poller for a link that is not USB: say why rather than wait
          self._view = View(source='parked', reason='link_off' if mode == 0 else 'not_usb')
        else:
          self._touch()
          self._view = from_record(self._read(), now)
    except Exception:
      self._view = View(reason='waiting')
    return self._view
