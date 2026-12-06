"""
BluePilot: what TICI's Big Model settings panel shows (selfdrive/ui/bp/layouts/settings/big_model.py draws it), for a
JetLink host on the USB-C port or a chestnut: the hardware, which model drives, its readings or the build's progress,
what is wrong and what to do about it.

Each fact has one place: the header says what the hardware is and how it is linked (badges: the connection, the
latency, the runtime), the models card says what each model does now (the state lives there, as the big model's
role) and what the big model's engine is doing (loaded, building, its time a frame), the main card shows the readings
or, without one, why not. A reading's sub-line never repeats the header. The Onroad Badge shortcut previews the badge
as it would show now (View.onroad).

A reading's trend (Ring.trend) is the panel reader's: it keeps the last readings and adds them with with_trends().

Pure: decided from values only, for the tests. big_model_panel_reader.PanelReader reads the device on timers and calls
view(). The tones are driving_models': the home card and this panel color a state the same way. JetLink comes first, as
on the home card: a JetLink host on the port is not a chestnut.

The UI fonts carry ASCII and a few symbols (application.EXTRA_FONT_CHARS): no middle dot, em dash or ellipsis here.
"""
from dataclasses import dataclass, field, replace

from openpilot.selfdrive.ui.bp.lib import driving_models as dm
from openpilot.selfdrive.ui.bp.lib import egpu_badge, jetlink_status, jetson_stats

JETLINK, CHESTNUT = 'jetlink', 'chestnut'
NO_VALUE = "–"
# the main card's button: wake the Jetson (bp_jetson_stats borrows the link once, which presents the gadget again)
WAKE = 'wake'
# a failure's button: the JetLink lines from the swaglog (layouts/settings/big_model_log.py)
LOG = 'log'

# a step of the build: done, being done, still to do
DONE, NOW, TODO = 'done', 'now', 'todo'
# JetLink's progress stages (JetlinkProgress' stage), in order, and the step each one is
JETLINK_STEPS = (("Connect", ('connect',)), ("Upload", ('upload',)), ("Build", ('build', 'compile')), ("Ready", ('ready',)))
CHESTNUT_STEPS = ("Found", "Compiled", "Loading", "Driving")

# a Jetson's temperatures: orange from WARM_C, red from HOT_C (Orin modules throttle near 100)
JETSON_WARM_C = 80.
JETSON_HOT_C = 90.
# power against its limit: orange from this share of it
POWER_WARN = 0.9
# the link's latency badge: orange from these (a frame over 50 ms counts as late)
PING_WARN_MS = 10.
FRAME_WARN_MS = 50.

SETUP_JETLINK = "Plug a Jetson, PC or Mac into USB-C and set Link to USB, or iOS for an iPhone. ADB over USB is " \
                + "off while the link is on."
SETUP_CHESTNUT = "Fit a chestnut. It is found at the next start. Pick its model with Big Model."


@dataclass(frozen=True)
class ModelCard:
  label: str                # "Big model", "On-device"
  name: str
  role: str                 # what it does now: Driving, Fallback, Ready, ...
  tone: str
  detail: str = ""          # the big model: its engine's state and processing, from the host's reading. The on-device
                            # model: what its role means. "" without one


@dataclass(frozen=True)
class Ring:
  label: str
  value: str
  unit: str
  frac: float               # 0..1, how full the ring is
  sub: str                  # what the header does not say: the limit, the clock, the second temperature
  tone: str
  num: float | None = None  # the reading itself, for its trend
  trend: tuple[float, ...] = ()  # the last readings, oldest first, the newest last (with_trends): a sparkline


@dataclass(frozen=True)
class Stats:
  """A reading: only built when there is one."""
  title: str                # "Jetson", "Chestnut"
  source: str               # "Parked", "Driving"
  rings: tuple[Ring, ...]
  metrics: tuple[tuple[str, str, str], ...]   # (label, value, tone), three or four


@dataclass(frozen=True)
class Work:
  title: str
  big: str                  # the percentage, or a word while it has none
  frac: float | None        # 0..1, None: no measure of it
  msg: str
  steps: tuple[tuple[str, str], ...]     # (label, DONE/NOW/TODO)


@dataclass(frozen=True)
class Notice:
  title: str
  text: str
  tone: str
  action: str | None = None  # WAKE: the card carries that button
  busy: bool = False         # something is under way with no measure of it: a bar sweeps


@dataclass(frozen=True)
class View:
  hardware: str | None      # JETLINK, CHESTNUT or None
  kicker: str
  title: str
  tone: str                 # the hardware's state, for its icon
  facts: str                # the header's line: how it is linked, never the state (the models card has that)
  models: tuple[ModelCard, ModelCard]
  stats: Stats | None = None
  work: Work | None = None
  notice: Notice | None = None
  setup: bool = False       # nothing in play: how to add a big model
  badges: tuple[tuple[str, str], ...] = ()   # (text, tone) under the title, in place of facts: the connection, the
                                             # latency, the runtime. The last ones are left out where they do not fit
  onroad: egpu_badge.Badge | None = None      # the onroad badge as it would show now, with the Heat Bar off
  onroad_bar: egpu_badge.Badge | None = None  # the same with the Heat Bar on (a chestnut's only differs)
  jetson: tuple[str, str] | None = None       # parked with a host on the USB link: its power state and tone
  heat: float | None = None                   # a chestnut's: how full the Heat Bar would be (egpu_badge.heat_fraction)


@dataclass(frozen=True)
class ChestnutReading:
  """chestnutState's fields the panel shows (log.capnp ChestnutState)."""
  temp_c: float = 0.0
  memory_temp_c: float = 0.0
  power_w: float = 0.0
  power_limit_w: float = 0.0
  gpu_pct: float = 0.0
  gpu_clock_mhz: float = 0.0
  fan_rpm: float = 0.0
  supply_mv: float = 0.0
  supply_ma: float = 0.0
  supply_fault: bool = False


@dataclass
class Inputs:
  """One snapshot of everything the panel shows."""
  offroad: bool = True
  models: dm.View = field(default_factory=lambda: dm.view(None))
  status: object = None                     # JetLink's status(), None without a usable JetLink
  speed: str | None = None                  # the link's USB speed (jetlink_adapter.usb_speed)
  stats: jetson_stats.View = field(default_factory=jetson_stats.View)
  host_name: str | None = None              # the Jetson's own name, from its last parked reading
  host_held: bool = False                   # a host was on the port within PanelReader's hold: a gadget bounce is not an unplug
  wake_asked: bool = False                  # Wake was tapped and the Jetson has not answered yet
  chestnut_state: str = 'disconnected'      # ui_state.chestnut_state's value
  chestnut: ChestnutReading | None = None   # None: no fresh chestnutState
  faults: egpu_badge.ChestnutFaults = field(default_factory=egpu_badge.ChestnutFaults)


def _num(d: dict, key: str) -> float | None:
  value = d.get(key)
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    return None
  return float(value)


def _clamp(x: float) -> float:
  return min(max(x, 0.0), 1.0)


# the on-device model's line under its name, by what it does while there is a big model
BACKS_UP = "Backs up the big model"
UNTIL_READY = "Until the big one is ready"
IN_ITS_PLACE = "In the big model's place"


def _model_cards(inp: Inputs) -> tuple[ModelCard, ModelCard]:
  big, small = inp.models.big, inp.models.small
  small_name = dm.short_name(small.name)
  if big is None:
    return (ModelCard("Big model", "None", "Not set up", dm.IDLE),
            ModelCard("On-device", small_name, "Drives" if inp.offroad else "Driving", dm.DRIVE))
  # the tag without its percentage: the progress card carries that
  role = big.tag.split(" ")[0] if big.tag.endswith("%") else (big.tag or "Connected")
  big_card = ModelCard("Big model", dm.short_name(big.name), role, big.tone)
  if big.tone == dm.ERROR:
    small_card = ModelCard("On-device", small_name, "Driving" if not inp.offroad else "Drives next", dm.DRIVE, IN_ITS_PLACE)
  elif big.driving:
    small_card = ModelCard("On-device", small_name, "Standby", dm.IDLE, BACKS_UP)
  elif not inp.offroad:
    small_card = ModelCard("On-device", small_name, "Driving", dm.DRIVE, UNTIL_READY)
  elif big.tone == dm.READY:
    small_card = ModelCard("On-device", small_name, "Fallback", dm.IDLE, BACKS_UP)
  else:
    small_card = ModelCard("On-device", small_name, "Drives next", dm.DRIVE, UNTIL_READY)
  return big_card, small_card


def _tone(state_tone: str, notice: Notice | None) -> str:
  """The hardware icon's tone: its state's, or red while a notice says something is wrong."""
  return dm.ERROR if notice is not None and notice.tone == dm.ERROR else state_tone


def _waiting(title: str, text: str) -> Notice:
  return Notice(title, text, dm.IDLE, busy=True)


# -- JetLink ---------------------------------------------------------------------------------------------------------

def _present(inp: Inputs, status) -> bool:
  return bool(getattr(status, 'present', False)) or getattr(status, 'port_state', None) == 'connected' or inp.host_held


def _jetlink_stats(inp: Inputs) -> Stats | None:
  view = inp.stats
  if not jetson_stats.has_reading(view):
    return None
  h, lk = view.host, view.link
  temp = _num(h, 'temp_c') or 0.0
  soc = _num(h, 'memory_temp_c')
  power = _num(h, 'power_w') or 0.0
  limit = _num(h, 'power_limit_w')
  load = _num(h, 'gpu_load_pct') or 0.0
  clock = _num(h, 'gpu_clock_mhz')
  temp_tone = dm.ERROR if temp >= JETSON_HOT_C else dm.WORK if temp >= JETSON_WARM_C else dm.DRIVE
  power_frac = power / limit if limit else 0.0
  rings = (
    Ring("GPU Temp", f"{temp:.0f}", "°C", _clamp(temp / 100.), f"SoC {soc:.0f} °C" if soc else "", temp_tone, temp),
    Ring("Power", f"{power:.1f}", "W", _clamp(power_frac), f"of {limit:.0f} W" if limit else "",
         dm.WORK if power_frac >= POWER_WARN else dm.DRIVE, power),
    Ring("GPU Load", f"{load:.0f}", "%", _clamp(load / 100.), f"{clock:.0f} MHz" if clock else "", dm.DRIVE, load),
  )
  if view.source == 'drive' and lk:
    # the frame time is the header's; these are the frames that went wrong
    held, over, lost = (int(_num(lk, k) or 0) for k in ('held', 'over', 'lost'))
    metrics = (("Queue", f"{_num(lk, 'server_queue_ms') or 0.0:.1f} ms", dm.IDLE),
               ("Held", str(held), dm.IDLE),
               ("Late", str(over), dm.WORK if over else dm.IDLE),
               ("Lost", str(lost), dm.ERROR if lost else dm.IDLE))
    return Stats("Jetson", "Driving", rings, metrics)
  fan = _num(h, 'fan_rpm')
  mv, ma = _num(h, 'supply_mv'), _num(h, 'supply_ma')
  metrics = (("Fan", f"{fan:.0f} rpm" if fan else NO_VALUE, dm.IDLE),
             ("Supply", f"{mv / 1e3:.1f} V" if mv else NO_VALUE, dm.IDLE),
             ("Current", f"{ma / 1e3:.2f} A" if ma else NO_VALUE, dm.IDLE))
  return Stats("Jetson", "Parked", rings, metrics)


def _jetlink_work(status, phase: str) -> Work:
  progress = jetlink_status.progress(status)
  stage, frac, msg = progress if progress is not None else ('connect' if phase == 'connecting' else '', 0.0, "")
  at = next((i for i, (_, stages) in enumerate(JETLINK_STEPS) if stage in stages), 0)
  steps = tuple((label, DONE if i < at else NOW if i == at else TODO) for i, (label, _) in enumerate(JETLINK_STEPS))
  if phase == 'connecting':
    return Work("Connecting to the host", "Connecting", None, msg or "Looking for JetLink on the USB-C port", steps)
  measured = progress is not None and 0.0 < frac < 1.0
  return Work("Preparing the big model", f"{frac:.0%}" if measured else "Preparing", frac if measured else None,
              msg or "Building the engine. It is kept for later drives.", steps)


def _jetlink_notice(inp: Inputs, status, phase: str, stats: Stats | None) -> Notice | None:
  small = dm.short_name(inp.models.small.name)
  if status.reason:
    return Notice("JetLink cannot run", str(status.reason), dm.ERROR, action=LOG)
  if phase == 'failed':
    progress = jetlink_status.progress(status)
    text = progress[2] if progress is not None else jetson_stats.REASON_LINES['failed']
    return Notice("The big model failed", text, dm.ERROR, action=LOG)
  if phase == 'reconnecting':
    record = getattr(status, 'progress', None)
    drops = record.get('drops') if isinstance(record, dict) else None
    title = f"Check the cable ({drops} drops)" if drops else "Reconnecting to the host"
    return Notice(title, f"{small} drives until the link is back.", dm.WORK)
  if phase == 'waiting':
    return Notice("Disengage, then re-engage", "The big model is ready. The models switch when you engage.", dm.READY)
  if phase == 'off':
    if _present(inp, status):
      return Notice("A host is on the USB-C port", "Set Link to USB to run the big model on it.", dm.READY)
    return Notice("JetLink is off", "Set Link to USB for a Jetson, PC or Mac, or to iOS for an iPhone.", dm.IDLE)
  if stats is not None:
    return None
  # no reading: say why, once, in the main card
  reason = inp.stats.reason or 'waiting'
  ios = str(getattr(status, 'mode', '') or '') == 'ios'
  if not inp.offroad:
    return Notice("No reading while the small model drives", jetson_stats.REASON_LINES['not_driving'], dm.IDLE)
  # from the tap until the first reading: the poller's 'waking' record goes stale during a long wake, and the
  # record before it still says asleep
  if reason == 'waking' or (inp.wake_asked and reason in ('asleep', 'waiting')):
    return _waiting("Waking the Jetson", "This takes about ten seconds. It stays awake while this panel is open.")
  if reason == 'asleep':
    return Notice("The Jetson is asleep", "It sleeps after a minute with nothing to do, and wakes for a drive.",
                  dm.IDLE, action=None if ios else WAKE)
  if reason == 'waiting':
    return _waiting("Reading the Jetson", "Its readings show here in a few seconds.")
  return Notice(jetson_stats.REASON_LABELS.get(reason, "No reading"), jetson_stats.REASON_LINES.get(reason, ""), dm.IDLE)


AWAKE, ASLEEP, WAKING = "Awake", "Asleep", "Waking"
# no reading for a reason that is not the host's: the Jetson shortcut would have nothing to say
NOT_THE_HOSTS = ('no_jetlink', 'link_off', 'not_usb', 'no_owner')


def _jetson_state(inp: Inputs, status, phase: str, ios: bool) -> tuple[str, str] | None:
  """The host's power state for the panel's Jetson shortcut: parked, on the USB link, with a host on the port. None
  otherwise (driving it is awake: the big model runs on it)."""
  reason = inp.stats.reason
  if ios or not inp.offroad or phase in ('off', 'unavailable') or reason in NOT_THE_HOSTS or not _present(inp, status):
    return None
  if jetson_stats.has_reading(inp.stats):
    return AWAKE, dm.DRIVE
  if reason == 'waking' or (inp.wake_asked and reason in ('asleep', 'waiting')):
    return WAKING, dm.WORK
  if reason == 'asleep':
    return ASLEEP, dm.IDLE
  return jetson_stats.REASON_LABELS.get(reason or 'waiting', "Waiting"), dm.IDLE


# the host's engine_state (its hello and state replies), as the models card says it
ENGINE_STATES = {'ready': "Engine built", 'building': "Engine building", 'failed': "Engine build failed",
                 'running': "Engine running"}


def _engine_detail(inp: Inputs) -> str:
  """What the big model's engine is doing on the host: its inference time a frame while it drives, parked its state and
  the frames it has served. "" without a reading."""
  view = inp.stats
  if not jetson_stats.has_reading(view):
    return ""
  if view.source == 'drive' and (gpu := _num(view.link, 'server_gpu_ms')) is not None:
    return f"Inference {gpu:.1f} ms a frame"
  e = view.engine
  state = str(e.get('engine_state') or '')
  if state in ENGINE_STATES:
    line = ENGINE_STATES[state]
  elif e.get('loaded'):
    line = "Engine loaded"
  elif state:
    line = "No engine loaded"
  else:
    return ""
  served = e.get('frames_served')
  if isinstance(served, int) and not isinstance(served, bool) and state != 'building':
    line += f", {served:,} frames served"
  return line


def _jetlink_badges(inp: Inputs, status) -> tuple[tuple[str, str], ...]:
  """The connection (the USB generation, orange for USB 2), the link's latency (a frame's time while the big model
  drives, the ping parked), the runtime the host builds with. Nothing without a host on the port."""
  if not _present(inp, status):
    return ()
  badges = []
  generation = jetlink_status.usb_generation(inp.speed)
  if generation is not None:
    badges.append((f"USB {generation}", dm.WORK if generation < 3 else dm.DRIVE))
  view = inp.stats
  if jetson_stats.has_reading(view):
    if view.source == 'drive' and (total := _num(view.link, 'server_total_ms')) is not None:
      badges.append((f"Frame {total:.1f} ms", dm.WORK if total >= FRAME_WARN_MS else dm.DRIVE))
    elif view.round_trip_ms is not None:
      badges.append((f"Ping {view.round_trip_ms:.1f} ms", dm.WORK if view.round_trip_ms >= PING_WARN_MS else dm.DRIVE))
  if trt := view.server.get('trt_version'):
    badges.append((f"TensorRT {'.'.join(str(trt).split('.')[:2])}", dm.IDLE))
  elif runtime := view.server.get('runtime_version'):
    badges.append((str(runtime), dm.IDLE))
  return tuple(badges)


def _jetlink_facts(inp: Inputs, status) -> str:
  """Without a host on the port, what is there. With one the badges say how it is linked."""
  if not _present(inp, status):
    return jetlink_status.port_line(status).removesuffix('.') or "No host on USB-C"
  return ""


def _jetlink_view(inp: Inputs, status) -> View:
  phase = str(getattr(status, 'phase', ''))
  tone = dm.JETLINK_TAGS.get(phase, dm.UNKNOWN_TAG)[1]
  ios = str(getattr(status, 'mode', '') or '') == 'ios'
  title = inp.host_name or ("iPhone or iPad" if ios else "Host on USB-C" if _present(inp, status) else "JetLink")
  work = _jetlink_work(status, phase) if phase in ('preparing', 'connecting') else None
  stats = _jetlink_stats(inp) if work is None else None
  notice = _jetlink_notice(inp, status, phase, stats) if work is None else None
  big, small = _model_cards(inp)
  if inp.models.big is not None and (detail := _engine_detail(inp)):
    big = replace(big, detail=detail)
  onroad = egpu_badge.jetlink_badge(status, inp.speed)
  return View(JETLINK, "JETLINK iOS" if ios else "JETLINK", title, _tone(tone, notice), _jetlink_facts(inp, status),
              (big, small), stats=stats, work=work, notice=notice,
              badges=_jetlink_badges(inp, status), onroad=onroad, onroad_bar=onroad,
              jetson=_jetson_state(inp, status, phase, ios))


# -- chestnut --------------------------------------------------------------------------------------------------------

def _chestnut_stats(reading: ChestnutReading | None, driving: bool) -> Stats | None:
  if reading is None or (reading.temp_c <= 0 and reading.power_w <= 0):
    return None
  r = reading
  hot = r.temp_c >= egpu_badge.GPU_TEMP_LIMIT - egpu_badge.HOT_MARGIN or \
    r.memory_temp_c >= egpu_badge.MEMORY_TEMP_LIMIT - egpu_badge.HOT_MARGIN
  power_frac = r.power_w / r.power_limit_w if r.power_limit_w > 0 else 0.0
  rings = (
    Ring("GPU Temp", f"{r.temp_c:.0f}", "°C", _clamp(r.temp_c / egpu_badge.GPU_TEMP_LIMIT),
         f"VRAM {r.memory_temp_c:.0f} °C" if r.memory_temp_c > 0 else "", dm.ERROR if hot else dm.DRIVE, r.temp_c),
    Ring("Power", f"{r.power_w:.0f}", "W", _clamp(power_frac), f"of {r.power_limit_w:.0f} W" if r.power_limit_w > 0 else "",
         dm.WORK if power_frac >= POWER_WARN else dm.DRIVE, r.power_w),
    Ring("GPU Load", f"{r.gpu_pct:.0f}", "%", _clamp(r.gpu_pct / 100.), f"{r.gpu_clock_mhz:.0f} MHz" if r.gpu_clock_mhz else "",
         dm.DRIVE, r.gpu_pct),
  )
  metrics = (("Fan", f"{r.fan_rpm:.0f} rpm" if r.fan_rpm else NO_VALUE, dm.IDLE),
             ("Supply", f"{r.supply_mv / 1e3:.1f} V" if r.supply_mv else NO_VALUE, dm.ERROR if r.supply_fault else dm.IDLE),
             ("Current", f"{r.supply_ma / 1e3:.1f} A" if r.supply_ma else NO_VALUE, dm.IDLE))
  return Stats("Chestnut", "Driving" if driving else "Live", rings, metrics)


def _chestnut_notice(inp: Inputs, state: str, stats: Stats | None) -> Notice | None:
  f, small = inp.faults, dm.short_name(inp.models.small.name)
  if f.not_detected:
    return Notice("The chestnut is not detected", "It was seen this drive, then left the USB port.", dm.ERROR)
  if f.pcie is not None:
    return Notice("The chestnut's GPU is unavailable", f.pcie or "Its PCIe link or 12V supply is down.", dm.ERROR)
  if f.model:
    return Notice("The big model failed on the chestnut", f"{small} takes over until the next drive.", dm.ERROR)
  if f.overheated:
    return Notice("The chestnut overheated", f"Check its fan and airflow. {small} took over for that drive.", dm.ERROR)
  if state == 'failed':
    return Notice("The big model failed", f"{small} drives until the next drive.", dm.ERROR)
  if state == 'uncompiled':
    return Notice("The big model is not compiled", f"{small} drives until it is.", dm.WORK)
  if inp.chestnut is not None and inp.chestnut.supply_fault:
    return Notice("The 12V supply has a fault", "Check the chestnut's power. Its readings may be off.", dm.ERROR)
  if stats is None:
    return _waiting("Reading the chestnut", "Its readings show here once it reports them.")
  return None


def _chestnut_view(inp: Inputs) -> View:
  state, f = inp.chestnut_state, inp.faults
  tag, tone = dm.CHESTNUT_TAGS.get(state, ("Not detected" if f.not_detected else "Connected", dm.ERROR if f.not_detected else dm.IDLE))
  facts = "On the USB-C port" if state != 'disconnected' else "Not on the USB-C port"
  work = None
  if state == 'loading':
    steps = tuple((label, DONE if i < 2 else NOW if i == 2 else TODO) for i, label in enumerate(CHESTNUT_STEPS))
    work = Work("Loading the big model", "Loading", None,
                f"{dm.short_name(inp.models.small.name)} drives until the big model is ready", steps)
  stats = _chestnut_stats(inp.chestnut, state == 'active') if work is None else None
  notice = _chestnut_notice(inp, state, stats) if work is None else None
  models = _model_cards(inp)
  if inp.models.big is None:
    # gone from the port this drive: the home card has no tile for it, the panel says what happened
    models = (ModelCard("Big model", "Chestnut", tag, tone), models[1])
  r = inp.chestnut
  telemetry = egpu_badge.ChestnutTelemetry(r.power_w, r.temp_c, r.memory_temp_c) if r is not None else \
    egpu_badge.ChestnutTelemetry()
  return View(CHESTNUT, "CHESTNUT", "Chestnut", _tone(tone, notice), facts, models, stats=stats, work=work, notice=notice,
              onroad=egpu_badge.chestnut_badge(state, telemetry, f),
              onroad_bar=egpu_badge.chestnut_badge(state, telemetry, f, bar=True), heat=egpu_badge.heat_fraction(telemetry))


def chestnut_in_play(state: str, faults: egpu_badge.ChestnutFaults) -> bool:
  return state != 'disconnected' or faults.not_detected


def with_trends(v: View, trends: dict[str, tuple[float, ...]]) -> View:
  """`v` with each ring's trend from `trends`, by the ring's label."""
  if v.stats is None or not trends:
    return v
  rings = tuple(replace(r, trend=trends.get(r.label, ())) for r in v.stats.rings)
  return replace(v, stats=replace(v.stats, rings=rings))


def view(inp: Inputs) -> View:
  """The panel's view of one snapshot."""
  if jetlink_status.shown(inp.status):
    return _jetlink_view(inp, inp.status)
  if chestnut_in_play(inp.chestnut_state, inp.faults):
    return _chestnut_view(inp)
  return View(None, "BIG MODEL", "No big model", dm.IDLE, "Nothing on the USB-C port", _model_cards(inp), setup=True)
