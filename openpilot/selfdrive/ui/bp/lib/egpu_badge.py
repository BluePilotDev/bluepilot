"""
BluePilot: the onroad external GPU badge, for a chestnut or a JetLink host, on both screens
(selfdrive/ui/bp/onroad/egpu_badge_bp.py draws it, or mici/onroad/egpu_watts_icon.py in the icon style).

The badge's color says which model drives: GOOD the big model, WARN the big model but degraded (hot, a USB 2 link),
FAULT the big model lost or never started so the small model drives, READY the big model waits for a re-engage, IDLE
not driving yet (loading, preparing, connecting). The text in the badge is the chestnut's power draw or JetLink's
progress, or what JetLink is set to connect to (USB or iOS); the label under it is the one word that matters: the
temperature, or why it failed.

The chestnut's faults are the ones hardwared already decides and raises as offroad alerts
(system/hardware/chestnut/status.py), read here as params: no second opinion that could disagree with the alert.

chestnut_badge() and jetlink_badge() decide from values only, for the tests; BadgeReader reads the device on
timers, never per frame.
"""
import time
from enum import IntEnum
from typing import NamedTuple

from openpilot.bluepilot import jetlink_adapter
from openpilot.common.params import Params, UnknownKeyName
from openpilot.selfdrive.ui.bp.lib import jetlink_status
from openpilot.selfdrive.ui.ui_state import ui_state

MODE_PARAM = "BPEgpuBadge"
BAR_PARAM = "BPEgpuBadgeBar"
STYLE_PARAM = "BPEgpuBadgeStyle"


class BadgeMode(IntEnum):
  off = 0
  always = 1
  warnings = 2  # only while WARN or FAULT


MODE_LABELS = {BadgeMode.off: "Off", BadgeMode.always: "Always", BadgeMode.warnings: "Warnings"}


class BadgeStyle(IntEnum):
  badge = 0  # the colored badge with the power draw and one word under it (egpu_badge_bp.py)
  icon = 1   # the eGPU logo with the power draw, a load bar and the temperature (egpu_watts_icon.py)


STYLE_LABELS = {BadgeStyle.badge: "Badge", BadgeStyle.icon: "Icon"}


class Level(IntEnum):
  IDLE = 0
  READY = 1
  GOOD = 2
  WARN = 3
  FAULT = 4


class Badge(NamedTuple):
  level: Level
  text: str                   # in the badge
  label: str = ""             # under it
  fill: float | None = None   # the heat bar, 0..1; None: no bar for this badge
  outline: bool = False       # drawn hollow: something is there but cannot drive yet


class ChestnutTelemetry(NamedTuple):
  power_w: float = 0.0        # 0: not known (modeld has not read the GPU yet)
  temp_c: float = 0.0
  memory_temp_c: float = 0.0


class ChestnutFaults(NamedTuple):
  not_detected: bool = False  # Offroad_ChestnutNotDetected: seen this drive, then gone from the USB port
  pcie: str | None = None     # Offroad_ChestnutPcieUnavailable's text: the GPU's link, or its 12V supply
  model: bool = False         # Offroad_ChestnutModelError
  overheated: bool = False    # Offroad_ChestnutOverheated


# system/hardware/chestnut/status.py's limits
GPU_TEMP_LIMIT = 100.
MEMORY_TEMP_LIMIT = 95.
# WARN this far below them, before the overheat alert trips
HOT_MARGIN = 10.
# the heat bar's empty point: a GPU at work sits above it
BAR_FROM_C = 60.

# the alerts behind ChestnutFaults, as hardwared sets them
NOT_DETECTED_ALERT = "Offroad_ChestnutNotDetected"
PCIE_ALERT = "Offroad_ChestnutPcieUnavailable"
MODEL_ALERT = "Offroad_ChestnutModelError"
OVERHEATED_ALERT = "Offroad_ChestnutOverheated"


def heat_fraction(t: ChestnutTelemetry) -> float | None:
  """How far the hotter of the GPU and its memory is from BAR_FROM_C to its limit, 0..1; None without a reading."""
  if t.temp_c <= 0 and t.memory_temp_c <= 0:
    return None
  gpu = (t.temp_c - BAR_FROM_C) / (GPU_TEMP_LIMIT - BAR_FROM_C)
  memory = (t.memory_temp_c - BAR_FROM_C) / (MEMORY_TEMP_LIMIT - BAR_FROM_C)
  return min(max(gpu, memory, 0.0), 1.0)


def _hot(t: ChestnutTelemetry) -> bool:
  return t.temp_c >= GPU_TEMP_LIMIT - HOT_MARGIN or t.memory_temp_c >= MEMORY_TEMP_LIMIT - HOT_MARGIN


def chestnut_badge(state: str, telemetry: ChestnutTelemetry, faults: ChestnutFaults, bar: bool = False) -> Badge | None:
  """The badge for a chestnut, by ui_state's ChestnutState value; None with no chestnut this drive."""
  if faults.not_detected:
    return Badge(Level.FAULT, "GPU", "NO USB")
  if faults.pcie is not None:
    # status.py's three texts: power lost or disconnected, power restored (a restart retries), or the GPU's link
    why = faults.pcie.lower()
    return Badge(Level.FAULT, "GPU", "RESTART" if "restored" in why else "NO 12V" if "power" in why else "PCIe LINK")
  if faults.model:
    return Badge(Level.FAULT, "GPU", "MODEL")
  if state == 'failed':
    return Badge(Level.FAULT, "GPU", "FAILED")
  if state == 'active':
    text = f"{telemetry.power_w:.0f}W" if telemetry.power_w > 0 else "GPU"
    fill = heat_fraction(telemetry) if bar else None
    temp = max(telemetry.temp_c, telemetry.memory_temp_c)
    if faults.overheated or _hot(telemetry):
      return Badge(Level.WARN, text, f"HOT {temp:.0f}°" if temp > 0 else "HOT", fill)
    # with the bar on it stands for the temperature, so the label is left out
    return Badge(Level.GOOD, text, "" if fill is not None or temp <= 0 else f"{temp:.0f}°", fill)
  if state == 'loading':
    return Badge(Level.IDLE, "GPU", "LOADING")
  if state == 'uncompiled':
    return Badge(Level.IDLE, "GPU", "NOT BUILT", outline=True)
  if state == 'ready':
    return Badge(Level.IDLE, "GPU", "READY")
  return None


# what JetLink waits for while it connects, by its setting (Status.mode): set to iOS it never finds a Jetson on the port
TARGETS = {'usb': "USB", 'ios': "iOS", 'wifi': "Wi-Fi"}


def jetlink_badge(status, speed: str | None) -> Badge | None:
  """The badge for JetLink's host, by its status() snapshot and the link's USB speed; None with the link off or no
  usable JetLink."""
  if not jetlink_status.shown(status):
    return None
  phase = str(getattr(status, 'phase', ''))
  generation = jetlink_status.usb_generation(speed)
  usb = f"USB{generation}" if generation else ""
  if phase == 'off':
    return None
  if phase == 'active':
    return Badge(Level.WARN if generation is not None and generation < 3 else Level.GOOD, "LINK", usb)
  if phase == 'waiting':
    return Badge(Level.READY, "LINK", "RE-ENGAGE")
  if phase == 'reconnecting':
    return Badge(Level.FAULT, "LINK", "RECONNECT")
  if phase == 'failed':
    return Badge(Level.FAULT, "LINK", "FAILED")
  if phase == 'unavailable':
    return Badge(Level.FAULT, "LINK", "UNAVAILABLE")
  if phase == 'prepared':
    return Badge(Level.IDLE, "LINK", "READY")
  if phase == 'preparing':
    progress = jetlink_status.progress(status)
    text = f"{progress[1]:.0%}" if progress is not None and 0.0 < progress[1] < 1.0 else "LINK"
    return Badge(Level.IDLE, text, "PREPARING")
  if phase == 'connecting':
    return Badge(Level.IDLE, TARGETS.get(getattr(status, 'mode', ''), "LINK"), "CONNECTING", outline=True)
  return Badge(Level.IDLE, "LINK", "")


def visible(badge: Badge | None, mode: BadgeMode) -> bool:
  if badge is None or mode == BadgeMode.off:
    return False
  return mode == BadgeMode.always or badge.level >= Level.WARN


def read_mode(params: Params) -> BadgeMode:
  try:
    return BadgeMode(params.get(MODE_PARAM, return_default=True))
  except (ValueError, TypeError, UnknownKeyName):
    return BadgeMode.always


def read_style(params: Params) -> BadgeStyle:
  try:
    return BadgeStyle(params.get(STYLE_PARAM, return_default=True))
  except (ValueError, TypeError, UnknownKeyName):
    return BadgeStyle.badge


def read_faults(params: Params) -> ChestnutFaults:
  """The chestnut's faults, from the offroad alerts hardwared raises: four params reads."""
  def alert(key: str):
    try:
      return params.get(key)
    except UnknownKeyName:
      return None
  pcie = alert(PCIE_ALERT)
  pcie_text = None
  if pcie is not None:
    pcie_text = str(pcie.get('extra') or pcie.get('text') or '') if isinstance(pcie, dict) else str(pcie)
  return ChestnutFaults(not_detected=alert(NOT_DETECTED_ALERT) is not None, pcie=pcie_text,
                        model=alert(MODEL_ALERT) is not None, overheated=alert(OVERHEATED_ALERT) is not None)


# the settings and the chestnut's alerts, once a second; JetLink's status at jetlink_status' 5 Hz
SLOW_PERIOD_S = 1.0


class BadgeReader:
  """What the badge shows now, from the device, with every file and param read on a timer. A chestnut's telemetry
  comes from its own chestnutState subscription, opened only while a chestnut is fitted (the UI's SubMaster does not
  carry it)."""

  def __init__(self, params: Params | None = None, clock=time.monotonic):
    self._params = params if params is not None else Params()
    self._clock = clock
    self._slow_at = -float('inf')
    self.mode = BadgeMode.always
    self.bar = False
    self.style = BadgeStyle.badge  # which widget draws it: each draws only its own style
    self._faults = ChestnutFaults()
    self._link_on = False
    self._jetlink = jetlink_status.StatusReader(clock=clock, speed=True)
    self._sm = None
    self._telemetry = ChestnutTelemetry()
    self.badge: Badge | None = None
    self.jetlink = False  # the badge on show is JetLink's

  def _refresh_slow(self, state: str) -> None:
    now = self._clock()
    if now - self._slow_at < SLOW_PERIOD_S:
      return
    self._slow_at = now
    self.mode = read_mode(self._params)
    self.bar = self._params.get_bool(BAR_PARAM)
    self.style = read_style(self._params)
    if self.mode == BadgeMode.off:
      return
    # read with no chestnut in ui_state too: one that left the port this drive reads as disconnected, and is NO USB
    self._faults = self._read_faults()
    self._link_on = state == 'disconnected' and not self._faults.not_detected and jetlink_adapter.link_on()

  def _read_faults(self) -> ChestnutFaults:
    return read_faults(self._params)

  def _read_telemetry(self) -> ChestnutTelemetry:
    if self._sm is None:
      import openpilot.cereal.messaging as messaging
      self._sm = messaging.SubMaster(['chestnutState'])
    self._sm.update(0)
    if self._sm.updated['chestnutState']:
      if self._sm.valid['chestnutState']:
        s = self._sm['chestnutState']
        self._telemetry = ChestnutTelemetry(float(s.powerDrawW), float(s.tempC), float(s.memoryTempC))
      else:
        self._telemetry = ChestnutTelemetry()
    return self._telemetry

  def update(self) -> Badge | None:
    """The badge to draw this frame, or None: the setting off, nothing to show, or (Warnings) all well."""
    state = getattr(ui_state.chestnut_state, 'value', 'disconnected')
    self._refresh_slow(state)
    chestnut = state != 'disconnected' or self._faults.not_detected
    badge = None
    self.jetlink = False
    if self.mode != BadgeMode.off:
      if chestnut:
        badge = chestnut_badge(state, self._read_telemetry(), self._faults, self.bar)
      else:
        self._sm, self._telemetry = None, ChestnutTelemetry()
        if self._link_on:
          badge = jetlink_badge(self._jetlink.get(), self._jetlink.speed())
          self.jetlink = badge is not None
    self.badge = badge if visible(badge, self.mode) else None
    return self.badge
