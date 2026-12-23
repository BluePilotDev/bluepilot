"""
BluePilot: the Big Model panel's view from the device's live state (big_model_panel.view decides what it shows).

Every read is on a timer, never per frame: the view at most every VIEW_PERIOD_S, JetLink's status at its 5 Hz
(jetlink_status.StatusReader, shared with the Driving Models view), the Jetson's stats at 1 Hz (jetson_stats.StatsReader,
whose parked reads ask manager to run bp_jetson_stats, so it is asked only while JetLink is in play and the panel is
drawn), the chestnut's alerts once a second, and chestnutState from a SubMaster of the reader's own, opened only while a
chestnut is in play (the UI's SubMaster does not carry it).

Three things it keeps over time. A host seen on the port, and the link's USB speed, count as there for HOST_HOLD_S: a
borrower's gadget bounce reads as an unplug (and no speed) for a few seconds, and the panel should not flicker with it.
A change of link (USB to iOS) drops them at once, the host's name included.
A Wake tap (wake()) is remembered until the Jetson's first reading or WAKE_SHOW_S, so the panel says it is waking
through the whole wake. And each ring's last TREND_LEN readings, one each TREND_PERIOD_S, for its sparkline: they
start over when the readings change source (another host, parked to driving) or stop for TREND_GAP_S (the panel
hidden, a host asleep), so a trend never joins two stretches.
"""
import time
from collections import deque

from openpilot.common.params import Params
from openpilot.selfdrive.ui.bp.lib import big_model_panel as bmp
from openpilot.bluepilot.system.jetson import stats as jetson_record
from openpilot.selfdrive.ui.bp.lib import egpu_badge, jetlink_status, jetson_stats
from openpilot.selfdrive.ui.bp.lib.driving_models_reader import ViewReader
from openpilot.selfdrive.ui.ui_state import ui_state

VIEW_PERIOD_S = 0.2
FAULTS_PERIOD_S = 1.0
HOST_HOLD_S = 10.0
WAKE_SHOW_S = 40.0
TREND_PERIOD_S = 1.0
TREND_LEN = 60
TREND_GAP_S = 5.0


class PanelReader:
  def __init__(self, params: Params | None = None, clock=time.monotonic):
    self._params = params if params is not None else Params()
    self._clock = clock
    self._models = ViewReader(self._params, clock=clock)
    self._stats = jetson_stats.StatsReader(clock=clock)
    self._at = -float('inf')
    self._faults = egpu_badge.ChestnutFaults()
    self._faults_at = -float('inf')
    self._sm = None
    self._chestnut: bmp.ChestnutReading | None = None
    self._host_name: str | None = None
    self._host_at = -float('inf')
    self._speed: str | None = None
    self._speed_at = -float('inf')
    self._link_mode: str | None = None  # the JetLink setting (usb, ios) the host and speed above were seen with
    self._wake_at = -float('inf')
    self._trend_key: tuple | None = None
    self._trend_at = -float('inf')
    self._trends: dict[str, deque[float]] = {}
    self.view = bmp.view(bmp.Inputs())

  def wake(self) -> None:
    """Wake was tapped: ask bp_jetson_stats to wake the Jetson, and show it waking from now."""
    jetson_record.request_wake()
    self._wake_at = self._clock()
    self._at = -float('inf')

  def update(self) -> bmp.View:
    now = self._clock()
    if now - self._at < VIEW_PERIOD_S:
      return self.view
    self._at = now
    try:
      self.view = self._with_trends(bmp.view(self._inputs(now)), now)
    except Exception:
      # a reading the view did not expect never takes the settings down: keep the last view
      pass
    return self.view

  def _with_trends(self, view: bmp.View, now: float) -> bmp.View:
    """`view` with its rings' trends, after taking this reading into them when one is due."""
    stats = view.stats
    if stats is None:
      return view
    key = (view.hardware, view.title, stats.source)
    if key != self._trend_key or now - self._trend_at > TREND_GAP_S:
      self._trend_key, self._trends, self._trend_at = key, {}, -float('inf')
    if now - self._trend_at >= TREND_PERIOD_S:
      self._trend_at = now
      for ring in stats.rings:
        if ring.num is not None:
          self._trends.setdefault(ring.label, deque(maxlen=TREND_LEN)).append(ring.num)
    return bmp.with_trends(view, {label: tuple(values) for label, values in self._trends.items()})

  def _inputs(self, now: float) -> bmp.Inputs:
    models = self._models.update()
    status = self._models.status
    inp = bmp.Inputs(offroad=ui_state.is_offroad(), models=models, status=status, speed=self._models.speed)

    if jetlink_status.shown(status):
      self._close_chestnut()
      # another link (USB to iOS, or back) is another host: its name and speed don't carry over. The hold below is for
      # a bounce on the same link
      mode = getattr(status, 'mode', None)
      if mode != self._link_mode:
        self._link_mode = mode
        self._host_name, self._host_at, self._speed, self._speed_at = None, -float('inf'), None, -float('inf')
      inp.stats = self._stats.get()
      if device := inp.stats.server.get('device'):
        self._host_name = str(device)
      inp.host_name = self._host_name
      if getattr(status, 'present', False):
        self._host_at = now
      inp.host_held = now - self._host_at < HOST_HOLD_S
      if inp.speed is not None:
        self._speed, self._speed_at = inp.speed, now
      elif now - self._speed_at < HOST_HOLD_S:
        inp.speed = self._speed
      if jetson_stats.has_reading(inp.stats):
        self._wake_at = -float('inf')
      inp.wake_asked = now - self._wake_at < WAKE_SHOW_S
      return inp

    if now - self._faults_at >= FAULTS_PERIOD_S:
      self._faults_at = now
      self._faults = egpu_badge.read_faults(self._params)
    inp.faults = self._faults
    inp.chestnut_state = str(getattr(ui_state.chestnut_state, 'value', 'disconnected'))
    if bmp.chestnut_in_play(inp.chestnut_state, inp.faults):
      inp.chestnut = self._read_chestnut()
    else:
      self._close_chestnut()
    return inp

  def _close_chestnut(self) -> None:
    self._sm, self._chestnut = None, None

  def _read_chestnut(self) -> bmp.ChestnutReading | None:
    if self._sm is None:
      import openpilot.cereal.messaging as messaging
      self._sm = messaging.SubMaster(['chestnutState'])
    self._sm.update(0)
    if self._sm.updated['chestnutState']:
      if self._sm.valid['chestnutState']:
        s = self._sm['chestnutState']
        self._chestnut = bmp.ChestnutReading(
          temp_c=float(s.tempC), memory_temp_c=float(s.memoryTempC), power_w=float(s.powerDrawW),
          power_limit_w=float(s.powerLimitW), gpu_pct=float(s.gpuUsagePercent), gpu_clock_mhz=float(s.gpuClockMhz),
          fan_rpm=float(s.fanSpeedRpm), supply_mv=float(s.supplyVoltage), supply_ma=float(s.supplyCurrent),
          supply_fault=bool(s.supplyFault))
      else:
        self._chestnut = None
    return self._chestnut
