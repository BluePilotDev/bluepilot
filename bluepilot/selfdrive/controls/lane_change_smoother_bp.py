"""BluePilot: ease the start of a lane change on a Ford, the way BlueCruise does, on controlsd's plan.

The smoother (opendbc bluepilot_lateral core/lane_change_smoother.py) limits how fast the requested lateral
acceleration builds during a lane change and, on a near-straight road, how far it goes. It runs here, on the
curvature controlsd plans, so the curvature the car steers for and the one latcontrol checks it against (its
"turn exceeds limit" saturation check) are the same eased curve. Run inside the car controller instead, it eased
the steering but not the check, and a sharp lane change raised the alert.

Ford only, with BPLaneChangeSmoother on (off by default; read about once a second). Changing it mid lane change
takes effect once the smoother has caught up with the plan: turning it off passes the plan through from the next
frame the smoother isn't easing.
"""
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL

try:
  from opendbc.bluepilot_lateral.core.lane_change_smoother import LaneChangeSmoother
except ImportError:  # an opendbc without the smoother: plans pass through
  LaneChangeSmoother = None

CHANGING = (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)


PARAM = "BPLaneChangeSmoother"
READ_EVERY = 100  # controlsd frames (1 s)


class BPLaneChangeSmoother:
  def __init__(self, CP, params=None):
    self.smoother = LaneChangeSmoother(dt=DT_CTRL) if CP.brand == "ford" and LaneChangeSmoother is not None else None
    self.params = params if params is not None else (Params() if self.smoother is not None else None)
    self.enabled = False
    self._frame = 0

  def _read_param(self) -> None:
    if self._frame % READ_EVERY == 0:
      try:
        self.enabled = self.params.get_bool(PARAM)
      except Exception:
        self.enabled = False
    self._frame += 1

  @property
  def active(self) -> bool:
    return self.smoother is not None and self.smoother.active

  def update(self, desired_curvature: float, v_ego: float, lane_change_state, lat_active: bool) -> float:
    """Every controlsd frame, after the plan's clip: the curvature to steer for (unchanged off a lane change)."""
    if self.smoother is None:
      return desired_curvature
    self._read_param()
    if not self.enabled and not self.smoother.active:
      self.smoother.reset()
      return desired_curvature
    return self.smoother.update(desired_curvature, v_ego, lane_change_state in CHANGING and self.enabled, lat_active)
