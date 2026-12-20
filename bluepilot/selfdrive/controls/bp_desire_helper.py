"""
BluePilot: BlinkerPauseLateral integration for lane change desire helper.

Wraps the sunnypilot BlinkerPauseLateral so that desire_helper.py only needs
a thin init + update call instead of managing imports and instances inline.
"""

from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.common.params import Params
from opendbc.car.ford.values import FordFlags


class BPBlinkerPause:
  """Manages blinker-based lane change pause logic for BluePilot."""

  def __init__(self, en_param: str = "BlinkerPauseLaneChange"):
    self.blinker_pause_lateral = BlinkerPauseLateral(en_param=en_param)

  def update(self, carstate) -> bool:
    """Returns True if lane changes should be paused due to blinker logic."""
    self.blinker_pause_lateral.get_params()
    return self.blinker_pause_lateral.update(carstate)


class BPLaneChangeHold:
  """BluePilot: lane changes on a Ford that holds the blinker for them, the way BlueCruise does.

  On a TRON Ford (2025-26 F-150) with BPLaneChangeBlinkerHold on, the car code sets the camera's turn request in
  Lane_Assist_Data1 while the lane change state isn't off (opendbc/sunnypilot/car/ford/bluepilot/turn_request.py), and
  the steering column module keeps the blinker on, reported back as carState's left/rightBlinker. So:
  - the blinker no longer ends the lane change: one tap carries it through the wait (blind spot, the auto lane change
    timer, a nudge) and the change itself, and the driver cancels by braking, signaling the other way or steering
    against it. A wait longer than PRE_LANE_CHANGE_TIMEOUT gives up;
  - the direction is the one the driver signaled, held for the whole lane change;
  - a finished lane change ends (state off) even though the held blinker is still on, instead of starting another one.
    State off drops the request, the column module drops the blinker within a frame, and a new lane change needs a
    new tap (DesireHelper starts one only on the blinker coming on).
  If the column module ignores the request (it can't be proven off the road), the blinker ends after its flashes and
  the lane change ends with it, as before.

  With BPLaneChangeOnTap too (one-tap lane changes, as BlueCruise does them) the tap is the go-ahead: the change starts
  on its own once the blind spot on that side has been clear for CLEAR_BEFORE_CHANGE, with no nudge and whatever the
  auto lane change timer is set to, and the tap waits up to ONE_TAP_TIMEOUT for it. A road edge on that side still
  holds it, and the driver cancels as above.
  """
  PRE_LANE_CHANGE_TIMEOUT = 10.0  # s
  ONE_TAP_TIMEOUT = 30.0  # s: how long a one-tap lane change waits for the lane to clear
  CLEAR_BEFORE_CHANGE = 1.0  # s the blind spot stays clear, after the tap, before a one-tap lane change starts

  def __init__(self, param: str = "BPLaneChangeBlinkerHold", one_tap_param: str = "BPLaneChangeOnTap"):
    self.params = Params()
    self.param = param
    self.one_tap_param = one_tap_param
    self.holds_blinker = self.car_holds_blinker(self.params)
    self.enabled = False
    self.on_tap = False
    self.param_read_counter = 0
    self.wait = 0.0
    self.clear = 0.0
    self.read_params()

  @staticmethod
  def car_holds_blinker(params) -> bool:
    """True on the cars the turn request was decoded on: Ford TRON."""
    try:
      cp_bytes = params.get("CarParams")
      if not cp_bytes:
        return False
      with car.CarParams.from_bytes(cp_bytes) as CP:
        return CP.brand == "ford" and bool(CP.flags & FordFlags.TRON)
    except Exception:
      return False

  def read_params(self) -> None:
    self.enabled = self.params.get_bool(self.param)
    self.on_tap = self.params.get_bool(self.one_tap_param)

  def update_params(self) -> None:
    if self.param_read_counter % 50 == 0:
      self.read_params()
    self.param_read_counter += 1

  @property
  def active(self) -> bool:
    return self.holds_blinker and self.enabled

  @property
  def one_tap(self) -> bool:
    """A tap authorizes the lane change: the hold keeps the request alive while it waits for the lane to clear."""
    return self.active and self.on_tap

  def cancel_pre_lane_change(self, carstate, direction, dt: float) -> bool:
    """Called every model frame while the lane change waits to start. True ends it."""
    if not self.active:
      return False
    self.wait += dt
    left = direction == log.LaneChangeDirection.left
    other_blinker = carstate.rightBlinker if left else carstate.leftBlinker
    against = carstate.steeringPressed and ((carstate.steeringTorque < 0) if left else (carstate.steeringTorque > 0))
    timeout = self.ONE_TAP_TIMEOUT if self.one_tap else self.PRE_LANE_CHANGE_TIMEOUT
    return self.wait > timeout or carstate.brakePressed or other_blinker or against

  def authorize(self, alc, blindspot_detected: bool, edge_detected: bool, dt: float) -> None:
    """Called every model frame while the lane change waits to start, after the auto lane change controller. With
    one-tap lane changes, allows the change once the blind spot has been clear for CLEAR_BEFORE_CHANGE; the
    controller's block (blind spot, or a road edge without a nudge) still applies."""
    if not self.one_tap:
      return
    self.clear = 0.0 if blindspot_detected else self.clear + dt
    if self.clear >= self.CLEAR_BEFORE_CHANGE and not edge_detected:
      alc.auto_lane_change_allowed = True

  def update_state(self, lane_change_state) -> None:
    if lane_change_state != log.LaneChangeState.preLaneChange:
      self.wait = 0.0
      self.clear = 0.0


class BPTargetLaneGap:
  """BluePilot: wait for room ahead in the target lane before a lane change, as BlueCruise does.

  BlueCruise 1.4 on an F-150 Lightning held a lane change at "pending" for 14 s with the blind spot clear: a car in
  the target lane sat 4-5 m ahead of the front bumper at the same speed. It changed lanes once that car was 10 m ahead
  and pulling away at 1.9 m/s (raw front radar, ford-op/opendbc#108's reader). openpilot checks the blind spot only.

  With BPLaneChangeGapCheck on, the target lane counts as occupied, as a lit blind spot does, while Move Over for
  Trucks' radar tracker (laneNudgeBP, which runs with BPLaneNudge on) has a moving vehicle in it ahead of the car:
  - closer than GAP_AHEAD_MIN, or
  - closer than GAP_AHEAD_SLOW and not pulling away at PULL_AWAY_MIN or more.
  It only holds a lane change that hasn't started; without a fresh laneNudgeBP (the tracker off, the radar's side not
  known yet, a stale or invalid message) it holds nothing and the blind spot alone decides, as on stock."""
  GAP_AHEAD_MIN = 10.0  # m
  GAP_AHEAD_SLOW = 20.0  # m
  PULL_AWAY_MIN = 1.5  # m/s
  NO_VEHICLE = 99.0  # laneNudgeBP's distance with no vehicle on that side

  def __init__(self, param: str = "BPLaneChangeGapCheck"):
    self.param = param
    self.params = Params()
    self.enabled = False
    self.param_read_counter = 0
    self.ahead = {log.LaneChangeDirection.left: (self.NO_VEHICLE, 0.0), log.LaneChangeDirection.right: (self.NO_VEHICLE, 0.0)}

  def update_params(self) -> None:
    if self.param_read_counter % 50 == 0:
      try:
        self.enabled = self.params.get_bool(self.param)
      except Exception:
        self.enabled = False
    self.param_read_counter += 1

  def set_lane_nudge(self, lane_nudge) -> None:
    """Every model frame, before DesireHelper.update: modeld's laneNudgeBP if it is valid and fresh, else None."""
    if lane_nudge is None:
      self.ahead = dict.fromkeys(self.ahead, (self.NO_VEHICLE, 0.0))
      return
    self.ahead = {log.LaneChangeDirection.left: (float(lane_nudge.aheadLeft), float(lane_nudge.aheadLeftV)),
                  log.LaneChangeDirection.right: (float(lane_nudge.aheadRight), float(lane_nudge.aheadRightV))}

  def blocked(self, direction) -> bool:
    """True: a vehicle ahead in the target lane is too close; the lane change waits."""
    if not self.enabled or direction not in self.ahead:
      return False
    d, v = self.ahead[direction]
    return d < self.GAP_AHEAD_MIN or (d < self.GAP_AHEAD_SLOW and v < self.PULL_AWAY_MIN)
