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
  - closer than GAP_AHEAD_SLOW while the car is gaining on it.
  A vehicle at about the car's speed 10-20 m ahead doesn't hold it: on a BluePilot drive that rule held a lane change
  for 22 s behind a car that kept pace. The driver's nudge on the wheel overrides the gap check (the blind spot still
  blocks it): the driver can see a car ahead. It only holds a lane change that hasn't started; without a fresh
  laneNudgeBP (the tracker off, the radar's side not known yet, a stale or invalid message) it holds nothing and the
  blind spot alone decides, as on stock."""
  GAP_AHEAD_MIN = 10.0  # m
  GAP_AHEAD_SLOW = 20.0  # m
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

  @classmethod
  def too_close(cls, d: float, v: float) -> bool:
    """d: the vehicle's distance ahead in the target lane, m; v: its speed relative to the car, m/s (+ pulling away)."""
    return d < cls.GAP_AHEAD_MIN or (d < cls.GAP_AHEAD_SLOW and v < 0.0)

  def blocked(self, direction, torque_applied: bool = False) -> bool:
    """True: a vehicle ahead in the target lane is too close; the lane change waits. A nudge overrides it."""
    if not self.enabled or torque_applied or direction not in self.ahead:
      return False
    return self.too_close(*self.ahead[direction])


class BPGapSlowdown:
  """BluePilot: ease off to open a gap behind a car in the target lane, as BlueCruise does.

  BlueCruise, waiting to change lanes beside a car 4-5 m ahead at its speed, eased the truck from 64 to 62 mph until
  that car was 10 m ahead, then changed lanes behind it. With BPLaneChangeGapSlowdown on (and the gap check), while a
  lane change waits on the gap check (BPTargetLaneGap.too_close, not the blind spot) and that car wasn't already
  pulling away at PULLING_AWAY or more when it began, the cruise target is lowered to SLOWER_THAN_CAR below the car's
  speed, never more than MAX_DROP below the set speed the driver had. It eases until the gap check is satisfied.
  With openpilot's longitudinal control the planner's cruise law brings the speed down at no more than -0.5 m/s^2
  (A_CRUISE_MIN). With the car's own cruise, Intelligent Cruise Button Management follows the target with set-speed
  presses (it must be on), so the set speed itself drops: once easing ends the target is the driver's set speed again
  until the car's set speed is back there, the driver presses a cruise button, or RESTORE_TIME passes.
  Easing stops when the lane change starts or ends, when the driver presses the gas or a cruise button (for the rest
  of that wait), or after MAX_TIME."""
  SLOWER_THAN_CAR = 1.34  # m/s (3 mph)
  MAX_DROP = 2.24  # m/s (5 mph) below the set speed
  PULLING_AWAY = 1.0  # m/s: a car already opening the gap this fast needs no help
  MAX_TIME = 15.0  # s
  RESTORE_TIME = 20.0  # s
  RESTORED = 0.3  # m/s: the car's set speed this close to the driver's is back

  def __init__(self, param: str = "BPLaneChangeGapSlowdown", gap_param: str = "BPLaneChangeGapCheck"):
    self.param, self.gap_param = param, gap_param
    self.params = Params()
    self.enabled = False
    self.param_read_counter = 0
    self.v_set = None  # the driver's set speed when easing began, m/s; None: nothing to set back
    self.restore = 0.0
    self.reset()

  def reset(self) -> None:
    """A new wait: the easing's state (a set speed still to be set back is kept)."""
    self.wait = 0.0
    self.cancelled = False
    self.active = False
    self.v_target = 0.0

  def update_params(self) -> None:
    if self.param_read_counter % 50 == 0:
      try:
        self.enabled = self.params.get_bool(self.param) and self.params.get_bool(self.gap_param)
      except Exception:
        self.enabled = False
    self.param_read_counter += 1

  def update(self, lane_change_state, direction, lane_nudge, v_ego: float, gas_pressed: bool, v_cruise: float,
             dt: float, cruise_button: bool = False) -> float:
    """Every planner frame: the cruise speed to plan for (v_cruise unchanged unless easing off or setting it back).
    lane_nudge: a valid and fresh laneNudgeBP, else None. cruise_button: the driver pressed a cruise button."""
    self.update_params()
    if not self.enabled or cruise_button:
      self.v_set = None
    if not self.enabled or lane_change_state != log.LaneChangeState.preLaneChange:
      self.reset()
      return self._set_back(v_cruise, dt)
    self.wait += dt
    self.cancelled = self.cancelled or gas_pressed or cruise_button or self.wait > self.MAX_TIME
    d, v = BPTargetLaneGap.NO_VEHICLE, 0.0
    if lane_nudge is not None and direction == log.LaneChangeDirection.left:
      d, v = float(lane_nudge.aheadLeft), float(lane_nudge.aheadLeftV)
    elif lane_nudge is not None and direction == log.LaneChangeDirection.right:
      d, v = float(lane_nudge.aheadRight), float(lane_nudge.aheadRightV)
    self.active = (not self.cancelled and BPTargetLaneGap.too_close(d, v) and
                   (self.active or v < self.PULLING_AWAY))
    if not self.active:
      return self._set_back(v_cruise, dt)
    if self.v_set is None:
      self.v_set = v_cruise
    self.restore = 0.0
    self.v_target = min(self.v_set, max(v_ego + v - self.SLOWER_THAN_CAR, self.v_set - self.MAX_DROP))
    return self.v_target

  def _set_back(self, v_cruise: float, dt: float) -> float:
    if self.v_set is None:
      return v_cruise
    self.restore += dt
    if v_cruise >= self.v_set - self.RESTORED or self.restore > self.RESTORE_TIME:
      self.v_set = None
      return v_cruise
    return self.v_set
