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

  On a Ford whose camera sends the turn request (TRON: the 2025-26 F-150; and the F-150 Lightning, from its logs) with
  BPLaneChangeBlinkerHold on, the car code sets the camera's turn request in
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
    """True on the cars the car code sends the turn request on: its rule, turn_request_supported (opendbc
    sunnypilot/car/ford/bluepilot/turn_request.py: TRON and the Lightning). A pin without the rule: TRON."""
    try:
      cp_bytes = params.get("CarParams")
      if not cp_bytes:
        return False
      with car.CarParams.from_bytes(cp_bytes) as CP:
        if CP.brand != "ford":
          return False
        try:
          from opendbc.sunnypilot.car.ford.bluepilot.turn_request import turn_request_supported
        except ImportError:  # a pin before the rule: TRON only
          return bool(CP.flags & FordFlags.TRON)
        return turn_request_supported(CP)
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
