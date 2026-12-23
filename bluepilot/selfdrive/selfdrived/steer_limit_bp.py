"""BluePilot: "Turn Exceeds Steering Limit" (steerSaturated) on a Ford when the steering module is at its torque limit
and the car is running wide: turning measurably less than asked, or at the outer lane line (#658).

The Ford lateral library sets controllerStateBP.lateral.pscmLimitAlert when the module has reported its torque limit
reached for its dwell while the library asks it to steer (opendbc/bluepilot_lateral/layer/lateral.py), under Database
Tuning and BluePilot's own lateral alike. The flag is the cause, not the outcome: a 2026 Super Duty's module
(PC3C-14D003-BH) reports it in nearly every curve above about 1 m/s^2 while the truck makes 0.95 to 1.00 of the turn.
What the driver must act on is the car running wide, so this also needs one of two outcomes:

  - a shortfall: the turn asked of the car (the model's curvature times speed squared, selfdrived's
    `desired_lateral_accel`) against the turn it makes (the calibrated IMU's yaw rate times speed);
  - the outer lane line: with the flag seen in this curve, the car's side within CLEARANCE of the model's outer lane
    line, held for NEAR_HOLD. On a long fast curve the car can make nearly all of the turn asked and still drift out,
    because the request itself falls short of the road: on the Super Duty at 71 mph the IMU's shortfall stayed at 0.1
    to 0.2 m/s^2 while the truck went from half a meter inside the line to 0.7 m over it. Only its place in the lane
    shows that. The flag may drop before the car reaches the line, so it counts once seen in the curve.

  - The IMU, not the car's yaw sensor: some Fords' yaw sensors carry a fixed bias (about 0.02 rad/s on a Mach-E and an
    Explorer), which at 30 mph is about 0.27 m/s^2. The IMU is the one excessive actuation reads.
  - The request is taken at its smallest over the car's response lag, so a turn the car has not had time to follow
    is no shortfall on the way into a curve.
  - The shortfall is in m/s^2, not a ratio: the car's drift off its path grows with it alone (1/2 * a * t^2), the
    same at 15 mph as at 70.
  - At the limit and still making the turn, `at_limit` is set instead, and with Show Steering at Limit on
    (BPShowSteerAtLimit, off by default) `note`: selfdrived shows a quiet "Steering at Limit" (events_bp.steerAtLimit),
    with no chime. On some modules that is nearly every curve, so it is the driver's choice.
  - The car's half width is taken as HALF_WIDTH, a full-size truck's, for every Ford: a narrower car is warned a
    little before its side reaches the line. Lane lines the model is unsure of (LINE_PROB) count for nothing, so on an
    unmarked road only the shortfall applies. Nor do they count during a lane change (LANE_CHANGING, the states
    selfdrived raises laneChange in): one to the outside of a curve crosses the outer line on purpose, and on a module
    that reports its limit in most curves it would sound the alert every time. The shortfall still applies.
  - Once per curve: after it has fired, the alert comes back only once the request has dropped below selfdrived's
    `turning` threshold or the driver has taken over, so a module flickering between "close" and "reached" through one
    curve gives one alert.

The numbers come from local drives on five modules, replayed through this class. Super Duty, Database Tuning, four
drives, 32 minutes hands off: 29 alerts on the flag alone, 8 with the shortfall alone, 13 with the lane line too. The
lane line adds the 71 mph curve above, 1.7 s before openpilot's own check and as the truck reached the line, and four
curves where the truck came within 0.1 m of it. The same truck on BluePilot's own lateral: 4 to 2.
F-150 (ML3V-14D003-BD, RL14-14D003-AC), Escape (PZ11-14D003-FA) and Mach-E (LJ9C-14D003-GA), seven and a half hours
hands off: the flag came up in a turn once, on the Escape, and the driver took over 0.6 s later; none with the shortfall.

openpilot's own check (the car more than 1.2 times short, with the controller saturated) is unchanged and runs before
this. A Ford whose module reports no limit status never sets the flag, so only openpilot's check applies there.
"""
from collections import deque

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL

SERVICE = "controllerStateBP"
NOTE_PARAM = "BPShowSteerAtLimit"

TURNING = 1.0    # m/s^2: selfdrived's `turning` threshold, which also re-arms the alert
SHORTFALL = 0.4  # m/s^2: the car turns at least this much less than asked
HOLD = 0.5       # s: held this long, then raised while the module is at its limit
LAG = 0.3        # s: the car's response lag, over which the request is taken at its smallest
CLEARANCE = 0.1  # m: the car's side this close to the outer lane line (or over it)
NEAR_HOLD = 0.3  # s: held this long, with the module's flag seen in the curve
HALF_WIDTH = 1.0  # m: half a full-size Ford truck's body, used for every Ford
LINE_PROB = 0.5  # the model's confidence in a lane line, under which it counts for nothing
LANE_CHANGING = (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)

HOLD_FRAMES = int(round(HOLD / DT_CTRL))
LAG_FRAMES = int(round(LAG / DT_CTRL)) + 1
NEAR_HOLD_FRAMES = int(round(NEAR_HOLD / DT_CTRL))
NOTE_READ_FRAMES = int(round(1. / DT_CTRL))  # the note's setting, read once a second


class SteerLimitBP:
  def __init__(self, sm: messaging.SubMaster | None = None, params: Params | None = None):
    # its own SubMaster, so selfdrived's own (and its communication checks) stay as upstream has them; conflated, so
    # each read takes the newest status
    self.sm = sm if sm is not None else messaging.SubMaster([SERVICE])
    self._requests: deque[float] = deque(maxlen=LAG_FRAMES)
    self._last_frame = -1
    self._short_frames = 0
    self._near_frames = 0
    self._flag_seen = False  # the module's flag, in this curve
    self._armed = True
    self._firing = False
    # after a call that returned False: the module is at its limit in this turn
    self.at_limit = False
    self._params = params if params is not None else Params()
    self._note_on = False
    self._note_read_in = 0  # frames until the setting is read again

  @property
  def note(self) -> bool:
    """selfdrived's quiet "Steering at Limit": at the limit and still making the turn, with the setting on."""
    return self.at_limit and self._note_on

  def _reset(self) -> None:
    self._requests.clear()
    self._short_frames = 0
    self._near_frames = 0
    self._flag_seen = False
    self._armed = True
    self._firing = False

  def _at_limit(self) -> bool:
    self.sm.update(0)
    return bool(self.sm.alive[SERVICE] and self.sm[SERVICE].lateral.pscmLimitAlert)

  @staticmethod
  def _outer_clearance(model, desired_lateral_accel: float) -> float | None:
    """From the car's side to the lane line outside the turn, m (negative: over it), by the model's nearest lane lines
    at the car. None without a line the model is sure of, or during a lane change. The model's y is to the right; a
    left turn runs wide right."""
    if model is None or len(model.laneLines) < 3 or len(model.laneLineProbs) < 3:
      return None
    if model.meta.laneChangeState in LANE_CHANGING:
      return None
    left = desired_lateral_accel > 0
    i = 2 if left else 1
    points = model.laneLines[i].y
    if len(points) == 0 or model.laneLineProbs[i] < LINE_PROB:
      return None
    return (points[0] if left else -points[0]) - HALF_WIDTH

  def saturated(self, frame: int, desired_lateral_accel: float, speed: float, yaw_rate: float | None,
                model=None) -> bool:
    """Whether steerSaturated is raised this frame. Called on each of selfdrived's frames inside its own gate (lateral
    active, the driver hands off for 2 s), whether or not openpilot's own check fires; a frame missed means the gate
    closed, and the alert starts over. desired_lateral_accel and speed: selfdrived's own. yaw_rate: the calibrated
    IMU's, rad/s, curvature's sign (None: no pose yet). model: modelV2, for its lane lines (None: none)."""
    if frame != self._last_frame + 1:
      self._reset()
    self._last_frame = frame
    if self._note_read_in <= 0:
      self._note_read_in = NOTE_READ_FRAMES
      self._note_on = self._params.get_bool(NOTE_PARAM)
    self._note_read_in -= 1

    turning = abs(desired_lateral_accel) > TURNING
    if not turning:
      self._armed = True
      self._flag_seen = False

    # the smallest request over the response lag, with the sign it has now (none if the turn changed sides in it)
    self._requests.append(desired_lateral_accel)
    same_side = all((a > 0) == (desired_lateral_accel > 0) for a in self._requests)
    request = min(abs(a) for a in self._requests) if same_side else 0.

    if yaw_rate is None or request <= TURNING:
      self._short_frames = 0
    else:
      delivered = yaw_rate * speed * (1. if desired_lateral_accel > 0 else -1.)  # along the turn asked for
      self._short_frames = self._short_frames + 1 if request - delivered > SHORTFALL else 0

    at_limit = turning and self._at_limit()
    self._flag_seen = self._flag_seen or at_limit

    clearance = self._outer_clearance(model, desired_lateral_accel) if turning else None
    self._near_frames = self._near_frames + 1 if clearance is not None and clearance < CLEARANCE else 0

    running_wide = (at_limit and self._short_frames >= HOLD_FRAMES) or (self._flag_seen and self._near_frames >= NEAR_HOLD_FRAMES)
    if running_wide and (self._armed or self._firing):
      self._armed = False
      self._firing = True
      self.at_limit = False
      return True
    self._firing = False
    self.at_limit = at_limit
    return False
