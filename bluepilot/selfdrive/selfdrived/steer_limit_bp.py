"""BluePilot: "Turn Exceeds Steering Limit" (steerSaturated) on a Ford when the steering module is at its torque limit
and the car is turning measurably less than asked (#658).

The Ford lateral library sets controllerStateBP.lateral.pscmLimitAlert when the module has reported its torque limit
reached for its dwell while the library asks it to steer (opendbc/bluepilot_lateral/layer/lateral.py), under Database
Tuning and BluePilot's own lateral alike. The flag is the cause, not the outcome: a 2026 Super Duty's module
(PC3C-14D003-BH) reports it in nearly every curve above about 1 m/s^2 while the truck makes 0.95 to 1.00 of the turn.
What the driver must act on is the car running wide, so this also needs a shortfall: the turn asked of the car (the
model's curvature times speed squared, selfdrived's `desired_lateral_accel`) against the turn it makes (the calibrated
IMU's yaw rate times speed).

  - The IMU, not the car's yaw sensor: some Fords' yaw sensors carry a fixed bias (about 0.02 rad/s on a Mach-E and an
    Explorer), which at 30 mph is about 0.27 m/s^2. The IMU is the one excessive actuation reads.
  - The request is taken at its smallest over the car's response lag, so a turn the car has not had time to follow
    is no shortfall on the way into a curve.
  - The shortfall is in m/s^2, not a ratio: the car's drift off its path grows with it alone (1/2 * a * t^2), the
    same at 15 mph as at 70.
  - At the limit and still making the turn, `at_limit` is set instead, and with Show Steering at Limit on
    (BPShowSteerAtLimit, off by default) `note`: selfdrived shows a quiet "Steering at Limit" (events_bp.steerAtLimit),
    with no chime. On some modules that is nearly every curve, so it is the driver's choice.
  - Once per curve: after it has fired, the alert comes back only once the request has dropped below selfdrived's
    `turning` threshold or the driver has taken over, so a module flickering between "close" and "reached" through one
    curve gives one alert.

The numbers come from local drives on five modules, replayed through this class. Super Duty, Database Tuning, four
drives, 32 minutes hands off: 29 alerts on the flag alone, 8 with the shortfall, in the tight 30 mph curves and a 69
mph, 4.6 m/s^2 curve, and the driver took over after 6 of the 8. The same truck on BluePilot's own lateral: 4 to 1.
F-150 (ML3V-14D003-BD, RL14-14D003-AC), Escape (PZ11-14D003-FA) and Mach-E (LJ9C-14D003-GA), seven and a half hours
hands off: the flag came up in a turn once, on the Escape, and the driver took over 0.6 s later; none with the shortfall.

openpilot's own check (the car more than 1.2 times short, with the controller saturated) is unchanged and runs before
this. A Ford whose module reports no limit status never sets the flag, so only openpilot's check applies there.
"""
from collections import deque

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL

SERVICE = "controllerStateBP"
NOTE_PARAM = "BPShowSteerAtLimit"

TURNING = 1.0    # m/s^2: selfdrived's `turning` threshold, which also re-arms the alert
SHORTFALL = 0.4  # m/s^2: the car turns at least this much less than asked
HOLD = 0.5       # s: held this long, then raised while the module is at its limit
LAG = 0.3        # s: the car's response lag, over which the request is taken at its smallest

HOLD_FRAMES = int(round(HOLD / DT_CTRL))
LAG_FRAMES = int(round(LAG / DT_CTRL)) + 1
NOTE_READ_FRAMES = int(round(1. / DT_CTRL))  # the note's setting, read once a second


class SteerLimitBP:
  def __init__(self, sm: messaging.SubMaster | None = None, params: Params | None = None):
    # its own SubMaster, so selfdrived's own (and its communication checks) stay as upstream has them; conflated, so
    # each read takes the newest status
    self.sm = sm if sm is not None else messaging.SubMaster([SERVICE])
    self._requests: deque[float] = deque(maxlen=LAG_FRAMES)
    self._last_frame = -1
    self._short_frames = 0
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
    self._armed = True
    self._firing = False

  def _at_limit(self) -> bool:
    self.sm.update(0)
    return bool(self.sm.alive[SERVICE] and self.sm[SERVICE].lateral.pscmLimitAlert)

  def saturated(self, frame: int, desired_lateral_accel: float, speed: float, yaw_rate: float | None) -> bool:
    """Whether steerSaturated is raised this frame. Called on each of selfdrived's frames inside its own gate (lateral
    active, the driver hands off for 2 s); a frame missed means the gate closed, and the alert starts over.
    desired_lateral_accel and speed: selfdrived's own. yaw_rate: the calibrated IMU's, rad/s, curvature's sign
    (None: no pose yet)."""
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
    if at_limit and self._short_frames >= HOLD_FRAMES and (self._armed or self._firing):
      self._armed = False
      self._firing = True
      self.at_limit = False
      return True
    self._firing = False
    self.at_limit = at_limit
    return False
