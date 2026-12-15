# ---- plain-English guide ----
# BluePilot: Coast Downhills, ported from StarPilot (firestar5683 and StarPilot contributors, MIT; StarPilot's
# openpilot/starpilot/longitudinal/downhill_coast.py and its planner lines, commits 3fa425f76, 6dea0ec66, 9da91c24a).
#
# What it does for the car: on a descent steeper than 1 %, cruise stops braking the truck back to the set speed. The
# truck may run up to a set amount (0-25 mph, the DownhillSpeedSurplus setting) over SET; past that, cruise brakes it
# back to SET + that amount. It never asks for gas. It stands aside for a lead, a speed-limit or curve ceiling on the
# set speed, a stop, a forward collision warning, and the driver's gas or brake pedal.
#
# Where it sits in the loop:
#   1. plannerd (longitudinal_planner.py, 20 Hz): update() replaces cruise's speed error (set speed minus speed) with
#      the coasting one, which is 0 below the allowance, so cruise's own acceleration target is 0 there, not braking.
#   2. The plan then says allowBrake = False while every planner source asks for no braking (coasting()).
#   3. controlsd (100 Hz): CoastHold holds openpilot's longitudinal PID at 0 m/s^2 while the plan says so.
#      Without this, the PID would brake anyway: it closes on the truck's measured acceleration (error = target minus
#      aEgo), so a target of 0 is "hold this speed", not "coast".
#   4. It publishes coast_downhills_active to the Ford car code each frame (CarControlSP.params). opendbc's
#      LongitudinalExt then drops any prior brake latch and suppresses downhill pitch brake actuation while the
#      command stays at 0 m/s^2, so the vehicle coasts instead of holding speed on the brakes.
#
# Supported scope: 2021-23 F-150 with openpilot longitudinal control (off by default).
# ---------------------------------
import math

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX

ENABLE_PARAM = "CoastDownhills"  # the on/off setting (BOOL, off by default)
SURPLUS_PARAM = "DownhillSpeedSurplus"  # how far over SET the truck may run, mph (INT, 0-25)
MAX_SURPLUS_MPH = 25  # the most the setting accepts, mph
MIN_SET_SPEED = 5.0  # below this set speed (m/s, about 11 mph) it never coasts
CEILING_MARGIN = 0.25  # a speed-limit or curve ceiling within this of the allowance (m/s), or below it, ends the coast
MIN_GRADE = 0.01  # the descent must be steeper than this (rise over run, 1 %)
MAX_DESCENT = math.radians(20.)  # a pitch past 20 degrees down is a bad estimate, not a road (rad)
COAST_MIN_ACCEL = -0.05  # the plan coasts while every planner source asks for at least this, m/s^2
PARAMS_EVERY = 20  # read the settings every 20 planner cycles (1 s at 20 Hz), so a change applies during the drive
SUPPORTED_CARS = ("FORD_F_150_MK14",)  # the cars whose ACC command coasts on a 0 m/s^2 request


def supported(CP) -> bool:
  """True where a 0 m/s^2 command lets the car coast: openpilot longitudinal on a supported Ford."""
  return bool(CP.openpilotLongitudinalControl) and CP.carFingerprint in SUPPORTED_CARS


def read_surplus(params) -> float:
  """The allowance over SET, m/s: 0 when the setting is off or the value is unreadable or out of range."""
  try:
    if not params.get_bool(ENABLE_PARAM):  # setting off:
      return 0.  # no allowance (the feature does nothing)
    surplus_mph = float(params.get(SURPLUS_PARAM, return_default=True))  # the allowance as stored, mph
  except (TypeError, ValueError):  # unreadable value:
    return 0.  # treat as off
  if not 0. <= surplus_mph <= MAX_SURPLUS_MPH:  # outside 0-25 mph (a hand-edited param):
    return 0.  # treat as off
  return surplus_mph * CV.MPH_TO_MS  # mph to m/s


def speed_error(set_speed: float, speed: float, accel: float, pitch: float, *, limit: float, delay: float) -> float | None:
  """The speed error cruise should use while coasting, m/s, or None when it should not coast.

  set_speed, speed, limit: m/s; accel: the truck's measured acceleration, m/s^2; pitch: rad, nose down negative;
  delay: the actuator delay, s. Below the limit the error is 0 (no braking); past it, negative (brake back to it).
  It is never positive, so it never asks for gas."""
  if not all(map(math.isfinite, (set_speed, speed, accel, pitch, limit, delay))):  # a bad input:
    return None  # don't coast
  if not MIN_SET_SPEED <= set_speed < limit:  # set speed under 5 m/s, or no allowance above it:
    return None  # don't coast
  if speed < set_speed:  # below SET: cruise's own rules bring the truck up to it
    return None
  if not -MAX_DESCENT <= pitch <= -math.atan(MIN_GRADE):  # not a descent of 1 % to 20 degrees:
    return None  # don't coast
  # where the truck will be once the command takes effect (only gaining speed counts), against the limit: 0 or below
  return min(0., limit - (speed + max(0., accel) * max(0., delay)))


class CoastDownhills:
  """The planner's half: when to coast, and the speed error cruise uses then."""

  def __init__(self, CP, params=None):
    self.supported = supported(CP)  # this car coasts on a 0 m/s^2 request
    self.params = params if params is not None else Params()  # where the settings live
    self.surplus = 0.  # the allowance over SET, m/s (0 = off)
    self.frame = 0  # planner cycles since the settings were last read
    self.active = False  # this cycle's cruise target came from the coasting speed error

  def read_params(self) -> None:
    """Re-read the settings once a second, so a change applies during the drive."""
    if self.frame % PARAMS_EVERY == 0:  # once every 20 cycles (1 s):
      self.surplus = read_surplus(self.params) if self.supported else 0.  # off on an unsupported car
    self.frame += 1  # count the cycle

  def update(self, sm, v_cruise: float, v_ego: float, reset_state: bool, fcw: bool, should_stop: bool,
             delay: float, ceiling: float) -> float | None:
    """The speed error cruise should use this cycle (m/s, 0 or below), or None to leave cruise as it is.

    v_cruise: the target after Smart Cruise Control and Speed Limit Assist, m/s; v_ego: m/s; should_stop: any
    planner source asks for a stop; delay: the actuator delay, s; ceiling: the lowest speed Smart Cruise Control
    (vision or map) or Speed Limit Assist targets, m/s (V_CRUISE_UNSET, 255, when none is active)."""
    self.read_params()  # settings, once a second
    self.active = False  # assume no coasting this cycle
    if self.surplus <= 0.:  # setting off, 0 mph, or not a supported car:
      return None  # leave cruise alone
    if reset_state or fcw or should_stop:  # not engaged, a collision warning, or a stop ahead:
      return None  # leave cruise alone

    CS = sm['carState']  # the car's state
    set_speed = min(CS.vCruise, V_CRUISE_MAX) * CV.KPH_TO_MS  # the set speed the driver chose, m/s
    # a speed-limit or curve ceiling (or a forced slow-down) moved the target below the set speed: obey it
    if abs(v_cruise - set_speed) > 1e-3:
      return None
    # a lead car (either radar track): the following rules own the speed
    radar = sm['radarState']
    if radar.leadOne.present or radar.leadTwo.present:
      return None
    if CS.standstill or CS.gasPressed or CS.brakePressed:  # stopped, or the driver is on a pedal:
      return None  # leave cruise alone

    orientation = sm['carControl'].orientationNED  # roll, pitch, yaw of the road under the truck, rad
    if len(orientation) != 3:  # no road pitch yet:
      return None  # leave cruise alone
    limit = min(set_speed + self.surplus, V_CRUISE_MAX * CV.KPH_TO_MS)  # the most the truck may run, m/s
    # a speed-limit or curve ceiling at or under the allowance (it may sit above SET, so the target check above misses
    # it): the truck must not coast past it
    if ceiling < limit + CEILING_MARGIN:
      return None
    error = speed_error(set_speed, v_ego, CS.aEgo, orientation[1], limit=limit, delay=delay)  # 0 below it, negative past it
    self.active = error is not None  # coasting this cycle when the error applies
    return error

  def coasting(self, output_a_target: float) -> bool:
    """True when the plan should forbid braking: coasting this cycle, and no planner source asks to slow (m/s^2)."""
    return self.active and output_a_target >= COAST_MIN_ACCEL  # coasting, and the lowest request is about 0 or above


def coast_pid_limits(limits: tuple[float, float], coasting: bool) -> tuple[float, float]:
  """The PID's (lowest, highest) command, m/s^2: while coasting, both pinned to 0 (no brake, no gas).

  limits: what the car allows otherwise."""
  low, high = limits  # the car's own limits, m/s^2
  if not coasting:  # not coasting:
    return low, high  # unchanged
  low = min(max(low, 0.), high)  # no braking: the command may not go below 0 (nor above the car's highest)
  high = max(min(high, 0.), low)  # no gas: the command may not go above 0 (nor below the new lowest)
  return low, high


# the key the Ford car code reads (opendbc longitudinal_ext.COAST_DOWNHILLS_ACTIVE): published with the settings each frame
COAST_ACTIVE_KEY = "coast_downhills_active"


class CoastHold:
  """controlsd's half: holds the longitudinal PID at 0 m/s^2 while the plan coasts, and tells the Ford car code."""

  def __init__(self):
    self.active = False  # coasting this control frame (100 Hz)

  def update(self, LoC, limits: tuple[float, float], allow_brake: bool, plan_live: bool, *, should_stop: bool = False) -> tuple[float, float]:
    """The PID limits for this frame (m/s^2). allow_brake: the plan's allowBrake; plan_live: a plan has arrived and
    plannerd is alive and valid (a plan never received reads allowBrake False, a dead one keeps its last value)."""
    coasting = plan_live and not allow_brake and not should_stop  # a local stop hold takes priority over coasting
    if coasting != self.active:  # entering or leaving a coast:
      LoC.reset()  # start the PID afresh: no integrator carried into the hold, nor out of it into braking
    self.active = coasting  # remember for the next frame and for the car code
    return coast_pid_limits(limits, coasting)  # pinned at 0 while coasting

  def published(self) -> list[dict]:
    """The per-frame entry for the Ford car code (CarControlSP.params): present only while coasting, so with the
    setting off the message is the same as before (the car code reads a missing entry as not coasting)."""
    return [{"key": COAST_ACTIVE_KEY, "value": b"1"}] if self.active else []
