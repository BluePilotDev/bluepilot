"""BluePilot: ICBM under openpilot longitudinal on a Ford (BluePilotDev/bluepilot#344).

sunnypilot switches ICBM off whenever openpilot longitudinal is on, because openpilot then normally owns the set
speed. A Ford's PCM keeps its own set speed under openpilot longitudinal: it holds the car to it and still takes
Set+/Set- presses. So Speed Limit Assist there asks the driver to park the cluster at 70/80 mph (120/130 km/h) as a
ceiling. With the ICBM toggle on, a Ford under openpilot longitudinal instead runs as it does with ICBM on stock ACC:
openpilot keeps the set speed (CarParamsSP.pcmCruiseSpeed is False), ICBM presses Set+/Set- until the PCM's matches
it, and Speed Limit Assist writes a limit into openpilot's set speed.

sunnypilot removes the toggle under openpilot longitudinal, so there nothing changes until it is switched on. A Ford
that has it on with stock ACC keeps it on when openpilot longitudinal is turned on later, where it used to be removed.

The hooks that call this file: sunnypilot's car interfaces.py (the toggle), speed_limit_assist.py and events.py
(Speed Limit Assist), selfdrived.py (CarParamsSP for the prompt), controlsd.py (acceleration limits), ICBM's
controller.py (the cluster target), and the settings that offer the toggle (ui_state.py, the comma 3X cruise page,
sunnylink's cruise page)."""
import numpy as np

from openpilot.cereal import custom, messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
CURVE_SOURCES = (LongitudinalPlanSource.sccVision, LongitudinalPlanSource.sccMap)

OP_LONG_NOTE = ("With sunnypilot Longitudinal Control on a Ford: openpilot keeps the set speed and presses Set+/Set- until " +
                "the car's set speed matches it. Speed Limit Assist then changes the set speed itself, and the cluster " +
                "no longer has to be parked at 70/80 mph (120/130 km/h).")


def icbm_stays_with_op_long(CP) -> bool:
  """The ICBM toggle stays available under openpilot longitudinal: a Ford."""
  return CP is not None and CP.brand == "ford"


def icbm_manages_pcm_set_speed(CP, CP_SP) -> bool:
  """ICBM is on under openpilot longitudinal: the PCM holds a set speed, and openpilot moves it with presses."""
  return bool(CP.openpilotLongitudinalControl and CP.pcmCruise and not CP_SP.pcmCruiseSpeed)


def accel_limit_cruise_speed(CS, v_cruise: float) -> float:
  """The set speed (m/s) for the acceleration limits while ICBM manages the PCM's set speed.

  A Ford's PCM stops accelerating near its own set speed, and the limits taper there so the accel PID does not
  wind up against it. openpilot's set speed can be above the PCM's while ICBM walks the PCM up, so the limits use
  whichever is lower."""
  pcm_set_speed = CS.cruiseState.speed
  return min(v_cruise, pcm_set_speed) if pcm_set_speed > 0 else v_cruise


def cluster_target(CS, LP_SP) -> float:
  """The speed (m/s) ICBM walks the PCM's set speed to while it manages it under openpilot longitudinal.

  The PCM's set speed is only a ceiling there: openpilot slows for a curve through its own acceleration command.
  Walking the cluster down to a Smart Cruise Control curve target and back up adds nothing to that (44 -> 29 -> 50
  in 6 s on a drive), and near its set speed a Ford's PCM delivers only part of the acceleration openpilot asks for
  on the way out of the curve. So while a curve target leads the plan, the target is openpilot's set speed, or
  Speed Limit Assist's when that is active and lower. Any other plan target is used as it is.

  The set speed is taken through the same 32-bit float the plan's own target is sent as: a set speed that falls on
  a half (54.5 km/h) otherwise rounds to a different cluster value in a curve than on the straight before it."""
  if LP_SP.longitudinalPlanSource not in CURVE_SOURCES:
    return LP_SP.vTarget
  target = float(np.float32(CS.vCruise * CV.KPH_TO_MS))
  assist = LP_SP.speedLimit.assist
  if assist.active and assist.vTarget > 0:
    target = min(target, assist.vTarget)
  return target


class _DriveCarParamsSP:
  """This drive's CarParamsSP, for code that is only handed CarParams (selfdrived's alert callbacks). selfdrived sets
  it before its loop starts, so no alert reads a param on the 100 Hz loop. Another process that builds these alerts
  reads it once."""
  value = None

  @classmethod
  def set(cls, CP_SP) -> None:
    cls.value = CP_SP

  @classmethod
  def get(cls):
    if cls.value is None:
      data = Params().get("CarParamsSP")
      if data is not None:
        cls.value = messaging.log_from_bytes(data, custom.CarParamsSP)
    return cls.value

  @classmethod
  def reset(cls) -> None:
    cls.value = None


def set_drive_car_params_sp(CP_SP) -> None:
  """selfdrived hands over the CarParamsSP it runs on, for icbm_manages_pcm_set_speed_this_drive."""
  _DriveCarParamsSP.set(CP_SP)


def icbm_manages_pcm_set_speed_this_drive(CP) -> bool:
  """icbm_manages_pcm_set_speed for a caller without CarParamsSP. False until CarParamsSP has been written."""
  if not (CP.openpilotLongitudinalControl and CP.pcmCruise):
    return False
  CP_SP = _DriveCarParamsSP.get()
  return CP_SP is not None and not CP_SP.pcmCruiseSpeed
