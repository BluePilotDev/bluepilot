"""Coast Downhills for the 2021-23 F-150 with openpilot longitudinal.

Ported from StarPilot (firestar5683 and StarPilot contributors, MIT), downhill_coast.py
and planner changes in 3fa425f76, 6dea0ec66 and 9da91c24a.
"""
import math

from opendbc.sunnypilot.car.ford.bluepilot import longitudinal_ext
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX

COAST_ACTIVE_KEY = "coast_downhills_active"
# Older senders either ignore the coast flag (#116) or keep coasting past the margin with no lead (#86).
SENDER_READY = (getattr(longitudinal_ext, "COAST_DOWNHILLS_ACTIVE", None) == COAST_ACTIVE_KEY and
                hasattr(longitudinal_ext, "NO_LEAD_COAST_BAND"))
PARAMS_EVERY = 20  # one second at 20 Hz
COAST_MIN_ACCEL = -0.05  # m/s²
CEILING_MARGIN = 0.25  # m/s
MIN_PITCH = -math.radians(20.)
MAX_PITCH = -math.atan(0.01)


def supported(CP) -> bool:
  return SENDER_READY and CP.openpilotLongitudinalControl and CP.carFingerprint == "FORD_F_150_MK14"


def read_surplus(params) -> float:
  """Allowance over the set speed in m/s. Zero disables coasting."""
  if not params.get_bool("CoastDownhills"):
    return 0.
  try:
    mph = float(params.get("DownhillSpeedSurplus", return_default=True))
  except (TypeError, ValueError):
    return 0.
  return mph * CV.MPH_TO_MS if 0. <= mph <= 25. else 0.


def speed_error(set_speed: float, speed: float, accel: float, pitch: float, *, limit: float, delay: float) -> float | None:
  """Return zero up to the margin and a negative error above it, allowing for actuator delay."""
  if not all(map(math.isfinite, (set_speed, speed, accel, pitch, limit, delay))):
    return None
  if not 5. <= set_speed < limit or speed < set_speed or not MIN_PITCH <= pitch <= MAX_PITCH:
    return None
  return min(0., limit - speed - max(0., accel) * max(0., delay))


class CoastDownhills:
  def __init__(self, CP, params=None):
    self.supported = supported(CP)
    self.params = params if params is not None else Params()
    self.surplus = 0.
    self.frame = 0
    self.active = False

  def update(self, sm, v_cruise: float, v_ego: float, reset_state: bool, fcw: bool, should_stop: bool,
             delay: float, ceiling: float) -> float | None:
    if self.supported and self.frame % PARAMS_EVERY == 0:
      self.surplus = read_surplus(self.params)
    self.frame += 1
    self.active = False
    if self.surplus <= 0. or reset_state or fcw or should_stop:
      return None

    cs, radar = sm['carState'], sm['radarState']
    if cs.standstill or cs.gasPressed or cs.brakePressed or radar.leadOne.present or radar.leadTwo.present:
      return None

    set_speed = min(cs.vCruise, V_CRUISE_MAX) * CV.KPH_TO_MS
    limit = min(set_speed + self.surplus, V_CRUISE_MAX * CV.KPH_TO_MS)
    # Respect curve and speed limits even if they fall between the set speed and the coast margin.
    orientation = sm['carControl'].orientationNED
    if len(orientation) != 3 or abs(v_cruise - set_speed) > 1e-3 or ceiling < limit + CEILING_MARGIN:
      return None

    error = speed_error(set_speed, v_ego, cs.aEgo, orientation[1], limit=limit, delay=delay)
    self.active = error is not None
    return error

  def coasting(self, output_a_target: float) -> bool:
    return self.active and output_a_target >= COAST_MIN_ACCEL


class CoastHold:
  def __init__(self):
    self.active = False

  def update(self, LoC, limits: tuple[float, float], allow_brake: bool, plan_live: bool, *, should_stop: bool = False) -> tuple[float, float]:
    coasting = plan_live and not allow_brake and not should_stop
    if coasting != self.active:
      LoC.reset()
    self.active = coasting
    if not coasting:
      return limits
    # A zero acceleration target alone would let the integrator brake against the hill.
    low, high = limits
    coast = min(max(low, 0.), high)
    return coast, coast

  def published(self) -> list[dict]:
    return [{"key": COAST_ACTIVE_KEY, "value": b"1"}] if self.active else []
