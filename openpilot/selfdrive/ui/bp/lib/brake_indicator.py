"""Braking kind: regen (including mostly-regen blended braking) or friction. The onroad red follows the brake lamps."""
from enum import IntEnum

REGEN_MIN_DECEL = 0.2  # m/s^2; below this is coasting noise
MASS_KG = 2300.0       # Mach-E
SHARE_MIN_DECEL = 0.5  # m/s^2
SHARE_MIN_SPEED = 3.0  # m/s; below either the pack/braking power ratio means nothing
REGEN_SHARE_ORANGE = 0.6  # friction or pedal braking counts as regen above this pack share

COLORS = {
  "none": (255, 255, 255),
  "brake": (255, 60, 60),
  "regen": (255, 150, 30),
}


class BrakeKind(IntEnum):
  NONE = 0
  REGEN = 1
  BRAKE = 2


def regen_share(pack_kw: float, decel: float, v_ego: float) -> float | None:
  """Fraction of braking power (mass x decel x speed) going into the pack (pack_kw > 0 = charging); None when too slow
  or too gentle to tell. A Mach-E blends regen first, so under friction or pedal braking most of it lands in the pack."""
  if decel < SHARE_MIN_DECEL or v_ego < SHARE_MIN_SPEED:
    return None
  return max(0.0, pack_kw * 1000.0 / (MASS_KG * decel * v_ego))


def brake_kind(lights_on: bool, friction: bool, regen_decel: float, pedal: bool = False, decel: float = 0.0,
               share: float | None = None) -> BrakeKind:
  """Lifting off slows a Mach-E with regen only and lights the brake lights, so without the pedal or a friction request
  a real deceleration is regen. The pedal is friction unless the pack share says otherwise."""
  if friction or pedal:
    return BrakeKind.REGEN if share is not None and share >= REGEN_SHARE_ORANGE else BrakeKind.BRAKE
  if regen_decel >= REGEN_MIN_DECEL or (lights_on and decel >= REGEN_MIN_DECEL):
    return BrakeKind.REGEN
  return BrakeKind.BRAKE if lights_on else BrakeKind.NONE


def brake_color(kind: BrakeKind) -> tuple[int, int, int]:
  return COLORS[("none", "regen", "brake")[int(kind)]]


def brake_lamps_lit(car_state_bp) -> bool:
  try:
    bls = car_state_bp.brakeLightStatus
    return bool(bls.dataAvailable and bls.brakeLightsOn)
  except (KeyError, AttributeError):
    return False


def brake_kind_from_car_state_bp(car_state_bp, car_state=None) -> BrakeKind:
  """Anything missing counts as not braking."""
  try:
    pedal = bool(car_state.brakePressed) if car_state is not None else False
    decel = -float(car_state.aEgo) if car_state is not None else 0.0
    lights = brake_lamps_lit(car_state_bp)
    lng = car_state_bp.longitudinal
    share = None
    hb = getattr(car_state_bp, 'hybridBattery', None)
    if car_state is not None and hb is not None and hb.dataAvailable:
      share = regen_share(float(hb.voltActual) * float(hb.ampsActual) / 1000.0, decel, float(getattr(car_state, 'vEgo', 0.0)))
    return brake_kind(lights, bool(lng.frictionBrake), float(lng.regenDecel), pedal, decel, share)
  except (KeyError, AttributeError):
    return BrakeKind.NONE
