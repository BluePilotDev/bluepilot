"""BluePilot: the Ford steering module's own word that it is at its torque limit, for selfdrived's "Turn Exceeds
Steering Limit" (steerSaturated).

The Ford lateral library sets controllerStateBP.lateral.pscmLimitAlert when the module has reported its torque limit
reached for its dwell while the library asks it to steer (opendbc/bluepilot_lateral/layer/lateral.py). selfdrived
raises the alert from it inside its own gate (lateral active, the driver hands off for 2 s) where the request is a
turn, beside openpilot's own saturation check, which stays as it is. openpilot's check also needs the car to fall
more than 1.2 times short; at the module's limit on the motorway the truck gave 0.89 of the target, so that check
never fired there. A Ford whose module reports no limit status never sets the field, so
openpilot's check alone applies there, unchanged, and on every Ford with Database Tuning off (selfdrived builds
this only with the setting on).
"""
import openpilot.cereal.messaging as messaging

SERVICE = "controllerStateBP"


class SteerLimitBP:
  def __init__(self, sm: messaging.SubMaster | None = None):
    # its own SubMaster, so selfdrived's own (and its communication checks) stay as upstream has them; conflated, so
    # each read takes the newest status
    self.sm = sm if sm is not None else messaging.SubMaster([SERVICE])

  def saturated(self, turning: bool) -> bool:
    """Whether the module's word raises steerSaturated this frame: the request is a turn (selfdrived's `turning`) and
    the library's current status says the module has been at its limit for the dwell."""
    self.sm.update(0)
    return bool(turning and self.sm.alive[SERVICE] and self.sm[SERVICE].lateral.pscmLimitAlert)
