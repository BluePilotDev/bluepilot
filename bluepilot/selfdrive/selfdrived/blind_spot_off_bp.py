"""BluePilot: Turn Signal Views' "Blind Spot Monitoring Off" alert.

With the trailer-light relay's bit set, opendbc reads a side whose blind-spot monitoring isn't On as occupied, which
holds lane changes toward it, and sets carStateBP.blindSpotMonitoringOff (opendbc sunnypilot/car/ford/bluepilot/
trailer_light.py blind_spot_off). selfdrived raises the alert from it, in or out of control, so the driver knows why.
"""
import openpilot.cereal.messaging as messaging
from openpilot.bluepilot.selfdrive.selfdrived.events_bp import EventNameBP, EventsBP

SERVICE = "carStateBP"


class BlindSpotOffBP:
  def __init__(self, sm: messaging.SubMaster | None = None):
    # its own SubMaster, so selfdrived's own (and its communication checks) stay as upstream has them; conflated, so
    # each read takes the newest state
    self.sm = sm if sm is not None else messaging.SubMaster([SERVICE])

  def update(self, events_bp: EventsBP) -> None:
    self.sm.update(0)
    if self.sm.alive[SERVICE] and self.sm[SERVICE].blindSpotMonitoringOff:
      events_bp.add(EventNameBP.blindSpotMonitoringOff)
