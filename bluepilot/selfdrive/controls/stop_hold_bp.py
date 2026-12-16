"""Keep Ford's stop request when a door or belt event would otherwise disengage cruise at rest."""
from opendbc.car import structs
from openpilot.cereal import custom, log

HOLD_EVENTS = (
  (log.OnroadEvent.EventName.doorOpen, custom.OnroadEventBP.EventName.stopHoldDoorOpen),
  (log.OnroadEvent.EventName.seatbeltNotLatched, custom.OnroadEventBP.EventName.stopHoldSeatbeltUnlatched),
)


class StopHoldBP:
  def __init__(self, CP: structs.CarParams):
    self.applies = CP.brand == "ford" and CP.openpilotLongitudinalControl
    self.held = False
    self.block_resume = False

  def at_rest_door_or_belt(self, enabled: bool, CS: structs.CarState) -> bool:
    return self.applies and enabled and CS.standstill and (CS.doorOpen or CS.seatbeltUnlatched)

  def keep_engaged(self, enabled: bool, CS: structs.CarState, events, events_bp) -> None:
    """In selfdrived, keep the original soft disables while moving."""
    if self.at_rest_door_or_belt(enabled, CS):
      for event, alert in HOLD_EVENTS:
        if events.has(event):
          events.remove(event)
          events_bp.add(alert)

  def update(self, CC: structs.CarControl, CS: structs.CarState, plan):
    """In controlsd, closing a door or buckling up must not restart the car."""
    warning = self.at_rest_door_or_belt(CC.enabled, CS)
    if warning:
      CC.latActive = False

    self.held = (self.held or warning) and CC.enabled and CS.standstill and not CS.gasPressed
    # The pedal overrides the hold, but openpilot must not add a RES press during the warning.
    self.block_resume = self.held or warning
    if self.held and not plan.shouldStop:
      plan = plan.as_builder()
      plan.shouldStop = True
    return plan
