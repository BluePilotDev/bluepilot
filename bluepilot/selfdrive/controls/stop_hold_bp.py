# ---- plain-English guide ----
# BluePilot: on a Ford under openpilot longitudinal, a door opened or the driver's belt unbuckled while the truck is
# stopped under cruise keeps the stop hold, as Ford's own cruise does.
#
# Without this, openpilot treats a door or belt as a 3 s soft disable (openpilot's doorOpen / seatbeltNotLatched),
# then disengages, stops sending the stop request and presses Cancel: on an F-150 bench the truck began moving
# 4.5-5.0 s after the door opened. Ford's stock camera keeps the hold for a door alone, a belt alone, and both.
#
# Two places use it, each through a BluePilot hook:
#   - selfdrived (keep_engaged): at rest, the door and belt events become BluePilot's hold alerts, which never
#     disengage. Moving, they stay openpilot's own, so they soft-disable exactly as before.
#   - controlsd (lateral): at rest with a door open or the belt off, steering pauses (no steer request), as the old
#     disengage ended it; it comes back once the doors are shut and the belt is on, or the truck moves.
#   - controlsd (plan, resume): once a door opens or the belt comes off at rest, the hold latches. While latched,
#     openpilot reads the plan as "stop" (so the ACC message keeps its stop request and brake bit) and does not press
#     RES itself, so it never drives off by itself, even after the door is shut or the belt buckled again.
#
# The latched hold ends only by the driver or the PCM: the accelerator (the PCM's own override; openpilot's
# longitudinal is off while it is pressed), Cancel/RES (on these Fords one button, read as Cancel while cruise is on,
# which disengages), the PCM ending cruise (disengages), or the truck moving.
# ---------------------------------
from openpilot.cereal import log, custom  # openpilot's and BluePilot's event names
from opendbc.car import structs  # CarParams, CarState

EventName = log.OnroadEvent.EventName  # openpilot's events
EventNameBP = custom.OnroadEventBP.EventName  # BluePilot's events

# openpilot's door and belt events (3 s soft disable), each with the BluePilot hold alert that stands in for it at rest
HOLD_EVENTS = (
  (EventName.doorOpen, EventNameBP.stopHoldDoorOpen),  # any of the four doors open (carstate.py, BodyInfo_3_FD1)
  (EventName.seatbeltNotLatched, EventNameBP.stopHoldSeatbeltUnlatched),  # driver's belt off (RCMStatusMessage2_FD1)
)


class StopHoldBP:
  def __init__(self, CP: structs.CarParams):
    # only a Ford with openpilot longitudinal: under Ford's own longitudinal the camera holds the stop, not openpilot
    self.applies = CP.brand == "ford" and CP.openpilotLongitudinalControl
    self.held = False  # controlsd's latch: the stop hold is kept this frame

  def at_rest_door_or_belt(self, enabled: bool, CS: structs.CarState) -> bool:
    """openpilot engaged on a Ford it drives the speed of, the ABS says the truck is stopped, and a door is open or the
    driver's belt is off."""
    # CS.standstill: the ABS's VehStop_D_Stat (DesiredTorqBrk), the truck at rest
    return bool(self.applies and enabled and CS.standstill and (CS.doorOpen or CS.seatbeltUnlatched))

  # ---- selfdrived ----
  def keep_engaged(self, enabled: bool, CS: structs.CarState, events, events_bp) -> None:
    """At rest, swap openpilot's door and belt soft disables for BluePilot's hold alerts (warnings only), so openpilot
    stays engaged and keeps holding. Moving, or not engaged, the events stay as openpilot made them."""
    if not self.at_rest_door_or_belt(enabled, CS):  # moving, not engaged, doors shut and belt on, or not this Ford:
      return  # leave openpilot's events alone (moving: the 3 s soft disable as before)
    for event, hold_alert in HOLD_EVENTS:  # door, then belt:
      if events.has(event):  # openpilot raised it this frame:
        events.remove(event)  # no soft disable at rest...
        events_bp.add(hold_alert)  # ...the driver sees the hold alert instead

  # ---- controlsd ----
  def update(self, enabled: bool, CS: structs.CarState) -> bool:
    """The latch, once per controlsd frame: set when a door opens or the belt comes off at rest; cleared by the
    accelerator, by openpilot disengaging (Cancel/RES, the PCM ending cruise) or by the truck moving. A latch, not the
    door and belt themselves: shutting the door or buckling up does not let openpilot drive off by itself."""
    if not (self.applies and enabled and CS.standstill) or CS.gasPressed:  # disengaged, moving, or the driver's gas:
      self.held = False  # the hold is over (the driver's to end, or nothing to hold)
    elif CS.doorOpen or CS.seatbeltUnlatched:  # otherwise, at rest with a door open or the belt off:
      self.held = True  # start (or keep) the hold
    # otherwise (at rest, doors shut, belt on): the latch stays as it was
    return self.held

  def plan(self, enabled: bool, CS: structs.CarState, long_plan):
    """The longitudinal plan for openpilot's speed control, called once per frame: while the hold is latched, a copy
    that says "stop", so the controller stays in (or goes to) its stopping state and the ACC message keeps its stop
    request and brake bit, even if the lead pulls away. Otherwise the plan as it came."""
    if not self.update(enabled, CS):  # no hold:
      return long_plan  # the planner's own plan
    held_plan = long_plan.as_builder()  # holding: a writable copy of this frame's plan...
    held_plan.shouldStop = True  # ...that asks to stay stopped
    return held_plan

  def lateral(self, enabled: bool, CS: structs.CarState, lat_active: bool) -> bool:
    """Steering while openpilot stays engaged through the hold: paused at rest while a door is open or the belt is
    off, so the steering module gets no steer request (LateralMotionControl 0x3D3 / LateralMotionControl2 0x3D6
    inactive) while the driver may be getting in or out. Before this hold, the 3 s soft disable ended steering the same way (MADS: paused)."""
    return lat_active and not self.at_rest_door_or_belt(enabled, CS)  # steer only with doors shut and belt on, or moving

  def resume(self, resume: bool) -> bool:
    """openpilot's own RES press (sent once the PCM holds the truck after 4 s, when the plan wants to go): not while
    the hold is latched (this frame's plan() set it), so the PCM keeps its stop mode."""
    return resume and not self.held  # press RES only with no hold
