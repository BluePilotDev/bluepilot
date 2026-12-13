"""The stop hold through a door or belt at rest (stop_hold_bp.py), run through openpilot's own pipeline: CarEvents makes
the events from carState, the hook swaps them as selfdrived does, openpilot's state machine decides what stays engaged,
and a second instance plays controlsd's part (the held plan and openpilot's own RES press) every frame, with the lead
gone (the plan wants to go) and the PCM in its stop mode (openpilot would press RES). Door, belt, and both at rest
hold; the same while moving disengage after 3 s as before; Cancel, the accelerator, and the PCM ending cruise end the
hold, while shutting the door does not."""
import unittest

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom
from opendbc.car.structs import car
from opendbc.car.ford.values import CAR
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.events import Events, ET
from openpilot.selfdrive.selfdrived.state import StateMachine, SOFT_DISABLE_TIME

from openpilot.bluepilot.selfdrive.controls.stop_hold_bp import StopHoldBP
from openpilot.bluepilot.selfdrive.selfdrived.events_bp import EventsBP

State = log.SelfdriveState.OpenpilotState
EventName = log.OnroadEvent.EventName
EventNameBP = custom.OnroadEventBP.EventName
ButtonType = car.CarState.ButtonEvent.Type

# longer than openpilot's 3 s soft disable, with margin
RUN_S = SOFT_DISABLE_TIME + 2


def _cp(op_long=True):
  return car.CarParams.new_message(brand="ford", carFingerprint=CAR.FORD_F_150_MK14, openpilotLongitudinalControl=op_long,
                                   pcmCruise=True)


def _cs(moving=False, door=False, belt_off=False, gas=False, cruise=True, buttons=()):
  """A Ford's carState under cruise, in drive: stopped or at 10 m/s, with the door, belt, gas and buttons given."""
  cs = car.CarState.new_message(vEgo=10.0 if moving else 0.0, standstill=not moving, doorOpen=door,
                                seatbeltUnlatched=belt_off, gasPressed=gas, gearShifter=car.CarState.GearShifter.drive,
                                canValid=True)
  cs.cruiseState.available = True
  cs.cruiseState.enabled = cruise
  cs.buttonEvents = [car.CarState.ButtonEvent(type=b, pressed=True) for b in buttons]
  return cs


def _lead_gone_plan():
  """The planner's longitudinalPlan as controlsd receives it (a message reader), with the lead gone: go."""
  msg = messaging.new_message("longitudinalPlan")
  msg.longitudinalPlan.shouldStop = False
  msg.longitudinalPlan.aTarget = 0.5
  return messaging.log_from_bytes(msg.to_bytes()).longitudinalPlan


class _Drive:
  """One Ford, frame by frame: selfdrived's event step, then controlsd's hold."""
  def __init__(self, CP):
    self.car_events = CarEvents(CP)
    self.selfdrived_hold = StopHoldBP(CP)  # selfdrived's instance
    self.controlsd_hold = StopHoldBP(CP)  # controlsd's instance (its own process, its own latch)
    self.sm = StateMachine()
    self.sm.state = State.enabled  # engaged under cruise, as at the stop
    self.cs_prev = _cs()
    self.events = Events()
    self.events_bp = EventsBP()
    self.should_stop = False  # what controlsd hands its speed controller
    self.resume = True  # openpilot's own RES press
    self.lat_active = True  # openpilot steering

  def step(self, cs):
    enabled = self.sm.state != State.disabled
    self.events = Events()
    self.events.add_from_msg(self.car_events.update(cs, self.cs_prev, car.CarControl.new_message()).to_msg())
    self.events_bp = EventsBP()
    self.selfdrived_hold.keep_engaged(enabled, cs, self.events, self.events_bp)  # the selfdrived hook
    enabled, _ = self.sm.update(self.events)
    # controlsd's hooks, on selfdriveState's enabled: steering and the plan (state_control), then RES (publish)
    self.lat_active = self.controlsd_hold.lateral(enabled, cs, enabled)
    self.should_stop = self.controlsd_hold.plan(enabled, cs, _lead_gone_plan()).shouldStop
    self.resume = self.controlsd_hold.resume(enabled and cs.cruiseState.enabled)
    self.cs_prev = cs

  def run(self, cs, seconds=RUN_S):
    for _ in range(int(seconds / DT_CTRL)):
      self.step(cs)


class TestStopHoldAtRest(unittest.TestCase):
  """Stopped under openpilot cruise: Ford's camera keeps the hold for door, belt, and both; openpilot now does too,
  with its hold alert, the stop request kept, steering paused, and no RES of its own."""
  def assertHeld(self, drive):
    self.assertTrue(drive.should_stop)  # lead gone: still stopped (ACC stop request and brake bit kept)
    self.assertFalse(drive.resume)  # openpilot presses no RES

  def assertNotHeld(self, drive):
    self.assertFalse(drive.should_stop)
    self.assertTrue(drive.resume)

  def test_holds_at_rest_for_door_and_belt(self):
    cases = (
      ("door_open", True, False, [EventNameBP.stopHoldDoorOpen]),
      ("belt_off", False, True, [EventNameBP.stopHoldSeatbeltUnlatched]),
      ("door_open_and_belt_off", True, True, [EventNameBP.stopHoldDoorOpen, EventNameBP.stopHoldSeatbeltUnlatched]),
    )
    for label, door, belt_off, alert_events in cases:
      with self.subTest(case=label):
        drive = _Drive(_cp())
        drive.run(_cs(door=door, belt_off=belt_off))
        self.assertEqual(drive.sm.state, State.enabled)  # still engaged after 5 s: no soft disable
        self.assertFalse(drive.events.contains(ET.SOFT_DISABLE))
        for event in alert_events:
          self.assertTrue(drive.events_bp.has(event))  # the driver is told the stop is held
        self.assertHeld(drive)
        self.assertFalse(drive.lat_active)  # no steer request while the driver may be getting out

  def test_no_door_no_hold(self):
    """Doors shut and belt on at the stop: openpilot's normal stop, free to follow the lead off."""
    drive = _Drive(_cp())
    drive.run(_cs(), seconds=1)
    self.assertNotHeld(drive)

  def test_door_shut_again_keeps_the_hold(self):
    """A passenger gets out and shuts the door: openpilot still does not drive off by itself; the gas ends it."""
    drive = _Drive(_cp())
    drive.run(_cs(door=True), seconds=1)
    drive.run(_cs(), seconds=1)
    self.assertEqual(drive.sm.state, State.enabled)
    self.assertEqual(len(drive.events_bp), 0)  # nothing open: no alert
    self.assertHeld(drive)
    self.assertTrue(drive.lat_active)  # doors shut, belt on: steering back
    drive.step(_cs(gas=True))  # the driver's gas
    self.assertNotHeld(drive)
    drive.step(_cs())  # gas lifted before the truck moved: the hold is over
    self.assertNotHeld(drive)

  def test_soft_disable_started_moving_ends_at_the_stop(self):
    """A door opened while rolling up to the stop: the soft disable starts as before, and stops once the truck is at
    rest inside its 3 s, where the hold takes over."""
    drive = _Drive(_cp())
    drive.run(_cs(moving=True, door=True), seconds=1)
    self.assertEqual(drive.sm.state, State.softDisabling)
    drive.run(_cs(door=True))
    self.assertEqual(drive.sm.state, State.enabled)
    self.assertHeld(drive)


class TestMovingUnchanged(unittest.TestCase):
  """Moving, the door and belt soft-disable and disengage after 3 s, exactly as before."""
  def test_moving_still_soft_disables(self):
    for label, door, belt_off in (("door_open", True, False), ("belt_off", False, True), ("door_open_and_belt_off", True, True)):
      with self.subTest(case=label):
        drive = _Drive(_cp())
        cs = _cs(moving=True, door=door, belt_off=belt_off)
        drive.step(cs)
        self.assertEqual(drive.sm.state, State.softDisabling)
        self.assertEqual(len(drive.events_bp), 0)  # no hold alert
        self.assertFalse(drive.should_stop)  # no hold
        self.assertTrue(drive.lat_active)  # steering on through the soft disable, as before
        drive.run(cs)
        self.assertEqual(drive.sm.state, State.disabled)


class TestHoldEnds(unittest.TestCase):
  """What ends the hold at rest with the door open: Cancel (RES is the same button on these Fords and BluePilot reads
  it as Cancel while cruise is on, carstate_ext.py COMBO_BUTTONS), the accelerator, the PCM ending cruise, moving."""
  def _holding(self):
    drive = _Drive(_cp())
    drive.run(_cs(door=True), seconds=1)
    self.assertTrue(drive.should_stop)
    return drive

  def test_cancel(self):
    """Cancel disengages on that frame (USER_DISABLE), then openpilot presses Cancel and stops holding, as stock."""
    drive = self._holding()
    drive.step(_cs(door=True, buttons=[ButtonType.cancel]))
    self.assertEqual(drive.sm.state, State.disabled)
    self.assertFalse(drive.controlsd_hold.held)
    drive.step(_cs(door=True))
    self.assertTrue(drive.events.has(EventName.doorOpen))  # disengaged: the door blocks engaging again, as before

  def test_accelerator(self):
    """The accelerator is the driver's override: the hold ends (openpilot's longitudinal is off while it is pressed);
    once the truck moves, the open door soft-disables as before."""
    drive = self._holding()
    drive.step(_cs(door=True, gas=True))
    self.assertEqual(drive.sm.state, State.overriding)  # the driver's override, still engaged
    self.assertFalse(drive.controlsd_hold.held)
    drive.run(_cs(moving=True, door=True, gas=True))
    self.assertEqual(drive.sm.state, State.disabled)  # moving with the door open: 3 s, then disengaged, as before

  def test_gas_tap_without_moving_holds_again(self):
    """A gas tap that doesn't move the truck, with the door still open: the hold ends while the pedal is down and
    comes back on the lift, so openpilot never follows the lead off by itself with the door open."""
    drive = self._holding()
    drive.step(_cs(door=True, gas=True))  # pedal down, still at rest
    self.assertFalse(drive.controlsd_hold.held)
    drive.step(_cs(door=True))  # lifted, still at rest, door still open
    self.assertTrue(drive.should_stop)
    self.assertFalse(drive.resume)

  def test_pcm_ends_cruise(self):
    drive = self._holding()
    drive.step(_cs(door=True, cruise=False))
    self.assertEqual(drive.sm.state, State.disabled)
    self.assertFalse(drive.controlsd_hold.held)

  def test_moving_ends_it(self):
    drive = self._holding()
    drive.step(_cs(moving=True))
    self.assertFalse(drive.controlsd_hold.held)


class TestFordStockLongitudinal(unittest.TestCase):
  def test_unchanged(self):
    """Under Ford's own longitudinal (where the hooks are not even built) the door still soft-disables at rest."""
    drive = _Drive(_cp(op_long=False))
    drive.run(_cs(door=True))
    self.assertEqual(drive.sm.state, State.disabled)
    self.assertFalse(drive.should_stop)


if __name__ == "__main__":
  unittest.main()
