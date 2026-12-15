import unittest

import openpilot.cereal.messaging as messaging
from opendbc.car.ford.values import CAR
from opendbc.car.structs import car
from openpilot.bluepilot.selfdrive.controls.stop_hold_bp import StopHoldBP
from openpilot.bluepilot.selfdrive.selfdrived.events_bp import EventsBP
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import SOFT_DISABLE_TIME, StateMachine

State = log.SelfdriveState.OpenpilotState
Alert = custom.OnroadEventBP.EventName


def _cs(moving=False, door=False, belt=False, gas=False, cruise=True, cancel=False):
  cs = car.CarState.new_message(vEgo=10. if moving else 0., standstill=not moving, doorOpen=door,
                                seatbeltUnlatched=belt, gasPressed=gas, gearShifter="drive", canValid=True)
  cs.cruiseState.available = True
  cs.cruiseState.enabled = cruise
  cs.cruiseState.standstill = not moving
  if cancel:
    cs.buttonEvents = [car.CarState.ButtonEvent(type="cancel", pressed=True)]
  return cs


class Drive:
  """Run the two process hooks with cruise engaged and a lead that has pulled away."""
  def __init__(self, op_long=True):
    cp = car.CarParams.new_message(brand="ford", carFingerprint=CAR.FORD_F_150_MK14, openpilotLongitudinalControl=op_long, pcmCruise=True)
    self.car_events = CarEvents(cp)
    self.selfdrived = StopHoldBP(cp)
    self.controlsd = StopHoldBP(cp)
    self.sm = StateMachine()
    self.sm.state = State.enabled
    self.prev = _cs()
    msg = messaging.new_message("longitudinalPlan")
    msg.longitudinalPlan.aTarget = 0.5
    self.plan = messaging.log_from_bytes(msg.to_bytes()).longitudinalPlan

  def step(self, cs):
    self.events, self.alerts = Events(), EventsBP()
    cc = car.CarControl.new_message()
    self.events.add_from_msg(self.car_events.update(cs, self.prev, cc).to_msg())
    self.selfdrived.keep_engaged(self.sm.state != State.disabled, cs, self.events, self.alerts)
    cc.enabled, _ = self.sm.update(self.events)
    cc.latActive = cc.enabled
    self.stop = self.controlsd.update(cc, cs, self.plan).shouldStop
    self.resume = cc.enabled and cs.cruiseState.standstill and not self.plan.shouldStop and not self.controlsd.block_resume
    self.steer = cc.latActive
    self.prev = cs

  def past_soft_disable(self, cs):
    for _ in range(int(SOFT_DISABLE_TIME / DT_CTRL) + 2):
      self.step(cs)


class TestStopHold(unittest.TestCase):
  def test_hold_outlasts_warning(self):
    for door, belt in ((True, False), (False, True), (True, True)):
      with self.subTest(door=door, belt=belt):
        drive = Drive()
        drive.past_soft_disable(_cs(door=door, belt=belt))
        self.assertEqual(drive.sm.state, State.enabled)
        self.assertFalse(drive.events.contains(ET.SOFT_DISABLE))
        self.assertEqual(drive.alerts.has(Alert.stopHoldDoorOpen), door)
        self.assertEqual(drive.alerts.has(Alert.stopHoldSeatbeltUnlatched), belt)
        self.assertEqual((drive.stop, drive.resume, drive.steer), (True, False, False))
        drive.step(_cs())
        self.assertEqual((drive.stop, drive.resume, drive.steer), (True, False, True))
        self.assertFalse(drive.plan.shouldStop)
        drive.step(_cs(gas=True))
        drive.step(_cs())
        self.assertEqual((drive.stop, drive.resume), (False, True))

  def test_pedal_override_does_not_send_resume_during_warning(self):
    drive = Drive()
    drive.step(_cs(door=True))
    drive.step(_cs(door=True, gas=True))
    self.assertEqual(drive.sm.state, State.overriding)
    self.assertFalse(drive.stop)
    self.assertFalse(drive.resume)
    drive.step(_cs(door=True))
    self.assertTrue(drive.stop)
    self.assertFalse(drive.resume)

  def test_release(self):
    for cs, state in ((_cs(cancel=True, door=True), State.disabled), (_cs(cruise=False, door=True), State.disabled),
                      (_cs(moving=True), State.enabled)):
      drive = Drive()
      drive.step(_cs(door=True))
      drive.step(cs)
      self.assertEqual(drive.sm.state, state)
      self.assertFalse(drive.stop)

  def test_soft_disable_when_moving_or_on_stock_cruise(self):
    for moving, op_long in ((True, True), (False, False)):
      drive = Drive(op_long)
      cs = _cs(moving=moving, belt=True)
      drive.step(cs)
      self.assertEqual(drive.sm.state, State.softDisabling)
      drive.past_soft_disable(cs)
      self.assertEqual(drive.sm.state, State.disabled)
      self.assertFalse(drive.stop)

  def test_stopping_during_soft_disable(self):
    drive = Drive()
    drive.step(_cs(moving=True, door=True))
    self.assertEqual(drive.sm.state, State.softDisabling)
    drive.past_soft_disable(_cs(door=True))
    self.assertEqual(drive.sm.state, State.enabled)
    self.assertTrue(drive.stop)


if __name__ == "__main__":
  unittest.main()
