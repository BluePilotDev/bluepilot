import time

import openpilot.cereal.messaging as messaging
from openpilot.common.test import OpenpilotTestCase

from bluepilot.selfdrive.selfdrived.steer_limit_bp import SERVICE, SteerLimitBP


def _status(alert: bool):
  msg = messaging.new_message(SERVICE)
  msg.controllerStateBP.lateral.pscmLimitAlert = alert
  return messaging.log_from_bytes(msg.to_bytes())


class _SM(messaging.SubMaster):
  """The service's SubMaster with nothing new on its socket: each status is handed in as received at a given time, and
  each read runs SubMaster's own bookkeeping (alive) at the time of the read."""
  def update(self, timeout: int = 100) -> None:
    self.update_msgs(time.monotonic(), [])


def _limit(alert: bool | None, age: float = 0.):
  """The helper with the library's last status (None: none received), received age seconds ago."""
  sm = _SM([SERVICE])
  if alert is not None:
    sm.update_msgs(time.monotonic() - age, [_status(alert)])
  return SteerLimitBP(sm)


class TestSteerLimitBP(OpenpilotTestCase):
  def test_the_modules_word_raises_it_in_a_turn(self):
    self.assertTrue(_limit(True).saturated(turning=True))

  def test_not_on_a_straight(self):
    """selfdrived's `turning`: the planner asks for over 1.0 m/s^2. On drive 2 the truck's status read 2 for 0.6 s at
    30-36 m/s with 0.2 m/s^2 asked: no alert there."""
    self.assertFalse(_limit(True).saturated(turning=False))

  def test_not_while_the_module_is_below_its_limit(self):
    self.assertFalse(_limit(False).saturated(turning=True))

  def test_a_car_that_publishes_no_status(self):
    """Every car but a BluePilot-steered Ford: controllerStateBP is never seen, and openpilot's own check is the only one."""
    self.assertFalse(_limit(None).saturated(turning=True))

  def test_not_on_a_stale_status(self):
    """The car process stopped publishing: a status older than ten of its frames counts for nothing."""
    self.assertFalse(_limit(True, age=0.5).saturated(turning=True))
