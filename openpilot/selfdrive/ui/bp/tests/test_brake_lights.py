import unittest
from types import SimpleNamespace

from openpilot.selfdrive.ui.bp.lib.brake_lights import brake_lights_on


def _sm(lamps=True, available=True, alive=True, valid=True, recv_frame=10):
  status = SimpleNamespace(dataAvailable=available, brakeLightsOn=lamps)

  class SM(dict):
    def __init__(self):
      super().__init__(carStateBP=SimpleNamespace(brakeLightStatus=status))
      self.alive, self.valid, self.recv_frame = {"carStateBP": alive}, {"carStateBP": valid}, {"carStateBP": recv_frame}

  return SM()


class TestBrakeLights(unittest.TestCase):
  def test_on_only_while_the_lamps_are_lit(self):
    self.assertTrue(brake_lights_on(_sm(), 5))
    self.assertFalse(brake_lights_on(_sm(lamps=False), 5))
    self.assertFalse(brake_lights_on(_sm(available=False), 5))

  def test_off_without_current_data(self):
    for name, sm in (("stopped", _sm(alive=False)), ("invalid", _sm(valid=False)), ("last drive", _sm(recv_frame=4))):
      with self.subTest(name):
        self.assertFalse(brake_lights_on(sm, 5))
