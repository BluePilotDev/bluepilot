"""Behavioral tests for BPBlinkerPause realtime param throttling and DT_MDL timer stepping."""
from unittest import mock

from opendbc.car.structs import car
from openpilot.bluepilot.selfdrive.controls.bp_desire_helper import BPBlinkerPause
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase


class TestBPBlinkerPauseRealtime(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put_bool("BlinkerPauseLaneChange", True, block=True)
    self.params.put("BlinkerMinLateralControlSpeed", 20, block=True)
    self.params.put("BlinkerLateralReengageDelay", 1, block=True)
    self.params.put_bool("IsMetric", False, block=True)

  def test_throttles_param_reads_to_1hz_and_steps_timer_at_dt_mdl(self):
    pause = BPBlinkerPause()
    cs = car.CarState.new_message()
    cs.vEgo = 5.0
    cs.leftBlinker = True
    cs.rightBlinker = False

    with mock.patch.object(pause.blinker_pause_lateral, "get_params", wraps=pause.blinker_pause_lateral.get_params) as get_params_mock:
      # Frame 0: reads params and latches 1.0 s reengage delay while blinker is active below min speed
      self.assertTrue(pause.update(cs))
      self.assertEqual(get_params_mock.call_count, 1)

      # Blinker off: 19 frames (0.95 s at DT_MDL=0.05) stay paused with zero additional disk reads
      cs.leftBlinker = False
      for _ in range(19):
        self.assertTrue(pause.update(cs))
      self.assertEqual(get_params_mock.call_count, 1)

      # Frame 20 (1.00 s): refreshes params once and timer expires cleanly (not 5x slow)
      self.assertFalse(pause.update(cs))
      self.assertEqual(get_params_mock.call_count, 2)
