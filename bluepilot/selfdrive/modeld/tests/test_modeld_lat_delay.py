"""Behavioral tests for stock modeld's throttled lateral delay selection."""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from openpilot.bluepilot.selfdrive.modeld.lat_delay import update_modeld_lat_delay
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay


class TestModeldLatDelay(unittest.TestCase):
  def test_uses_selected_delay_for_live_learning_on_and_off(self):
    for live_learning, expected in ((False, 0.24), (True, 0.36)):
      with self.subTest(live_learning=live_learning):
        params = Mock()
        params.get_bool.return_value = live_learning
        params.get.return_value = "0.21"
        model = SimpleNamespace(lat_delay=0.0)
        lat_delay = update_modeld_lat_delay(model, params, 0.33, run_count=0, lat_smooth_seconds=0.03)
        self.assertAlmostEqual(lat_delay, expected)

  def test_throttles_param_reads_to_60_frames(self):
    params = Mock()
    params.get_bool.return_value = False
    params.get.return_value = "0.21"
    spy = Mock(side_effect=get_lat_delay)
    model = SimpleNamespace(lat_delay=0.0)

    lat_delay = 0.0
    for frame in range(120):
      lat_delay = update_modeld_lat_delay(model, params, 0.33, run_count=frame, lat_smooth_seconds=0.03,
                                          get_lat_delay_fn=spy)

    # Only frames 0 and 60 touch Params via get_lat_delay() (2 reads over 120 frames = 1/3 Hz at 20 Hz)
    self.assertEqual(spy.call_count, 2)
    self.assertAlmostEqual(lat_delay, 0.24)


if __name__ == "__main__":
  unittest.main()
