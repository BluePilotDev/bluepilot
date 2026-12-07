"""BluePilot: the UI simulation's replay and stats helpers."""
import unittest

from openpilot.bluepilot.tools.ui_sim.replay import (LC_FINISH, LC_MOVE, LC_WAIT, LCD, LCS, fake_lane_change,
                                                     wanted)
from openpilot.bluepilot.tools.ui_sim.ui_stats import summary


class TestWanted(unittest.TestCase):
  def test_sends_what_the_onroad_ui_reads(self):
    for name in ('modelV2', 'carState', 'deviceState', 'pandaStates', 'selfdriveState', 'radarState'):
      self.assertTrue(wanted(name), name)

  def test_never_sends_what_the_ui_publishes(self):
    # a second publisher of these crashes the UI
    for name in ('uiDebug', 'userBookmark', 'bookmarkButton'):
      self.assertFalse(wanted(name), name)

  def test_skips_heavy_and_unknown_services(self):
    for name in ('can', 'sendcan', 'roadEncodeIdx', 'not_a_service'):
      self.assertFalse(wanted(name), name)


class TestFakeLaneChange(unittest.TestCase):
  PERIOD = 15.0

  def test_off_until_the_end_of_the_period(self):
    self.assertEqual(fake_lane_change(0.0, self.PERIOD), (LCS.off, LCD.none))

  def test_waits_moves_then_finishes(self):
    start = self.PERIOD - (LC_WAIT + LC_MOVE + LC_FINISH)
    self.assertEqual(fake_lane_change(start + 0.1, self.PERIOD)[0], LCS.preLaneChange)
    self.assertEqual(fake_lane_change(start + LC_WAIT + 0.1, self.PERIOD)[0], LCS.laneChangeStarting)
    self.assertEqual(fake_lane_change(self.PERIOD - 0.1, self.PERIOD)[0], LCS.laneChangeFinishing)

  def test_alternates_left_then_right(self):
    t = self.PERIOD - 0.1
    self.assertEqual(fake_lane_change(t, self.PERIOD)[1], LCD.left)
    self.assertEqual(fake_lane_change(t + self.PERIOD, self.PERIOD)[1], LCD.right)


class TestSummary(unittest.TestCase):
  def test_fps_from_the_frame_count(self):
    self.assertTrue(summary([40.0] * 600, [50.0] * 600, 30.0).startswith('20.0 fps'))

  def test_no_frames_says_so(self):
    self.assertIn('is the UI running', summary([], [], 10.0))


if __name__ == '__main__':
  unittest.main()
