"""
BP view's settings for the comma's own screen (lib/bpview_screen.py): which alerts it still draws, and when the screen
goes dark. Each holds only while BP view streams; driver monitoring's alerts and the UI's own always show.
"""
from itertools import pairwise
from types import SimpleNamespace
from typing import cast
import unittest
from unittest.mock import Mock, patch

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.ui.bp.lib import bpview_screen as module
from openpilot.selfdrive.ui.bp.lib.bpview_screen import BpViewScreen, replaces_screen, shows_alert
from openpilot.selfdrive.ui.onroad.alert_renderer import ALERT_CRITICAL_REBOOT, ALERT_STARTUP_PENDING, Alert
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.display import OnroadBrightness
from openpilot.selfdrive.ui.sunnypilot.ui_state import DeviceSP

AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus


def alert(status=AlertStatus.normal, alert_type="preLaneChangeLeft/warning", size=AlertSize.small):
  return Alert(text1="Steer Left", size=size, status=status, alert_type=alert_type)


class FakeParams:
  def __init__(self, **values):
    self.values = values
    self.reads = 0

  def get_bool(self, key):
    self.reads += 1
    return self.values.get(key, False)


class TestShowsAlert(unittest.TestCase):
  def test_every_alert_shows_unless_warnings_only(self):
    self.assertFalse(shows_alert(None, False))
    self.assertTrue(shows_alert(alert(), False))

  def test_warnings_only_leaves_out_info_alerts(self):
    self.assertFalse(shows_alert(alert(), True))
    self.assertFalse(shows_alert(alert(alert_type="reverseGear/permanent", size=AlertSize.full), True))
    self.assertTrue(shows_alert(alert(AlertStatus.userPrompt), True))
    self.assertTrue(shows_alert(alert(AlertStatus.critical), True))

  def test_driver_monitoring_and_the_uis_own_alerts_always_show(self):
    for alert_type in ("driverUnresponsive1/permanent", "driverDistracted1/permanent", "tooDistracted/noEntry"):
      with self.subTest(alert_type=alert_type):
        self.assertTrue(shows_alert(alert(alert_type=alert_type), True))
    self.assertTrue(shows_alert(ALERT_CRITICAL_REBOOT, True))  # normal status, never on the phone
    self.assertTrue(shows_alert(ALERT_STARTUP_PENDING, True))


class TestReplacesScreen(unittest.TestCase):
  def test_bp_view_takes_the_screen_only_while_presenting_and_not_kept(self):
    self.assertTrue(replaces_screen(True, False))
    self.assertFalse(replaces_screen(True, True))  # BPViewKeepScreen: the phone is a second screen
    self.assertFalse(replaces_screen(False, False))
    self.assertFalse(replaces_screen(False, True))


class TestDark(unittest.TestCase):
  def screen(self, streaming=True, **values):
    clock = Mock(return_value=100.)
    stream = Mock(return_value=streaming)
    return BpViewScreen(cast(Params, FakeParams(**values)), streaming=stream, clock=clock), stream, clock

  def test_holds_only_while_streaming_with_the_setting_on(self):
    screen, _, _ = self.screen(streaming=False, BPViewScreenOff=True)
    self.assertIsNone(screen.dark(lambda: None))
    screen, _, _ = self.screen(streaming=True)
    self.assertIsNone(screen.dark(lambda: None))
    screen, _, _ = self.screen(streaming=True, BPViewScreenOff=True)
    self.assertTrue(screen.dark(lambda: None))

  def test_keep_screen_overrides_screen_off(self):
    screen, _, _ = self.screen(streaming=True, BPViewScreenOff=True, BPViewKeepScreen=True)
    self.assertIsNone(screen.dark(lambda: None))

  def test_an_alert_the_screen_shows_lights_it(self):
    screen, _, _ = self.screen(BPViewScreenOff=True)
    self.assertFalse(screen.dark(lambda: alert()))
    screen, _, _ = self.screen(BPViewScreenOff=True, BPViewWarningsOnly=True)
    self.assertTrue(screen.dark(lambda: alert()))
    self.assertFalse(screen.dark(lambda: alert(AlertStatus.userPrompt)))
    self.assertFalse(screen.dark(lambda: alert(alert_type="driverUnresponsive1/permanent")))
    self.assertFalse(screen.dark(lambda: ALERT_CRITICAL_REBOOT))


  def test_reads_the_stream_and_settings_on_a_timer(self):
    screen, stream, clock = self.screen(BPViewScreenOff=True)
    for _ in range(30):
      screen.dark(lambda: None)
    self.assertEqual(stream.call_count, 1)
    self.assertEqual(cast(FakeParams, screen._params).reads, 3)
    clock.return_value = 100. + module.STREAM_CHECK_SECONDS
    stream.return_value = False
    self.assertIsNone(screen.dark(lambda: None))  # the stream stopped: the screen comes back
    self.assertEqual(stream.call_count, 2)


class TestScreenOffBrightness(unittest.TestCase):
  def brightness(self, dark, alert_size=AlertSize.none):
    state = SimpleNamespace(started=True, onroad_brightness=OnroadBrightness.AUTO, onroad_brightness_timer=0,
                            sm={'selfdriveState': log.SelfdriveState.new_message(alertSize=alert_size)})
    with patch.object(module.bpview_screen, "dark", return_value=dark):
      return DeviceSP.set_onroad_brightness(state, True, 60.0, 30.0, 30.0)

  def test_dark_lit_under_a_shown_alert_or_unchanged(self):
    self.assertEqual(self.brightness(True), 0.0)
    self.assertEqual(self.brightness(True, AlertSize.small), 0.0)  # an info alert the screen leaves out
    self.assertEqual(self.brightness(False), 60.0)
    self.assertEqual(self.brightness(False, AlertSize.small), 60.0)
    self.assertEqual(self.brightness(None), 60.0)


if __name__ == "__main__":
  unittest.main()


class TestMessageDrift(unittest.TestCase):
  def test_it_starts_in_the_middle_and_moves_one_step_a_minute(self):
    self.assertEqual(module.message_drift(0), (0, 0))
    self.assertEqual(module.message_drift(module.DRIFT_SECONDS - .1), (0, 0))
    places = [module.message_drift(minute * module.DRIFT_SECONDS) for minute in range(120)]
    for before, after in pairwise(places):
      moved = (abs(after[0] - before[0]), abs(after[1] - before[1]))
      self.assertTrue(moved in ((module.DRIFT_STEP, 0), (0, module.DRIFT_STEP)), moved)

  def test_it_covers_the_grid_and_never_leaves_it(self):
    for step in (module.DRIFT_STEP, module.DRIFT_STEP_FOUR):
      reach = module.DRIFT_RANGE * step
      places = {module.message_drift(minute * module.DRIFT_SECONDS, step) for minute in range(200)}
      self.assertEqual(len(places), (2 * module.DRIFT_RANGE + 1) ** 2)
      self.assertTrue(all(abs(x) <= reach and abs(y) <= reach for x, y in places))
