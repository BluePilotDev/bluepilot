"""
The UI's half of the Companion screen mirror (lib/screen_mirror.py): frames are copied only while a phone asks, a
failed copy never reaches the render loop, and the phone's "comma screen off" darkens the screen while driving except
under an alert. The shared-memory format is tested in bluepilot/system/bluetooth/tests/test_screen.py.
"""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.ui.bp.lib import screen_mirror as mirror_module
from openpilot.selfdrive.ui.bp.lib.screen_mirror import ScreenMirror
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.display import OnroadBrightness
from openpilot.selfdrive.ui.sunnypilot.ui_state import DeviceSP

AlertSize = log.SelfdriveState.AlertSize


class Requested:
  def __init__(self):
    self.active = False
    self.dark = False

  def poll(self, now):
    return self.active


def mirror():
  requested, writer = Requested(), Mock(open=False)
  screen = np.zeros((240, 536, 4), np.uint8)
  return ScreenMirror(requested, writer, lambda: screen), requested, writer


class TestScreenMirror(unittest.TestCase):
  def test_copies_only_while_asked_and_at_most_every_frame_interval(self):
    subject, requested, writer = mirror()
    subject.tick()
    writer.write.assert_not_called()
    requested.active = True
    with patch.object(mirror_module.time, "monotonic", side_effect=[10.0, 10.05, 10.25]):
      subject.tick()
      subject.tick()
      subject.tick()
    self.assertEqual(writer.write.call_count, 2)
    requested.active = False
    writer.open = True
    subject.tick()
    writer.close.assert_called_once_with(remove=True)

  def test_a_failed_copy_stays_off_until_the_phone_asks_again(self):
    subject, requested, writer = mirror()
    requested.active = requested.dark = True
    writer.write.side_effect = OSError("no shared memory")
    subject.tick()
    self.assertFalse(subject.blanks())
    subject.tick()
    self.assertEqual(writer.write.call_count, 1)
    requested.active = False
    subject.tick()
    requested.active = True
    writer.write.side_effect = None
    subject.tick()
    self.assertEqual(writer.write.call_count, 2)
    self.assertTrue(subject.blanks())


class TestScreenOffWhileMirroring(unittest.TestCase):
  def brightness(self, blanks, alert=AlertSize.none, started=True):
    state = SimpleNamespace(started=started, onroad_brightness=OnroadBrightness.AUTO, onroad_brightness_timer=0,
                            sm={'selfdriveState': log.SelfdriveState.new_message(alertSize=alert)})
    with patch.object(mirror_module.screen_mirror, "blanks", return_value=blanks):
      return DeviceSP.set_onroad_brightness(state, True, 60.0, 30.0, 30.0)

  def test_dark_only_while_driving_and_never_over_an_alert(self):
    self.assertEqual(self.brightness(False), 60.0)
    self.assertEqual(self.brightness(True), 0.0)
    self.assertEqual(self.brightness(True, AlertSize.small), 60.0)
    self.assertEqual(self.brightness(True, started=False), 60.0)


if __name__ == "__main__":
  unittest.main()
