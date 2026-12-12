import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from openpilot.bluepilot.system import github_key as gk
from openpilot.selfdrive.ui.bp.mici.layouts.settings import utilities_mici as um


class Slider:
  """BigConfirmationDialog's arguments, without its textures."""
  def __init__(self, title, icon, confirm_callback, **kwargs):
    self.title, self.confirm = title, confirm_callback


class TestKeyStatus(unittest.TestCase):
  def test_one_short_line_per_state(self):
    cases = {
      gk.KeyState(backed_up=True): "missing: restore it",
      gk.KeyState(on_device=True, backed_up=True, backup_current=True): "lost at reboot",
      gk.KeyState(on_device=True, kept=True): "not backed up",
      gk.KeyState(on_device=True, kept=True, backed_up=True): "backup is old",
      gk.KeyState(): "none",
      gk.KeyState(on_device=True, kept=True, backed_up=True, backup_current=True, backup_date="2026-11-22 01:34:10"):
        "backed up Nov 22",
    }
    for state, want in cases.items():
      with self.subTest(state=state):
        self.assertEqual(um.key_status(state), want)
        self.assertLessEqual(len(want), 19)  # one line on the comma four's card

  def test_every_result_fits_one_line(self):
    for words in (*um.RESULTS.values(), *um.RUNNING.values()):
      self.assertLessEqual(len(words), 19, words)


class GuardTest(unittest.TestCase):
  def setUp(self):
    self.pushed = []
    for p in (patch.object(um.gui_app, "push_widget", side_effect=self.pushed.append),
              patch.object(um.gui_app, "texture"), patch.object(um, "BigConfirmationDialog", Slider),
              patch.object(um, "BigDialog", lambda title, text: SimpleNamespace(title=title, text=text))):
      p.start()
      self.addCleanup(p.stop)


class TestInstallGuard(GuardTest):
  def test_no_backup_due_goes_ahead(self):
    reboot = MagicMock()
    with patch.object(um.kj, "backup_due", return_value=""):
      self.assertFalse(um.install_guard(reboot))
    self.assertEqual(self.pushed, [])
    reboot.assert_not_called()

  def test_backup_due_asks_then_backs_up_and_reboots(self):
    reboot = MagicMock()
    with patch.object(um.kj, "backup_due", return_value="20.7"):
      self.assertTrue(um.install_guard(reboot))
    slider = self.pushed.pop()
    self.assertTrue("20.7" in slider.title, slider.title)
    with patch.object(um.kj, "backup_then_reboot", return_value="") as backup:
      slider.confirm()
    backup.assert_called_once_with(reboot)
    self.assertEqual(self.pushed, [])

  def test_a_failed_backup_says_so(self):
    with patch.object(um.kj, "backup_due", return_value="20.7"):
      um.install_guard(MagicMock())
    with patch.object(um.kj, "backup_then_reboot", return_value="denied"):
      self.pushed.pop().confirm()
    self.assertTrue("denied" in self.pushed[-1].text, self.pushed[-1].text)


class TestUpdateAlert(GuardTest):
  def alerts(self):
    update, other = MagicMock(), MagicMock()
    update.alert_data.key, other.alert_data.key = um.UPDATE_ALERT, "Offroad_Pairing"
    um.guard_update_alert(SimpleNamespace(alert_items=[update, other]))
    other.set_click_callback.assert_not_called()
    return update.set_click_callback.call_args.args[0]

  def test_reboots_as_upstream_with_no_backup_due(self):
    tap = self.alerts()
    with patch.object(um.kj, "backup_due", return_value=""), patch.object(um.HARDWARE, "reboot") as reboot:
      tap()
    reboot.assert_called_once_with()

  def test_asks_first_with_a_backup_due(self):
    tap = self.alerts()
    with patch.object(um.kj, "backup_due", return_value="20.7"), patch.object(um.HARDWARE, "reboot") as reboot:
      tap()
    reboot.assert_not_called()
    self.assertIsInstance(self.pushed[-1], Slider)


if __name__ == "__main__":
  unittest.main()
