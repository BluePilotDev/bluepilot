"""
The comma 3X sidebar's Big Model shortcut (bluepilot/ui/widgets/sidebar.py): shown only with a big model in play, a
chestnut on the port or JetLink on, a host on its port or JetLink unable to run.
"""
import types
import unittest
from unittest import mock

from openpilot.bluepilot import jetlink_adapter
from openpilot.selfdrive.ui.ui_state import ChestnutState
from bluepilot.ui.widgets import sidebar


def jetlink(shown: bool = False, reason: str | None = None):
  return types.SimpleNamespace(shown=shown, reason=reason)


class TestBigModelShortcut(unittest.TestCase):
  def in_play(self, chestnut=ChestnutState.DISCONNECTED, status=None) -> bool:
    ui = types.SimpleNamespace(chestnut_state=chestnut)
    with mock.patch.object(sidebar, 'ui_state', ui), mock.patch.object(jetlink_adapter, 'status', return_value=status):
      return sidebar.SidebarBP._big_model_in_play()

  def test_hidden_with_nothing_in_play(self):
    self.assertFalse(self.in_play())
    self.assertFalse(self.in_play(status=jetlink()))

  def test_a_chestnut_shows_it(self):
    self.assertTrue(self.in_play(chestnut=ChestnutState.ACTIVE))

  def test_jetlink_on_or_a_host_shows_it(self):
    self.assertTrue(self.in_play(status=jetlink(shown=True)))

  def test_jetlink_unable_to_run_shows_it(self):
    self.assertTrue(self.in_play(status=jetlink(reason="needs a newer API")))

  def test_a_status_that_raises_hides_it(self):
    ui = types.SimpleNamespace(chestnut_state=ChestnutState.DISCONNECTED)
    with mock.patch.object(sidebar, 'ui_state', ui), mock.patch.object(jetlink_adapter, 'status', side_effect=OSError):
      self.assertFalse(sidebar.SidebarBP._big_model_in_play())


if __name__ == "__main__":
  unittest.main()
