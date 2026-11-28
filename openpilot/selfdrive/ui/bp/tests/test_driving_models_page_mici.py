"""BluePilot's comma four Driving Models page (selfdrive/ui/bp/mici/layouts/driving_models_page.py): a tap opens the
Models panel once, and the page is in the swipe order only offroad with a big model in play."""
import types
import unittest
from unittest import mock

import pyray as rl

from openpilot.bluepilot import jetlink_adapter
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.application import gui_app, MouseEvent, MousePos


def tap(widget, x: float, y: float) -> None:
  """One press and release at (x, y), through the widget's own event handling."""
  pos = MousePos(x, y)
  events = [MouseEvent(pos, 0, True, False, True, 0.0), MouseEvent(pos, 0, False, True, False, 0.1)]
  with mock.patch.object(type(gui_app), "mouse_events", new_callable=mock.PropertyMock, return_value=events):
    widget._process_mouse_events()


def jetlink(**fields):
  """A JetLink status() with the link on and a host there."""
  base = {'phase': 'prepared', 'progress': None, 'mode': 'usb', 'port_state': 'connected', 'transport': 'USB',
          'reason': None, 'enabled': True, 'active_model': 'Big', 'model': 'Big', 'holds_port': True, 'shown': True,
          'default_model': None}
  return types.SimpleNamespace(**{**base, **fields})


class TestDrivingModelsPageMici(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    from openpilot.selfdrive.ui.ui_state import ui_state  # inside the test's params prefix: building it writes params
    self.now = [0.0]
    self.status = mock.Mock(return_value=None)
    for patcher in (mock.patch.object(jetlink_adapter, 'status', self.status),
                    mock.patch.object(jetlink_adapter, 'usb_speed', return_value=None),
                    mock.patch.object(ui_state, 'started', False),
                    mock.patch.object(ui_state, 'chestnut_state', types.SimpleNamespace(value='disconnected'))):
      patcher.start()
      self.addCleanup(patcher.stop)
    self.ui_state = ui_state

  def page(self):
    from openpilot.selfdrive.ui.bp.lib.driving_models_reader import ViewReader
    from openpilot.selfdrive.ui.bp.mici.layouts.driving_models_page import DrivingModelsPageMici
    page = DrivingModelsPageMici(ViewReader(params=mock.Mock(), clock=lambda: self.now[0]))
    page.set_rect(rl.Rectangle(0, 0, 536, 240))
    return page

  def test_hidden_with_the_link_off_and_no_chestnut(self):
    self.assertFalse(self.page().is_visible)

  def test_shown_with_jetlink(self):
    self.status.return_value = jetlink()
    self.assertTrue(self.page().is_visible)

  def test_shown_with_a_chestnut(self):
    with mock.patch.object(self.ui_state, 'chestnut_state', types.SimpleNamespace(value='ready')):
      self.assertTrue(self.page().is_visible)

  def test_hidden_onroad(self):
    self.status.return_value = jetlink(phase='active')
    self.ui_state.started = True
    self.assertFalse(self.page().is_visible)

  def test_a_hidden_page_sees_a_big_model_arrive(self):
    page = self.page()
    self.assertFalse(page.is_visible)
    self.status.return_value = jetlink()
    self.now[0] = 1.0
    self.assertTrue(page.is_visible)

  def test_asked_every_frame_reads_jetlink_at_its_rate(self):
    page = self.page()
    for _ in range(10):
      page.is_visible  # noqa: B018  # the scroller asks several times a frame
    self.assertEqual(self.status.call_count, 1)

  def test_one_tap_one_callback(self):
    page = self.page()
    opened = mock.Mock()
    page.set_click_callback(opened)
    tap(page, 100, 100)
    self.assertEqual(opened.call_count, 1)


if __name__ == "__main__":
  unittest.main()
