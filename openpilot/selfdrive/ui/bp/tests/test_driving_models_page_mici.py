"""BluePilot's comma four Driving Models page (selfdrive/ui/bp/mici/layouts/driving_models_page.py): a tap opens the
Models panel once."""
import unittest
from unittest import mock

import pyray as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.application import gui_app, MouseEvent, MousePos


def tap(widget, x: float, y: float) -> None:
  """One press and release at (x, y), through the widget's own event handling."""
  pos = MousePos(x, y)
  events = [MouseEvent(pos, 0, True, False, True, 0.0), MouseEvent(pos, 0, False, True, False, 0.1)]
  with mock.patch.object(type(gui_app), "mouse_events", new_callable=mock.PropertyMock, return_value=events):
    widget._process_mouse_events()


class TestDrivingModelsPageMici(OpenpilotTestCase):
  def page(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.driving_models_page import DrivingModelsPageMici
    page = DrivingModelsPageMici()
    page.set_rect(rl.Rectangle(0, 0, 536, 240))
    return page

  def test_one_tap_one_callback(self):
    page = self.page()
    opened = mock.Mock()
    page.set_click_callback(opened)
    tap(page, 100, 100)
    self.assertEqual(opened.call_count, 1)


if __name__ == "__main__":
  unittest.main()
