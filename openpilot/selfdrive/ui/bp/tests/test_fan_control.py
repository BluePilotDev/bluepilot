"""The fan slider opened from the fan icon: the comma 3X's sidebar fan (bp/widgets/fan_control_tici.py) and the comma
four's home row fan (bp/mici/widgets/fan_control_mici.py, bp/mici/layouts/home.py). The drawn screens are in
ui_frames_fan.py."""
import types
from typing import Any
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.application import MouseEvent, MousePos

import raylib_nb as rl


def event(x: float, pressed=False, released=False, y: float = 50.0) -> MouseEvent:
  return MouseEvent(MousePos(x, y), 0, pressed, released, not released, 0.0)


def slider(on_change, x=100.0, width=500.0, knob_r=50.0):
  from openpilot.selfdrive.ui.bp.widgets.fan_slider import FanSlider
  s = FanSlider(20, knob_r, on_change)
  s._rect = rl.Rectangle(x, 0, width, 100)
  return s


class TestFanSlider(OpenpilotTestCase):
  def test_the_knob_spans_auto_to_full_inside_the_rect(self):
    s = slider(mock.Mock())
    self.assertEqual(s.value_at(150.0), 0)  # the knob's center at the left end: x + radius
    self.assertEqual(s.value_at(550.0), 100)
    self.assertEqual(s.value_at(350.0), 50)
    self.assertEqual(s.value_at(0.0), 0)
    self.assertEqual(s.value_at(9999.0), 100)

  def test_a_drag_saves_once_where_the_finger_lifts_even_outside(self):
    saved = mock.Mock()
    s = slider(saved)
    s._handle_mouse_event(event(150.0, pressed=True))
    s._handle_mouse_event(event(300.0))
    self.assertEqual(s.value, 40)
    saved.assert_not_called()
    s._handle_mouse_event(event(800.0, released=True, y=400.0))  # past the end and below the slider
    saved.assert_called_once_with(100)
    self.assertFalse(s.dragging)

  def test_a_release_with_no_press_on_it_changes_nothing(self):
    saved = mock.Mock()
    s = slider(saved)
    s.set_value(30)
    s._handle_mouse_event(event(500.0))
    s._handle_mouse_event(event(500.0, released=True))
    saved.assert_not_called()
    self.assertEqual(s.value, 30)

  def test_the_saved_value_does_not_jump_the_knob_mid_drag(self):
    s = slider(mock.Mock())
    s._handle_mouse_event(event(350.0, pressed=True))
    s.set_value(0)
    self.assertEqual(s.value, 50)

  def test_value_words(self):
    from openpilot.selfdrive.ui.bp.widgets.fan_slider import value_text
    self.assertEqual(value_text(0), "Auto")
    self.assertEqual(value_text(60), "At least 60%")


class TestTiciDialog(OpenpilotTestCase):
  def dialog(self):
    from openpilot.selfdrive.ui.bp.widgets import fan_control_tici as tici
    view: Any = tici.FanControlDialogTici.__new__(tici.FanControlDialogTici)  # no window: no fonts for its button
    view._press_outside = False
    view._card = lambda: rl.Rectangle(460, 130, 1240, 820)
    return tici, view

  def test_a_tap_outside_the_card_closes_it_and_a_drag_out_of_it_does_not(self):
    tici, view = self.dialog()
    with mock.patch.object(tici.FanControlDialogTici, "_close") as close:
      view._handle_mouse_press(MousePos(100, 100))
      view._handle_mouse_release(MousePos(120, 110))
      close.assert_called_once()
      close.reset_mock()
      view._handle_mouse_press(MousePos(900, 500))  # on the slider, released past the card's edge
      view._handle_mouse_release(MousePos(1900, 500))
      close.assert_not_called()

  def test_the_sidebar_fan_opens_it(self):
    from bluepilot.ui.widgets.sidebar import SidebarBP
    with mock.patch("openpilot.selfdrive.ui.bp.widgets.fan_control_tici.open_fan_control") as opened:
      SidebarBP._handle_fan_click()
    opened.assert_called_once_with()


class TestMiciFan(OpenpilotTestCase):
  def home_view(self) -> Any:
    from openpilot.selfdrive.ui.bp.mici.layouts import home
    view: Any = home.BpMiciHomeLayout.__new__(home.BpMiciHomeLayout)  # no window: textures aren't loaded
    view._fan_icon = types.SimpleNamespace(rect=rl.Rectangle(484, 194, 44, 44))
    view._shortcut_icons = {}
    view._shortcut_actions = {}
    view._update_chip = types.SimpleNamespace(rect=rl.Rectangle(0, 0, 0, 0))  # not drawn yet: takes no tap
    view._swiped_up = False
    return home, view

  def test_a_tap_on_the_fan_opens_the_slider_before_the_alerts_zone_takes_it(self):
    home, view = self.home_view()
    with (mock.patch("openpilot.selfdrive.ui.bp.mici.widgets.fan_control_mici.open_fan_control") as opened,
          mock.patch.object(home.MiciHomeLayoutSP, "_handle_mouse_release") as upstream):
      home.BpMiciHomeLayout._handle_mouse_release(view, MousePos(530, 236))  # inside the pad, at the screen's corner
      opened.assert_called_once_with()
      upstream.assert_not_called()
      home.BpMiciHomeLayout._handle_mouse_release(view, MousePos(400, 216))  # the alerts pill, left of the fan
      opened.assert_called_once_with()
      upstream.assert_called_once()

  def test_the_alerts_pill_sits_left_of_the_fan(self):
    from openpilot.selfdrive.ui.bp.mici.layouts import home
    pill: Any = home.AlertsPillBP.__new__(home.AlertsPillBP)
    pill._rect = rl.Rectangle(0, 0, 104, 52)
    pill._update_layout_rects = lambda: None
    pill.set_position(424, 188)  # where upstream puts it: the row's right end
    self.assertEqual(pill.rect.x, 424 - home.FAN_SIZE - home.FAN_GAP)
    self.assertLessEqual(pill.rect.x + pill.rect.width, 536 - 8 - home.FAN_SIZE)

  def test_a_drag_on_the_slider_never_swipes_the_page_away(self):
    from openpilot.selfdrive.ui.bp.mici.widgets.fan_control_mici import FanControlMici
    page: Any = FanControlMici.__new__(FanControlMici)
    page._slider = types.SimpleNamespace(dragging=True)
    self.assertFalse(page._back_enabled())
    page._slider.dragging = False
    self.assertTrue(page._back_enabled())
