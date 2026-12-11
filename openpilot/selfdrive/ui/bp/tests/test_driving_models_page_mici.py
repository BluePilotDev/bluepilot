"""BluePilot's comma four Driving Models page (selfdrive/ui/bp/mici/layouts/driving_models_page.py): a tap opens the
Models panel once, and the page is in the swipe order only offroad with a big model in play."""
import types
import unittest
from unittest import mock

import raylib_nb as rl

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
    self.link = mock.Mock(return_value=False)  # the JetLink setting
    for patcher in (mock.patch.object(jetlink_adapter, 'status', self.status),
                    mock.patch.object(jetlink_adapter, 'link_on', self.link),
                    mock.patch.object(ui_state.sm, 'frame', 0),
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

  def frame(self, seconds: float = 1 / 60):
    """The next UI frame, `seconds` later."""
    self.ui_state.sm.frame += 1
    self.now[0] += seconds

  def link_up(self, **fields):
    """The link on with a host there."""
    self.link.return_value = True
    self.status.return_value = jetlink(**fields)

  def test_hidden_with_the_link_off_and_no_chestnut(self):
    self.assertFalse(self.page().is_visible)

  def test_shown_with_jetlink(self):
    self.link_up()
    self.assertTrue(self.page().is_visible)

  def test_shown_with_a_chestnut(self):
    with mock.patch.object(self.ui_state, 'chestnut_state', types.SimpleNamespace(value='ready')):
      self.assertTrue(self.page().is_visible)

  def test_hidden_onroad(self):
    self.link_up(phase='active')
    self.ui_state.started = True
    self.assertFalse(self.page().is_visible)

  def test_a_hidden_page_sees_a_big_model_arrive(self):
    page = self.page()
    self.assertFalse(page.is_visible)
    self.link_up()
    self.frame(1.0)
    self.assertTrue(page.is_visible)

  def test_asked_every_frame_reads_jetlink_at_its_rate(self):
    self.link.return_value = True
    page = self.page()
    for _ in range(10):
      page.is_visible  # noqa: B018  # the scroller asks several times a frame
    self.assertEqual(self.status.call_count, 1)

  def hide(self, x: float, started: bool = False) -> mock.Mock:
    """The page shown at x in the main scroller's 536 px viewport, then its big model gone (or the car started):
    returns the hidden callback."""
    page = self.page()
    page.set_parent_rect(rl.Rectangle(0, 0, 536, 240))
    page.set_position(x, 0)
    hidden = mock.Mock()
    page.set_hidden_callback(hidden)
    self.link_up()
    self.assertTrue(page.is_visible)
    self.status.return_value = None
    self.ui_state.started = started
    self.frame(1.0)
    self.assertFalse(page.is_visible)
    return hidden

  def test_hidden_while_in_view_calls_back_once(self):
    hidden = self.hide(0)
    self.assertEqual(hidden.call_count, 1)

  def test_hidden_onroad_leaves_the_scroll_to_upstream(self):
    self.hide(0, started=True).assert_not_called()

  def test_hidden_while_another_page_is_in_view_does_nothing(self):
    self.hide(536).assert_not_called()

  def scroller(self):
    """The main layout's pages in the real scroller: home, this page, the parked camera preview, 536 px each."""
    from openpilot.system.ui.widgets import Widget
    from openpilot.system.ui.widgets.scroller import _Scroller
    from openpilot.selfdrive.ui.bp.mici.layouts.driving_models_page import keep_page_in_view

    class Page(Widget):
      def _render(self, rect):
        pass

    home, preview, page = Page(), Page(), self.page()
    for w in (home, preview):
      w.set_rect(rl.Rectangle(0, 0, 536, 240))
    scroller = _Scroller([home, page, preview], snap_items=True, spacing=0, pad=0, scroll_indicator=False,
                         edge_shadows=False)
    scroller.set_rect(rl.Rectangle(0, 0, 536, 240))
    page.set_hidden_callback(lambda: scroller.scroll_to(home.rect.x, smooth=True))  # as the main layout's _scroll_to
    page.set_order_callback(lambda joined: keep_page_in_view(scroller, home, joined))
    return scroller, home, page, preview

  def test_joining_keeps_the_parked_preview_in_view(self):
    # a big model arrives while the preview is the page in view: the preview stays, the page lands left of it
    scroller, home, page, preview = self.scroller()
    scroller._layout()
    scroller.scroll_panel.set_offset(-536)
    scroller._layout()
    self.assertEqual((home.rect.x, preview.rect.x), (-536, 0))
    self.link_up()
    self.frame(1.0)
    scroller._layout()
    self.assertEqual((home.rect.x, page.rect.x, preview.rect.x), (-1072, -536, 0))

  def test_joining_with_home_in_view_leaves_home(self):
    scroller, home, page, preview = self.scroller()
    scroller._layout()
    self.link_up()
    self.frame(1.0)
    scroller._layout()
    self.assertEqual((home.rect.x, page.rect.x, preview.rect.x), (0, 536, 1072))

  def test_leaving_with_the_preview_in_view_keeps_it(self):
    for started in (False, True):   # the big model gone, or the car started (the timed scroll to onroad follows)
      with self.subTest(started=started):
        self.ui_state.started = False
        scroller, home, _page, preview = self.scroller()
        self.link_up()
        scroller._layout()
        scroller.scroll_panel.set_offset(-1072)
        scroller._layout()
        self.assertEqual(preview.rect.x, 0)
        self.status.return_value = None
        self.ui_state.started = started
        self.frame(1.0)
        scroller._layout()
        self.assertEqual((home.rect.x, preview.rect.x), (-536, 0))

  def test_leaving_in_view_still_goes_home(self):
    scroller, home, page, preview = self.scroller()
    self.link_up()
    scroller._layout()
    scroller.scroll_panel.set_offset(-536)
    scroller._layout()
    self.assertEqual(page.rect.x, 0)
    self.status.return_value = None
    self.frame(1.0)
    with mock.patch.object(rl, "get_frame_time", return_value=1 / 60):  # the smooth scroll runs on frame time
      for _ in range(60):
        scroller._layout()
    self.assertEqual((home.rect.x, preview.rect.x), (0, 536))   # home, not a one-page move to the preview

  def test_no_big_model_skips_jetlink_and_the_view(self):
    # the link off and no chestnut: what most users have, every frame on the home screen
    from openpilot.selfdrive.ui.bp.lib import driving_models
    page = self.page()
    with mock.patch.object(driving_models, 'view', wraps=driving_models.view) as view:
      for _ in range(600):  # 10 s of frames, each asking twice
        self.frame()
        self.assertFalse(page.is_visible)
        self.assertFalse(page.is_visible)
    self.assertEqual(self.status.call_count, 0)
    self.assertEqual(view.call_count, 0)
    self.assertLessEqual(self.link.call_count, 11)  # the setting, once a second

  def test_a_shown_page_reads_once_a_frame(self):
    from openpilot.selfdrive.ui.bp.lib import driving_models
    self.link_up()
    page = self.page()
    with mock.patch.object(driving_models, 'view', wraps=driving_models.view) as view:
      self.frame()
      self.assertTrue(page.is_visible)  # the scroller's layout
      self.assertTrue(page.is_visible)  # render()
    self.assertEqual(view.call_count, 1)

  def test_one_tap_one_callback(self):
    page = self.page()
    opened = mock.Mock()
    page.set_click_callback(opened)
    tap(page, 100, 100)
    self.assertEqual(opened.call_count, 1)

  def test_one_tap_one_callback_on_the_3x_card(self):
    from bluepilot.ui.widgets.model_info import ModelInfoWidget
    card = ModelInfoWidget()
    card.set_rect(rl.Rectangle(0, 0, 1000, 860))
    opened = mock.Mock()
    card.set_click_callback(opened)
    tap(card, 100, 100)
    self.assertEqual(opened.call_count, 1)


class TestUnknownUsbWarning(OpenpilotTestCase):
  """ui_state's unknown-USB-device warning with JetLink: not for a JetLink host, including one that shows up after
  upstream's single check 10 s after the cable goes in."""

  def test_a_late_jetlink_host_clears_the_warning(self):
    from openpilot.selfdrive.ui import ui_state as module
    ui_state = module.ui_state
    now, host = [0.0], [False]
    with mock.patch.object(module, 'cable_connected', return_value=True), \
         mock.patch.object(module, 'get_usb_state', return_value=[]), \
         mock.patch.object(module.time, 'monotonic', side_effect=lambda: now[0]), \
         mock.patch.object(jetlink_adapter, 'host_present', side_effect=lambda: host[0]), \
         mock.patch.object(ui_state, 'usb_connected', False), mock.patch.object(ui_state, 'usb_unknown', False), \
         mock.patch.object(ui_state, 'usb_connected_ts', None):
      ui_state.update_params()  # the cable goes in
      now[0] = 11.0
      ui_state.update_params()  # upstream's check: nothing it knows, and no JetLink host yet
      self.assertTrue(ui_state.usb_unknown)
      host[0] = True
      now[0] = 16.0
      ui_state.update_params()  # the host configured JetLink's gadget
      self.assertFalse(ui_state.usb_unknown)

  def test_a_jetlink_host_at_the_check_never_warns(self):
    from openpilot.selfdrive.ui import ui_state as module
    ui_state = module.ui_state
    now = [0.0]
    with mock.patch.object(module, 'cable_connected', return_value=True), \
         mock.patch.object(module, 'get_usb_state', return_value=[]), \
         mock.patch.object(module.time, 'monotonic', side_effect=lambda: now[0]), \
         mock.patch.object(jetlink_adapter, 'host_present', return_value=True), \
         mock.patch.object(ui_state, 'usb_connected', False), mock.patch.object(ui_state, 'usb_unknown', False), \
         mock.patch.object(ui_state, 'usb_connected_ts', None):
      ui_state.update_params()
      now[0] = 11.0
      ui_state.update_params()
      self.assertFalse(ui_state.usb_unknown)


if __name__ == "__main__":
  unittest.main()
