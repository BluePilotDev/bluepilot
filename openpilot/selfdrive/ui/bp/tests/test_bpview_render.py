"""The streaming branch of the comma 3X drawing pass. No camera, textures or display required."""
from unittest import mock

import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase


class TestBpViewRender(OpenpilotTestCase):
  def test_stream_skips_camera_and_gauges_and_local_rendering_resumes(self):
    from openpilot.selfdrive.ui.bp.onroad import augmented_road_view_bp as road

    view = mock.Mock(_on_phone_counter=0, _on_phone=False, _param_counter=59, _show_confidence_ball=False,
                     _bpview_keep_screen=False)
    view._bp_params.get_bool.return_value = False
    rect = rl.Rectangle(0, 0, 2160, 1080)
    with (mock.patch.object(road, "ui_state", started=True), mock.patch.object(road, "bp_ui_log"),
          mock.patch.object(road, "bp_view_presenting", side_effect=[True, False]),
          mock.patch.object(road.rl, "begin_scissor_mode"), mock.patch.object(road.rl, "end_scissor_mode"),
          mock.patch.object(road.CameraViewBP, "_render") as camera,
          mock.patch.object(road.theme_scene, "active_scene", return_value=None)):
      for _ in range(road.ON_PHONE_CHECK_FRAMES):
        road.AugmentedRoadViewBP._render(view, rect)
      self.assertEqual(view._render_on_phone.call_count, road.ON_PHONE_CHECK_FRAMES)
      for callback in (camera, view._switch_stream_if_needed, view._update_calibration, view._refresh_gauges,
                       view._render_gauges, view.model_renderer.render):
        callback.assert_not_called()

      # Stop the local frame after the camera draw. The remainder needs a real HUD.
      camera.side_effect = StopIteration
      with self.assertRaises(StopIteration):
        road.AugmentedRoadViewBP._render(view, rect)
      for callback in (camera, view._switch_stream_if_needed, view._update_calibration, view._refresh_gauges):
        callback.assert_called_once()

  def test_keep_screen_draws_the_normal_view_while_the_phone_shows_the_drive(self):
    from openpilot.selfdrive.ui.bp.onroad import augmented_road_view_bp as road

    view = mock.Mock(_on_phone_counter=0, _on_phone=False, _param_counter=0, _show_confidence_ball=False,
                     _bpview_keep_screen=True)
    rect = rl.Rectangle(0, 0, 2160, 1080)
    with (mock.patch.object(road, "ui_state", started=True), mock.patch.object(road, "bp_ui_log"),
          mock.patch.object(road, "bp_view_presenting", return_value=True),
          mock.patch.object(road.rl, "begin_scissor_mode"), mock.patch.object(road.rl, "end_scissor_mode"),
          mock.patch.object(road.CameraViewBP, "_render", side_effect=StopIteration) as camera,
          mock.patch.object(road.theme_scene, "active_scene", return_value=None)):
      # Stop the local frame after the camera draw. The remainder needs a real HUD.
      with self.assertRaises(StopIteration):
        road.AugmentedRoadViewBP._render(view, rect)
    self.assertFalse(view._on_phone)
    view._render_on_phone.assert_not_called()
    for callback in (camera, view._switch_stream_if_needed, view._update_calibration):
      callback.assert_called_once()

  def test_warnings_draw_in_order_over_the_placeholder(self):
    from openpilot.selfdrive.ui.bp.onroad import augmented_road_view_bp as road

    rect = rl.Rectangle(0, 0, 2160, 1080)
    view = mock.Mock(_content_rect=rect, _hide_onroad_border=False, _bpview_hide_status=False, _bpview_warnings_only=False)
    with (mock.patch.object(road, "bp_ui_log"), mock.patch.object(road.rl, "draw_rectangle_rec"),
          mock.patch.object(road.rl, "draw_text_ex"), mock.patch.object(road.rl, "end_scissor_mode"),
          mock.patch.object(road, "measure_text_cached", return_value=rl.Vector2(32, 32))):
      road.AugmentedRoadViewBP._render_on_phone(view, rect)
    self.assertEqual(view.mock_calls, [mock.call._draw_blindspot_screen_edges(rect, view.BLIND_SPOT_WIDTH),
                                      mock.call.driver_state_renderer.render(rect), mock.call.alert_renderer.render(rect),
                                      mock.call._egpu_badge.update(), mock.call._egpu_icon.update_share(),
                                      mock.call._draw_border(rect)])

  def test_bp_view_settings_leave_out_the_driver_monitor_border_and_info_alerts(self):
    from openpilot.selfdrive.ui.bp.onroad import augmented_road_view_bp as road
    from openpilot.selfdrive.ui.bp.tests.test_bpview_screen import AlertStatus, alert

    rect = rl.Rectangle(0, 0, 2160, 1080)
    view = mock.Mock(_content_rect=rect, _hide_onroad_border=False, _bpview_hide_status=True, _bpview_warnings_only=True)
    with (mock.patch.object(road, "bp_ui_log"), mock.patch.object(road.rl, "draw_rectangle_rec"),
          mock.patch.object(road.rl, "draw_text_ex") as text, mock.patch.object(road.rl, "end_scissor_mode"),
          mock.patch.object(road, "measure_text_cached", return_value=rl.Vector2(32, 32))):
      road.AugmentedRoadViewBP._render_on_phone(view, rect)
    # Blind spots and alerts stay; the subtitle says only warnings show
    self.assertEqual(view.mock_calls, [mock.call._draw_blindspot_screen_edges(rect, view.BLIND_SPOT_WIDTH),
                                      mock.call.alert_renderer.render(rect), mock.call._egpu_badge.update(),
                                      mock.call._egpu_icon.update_share()])
    self.assertEqual(text.call_args_list[1].args[1], road.ON_PHONE_DETAIL_WARNINGS)

    # The alert filter leaves out info alerts only on BP view's screen
    view._on_phone = True
    self.assertFalse(road.AugmentedRoadViewBP._shows_alert(view, alert()))
    self.assertTrue(road.AugmentedRoadViewBP._shows_alert(view, alert(AlertStatus.userPrompt)))
    view._on_phone = False
    self.assertTrue(road.AugmentedRoadViewBP._shows_alert(view, alert()))


class TestBpViewRenderFour(OpenpilotTestCase):
  """The comma four's drawing pass while BP view streams: the same screen as the 3X's, in 536 x 240."""
  rect = rl.Rectangle(0, 0, 536, 240)

  def test_stream_skips_the_road_view_and_local_rendering_resumes(self):
    from openpilot.selfdrive.ui.bp.mici.onroad import augmented_road_view_bp as road

    view = mock.Mock(_on_phone_counter=0, _on_phone=False, _on_phone_param_counter=0, rect=self.rect, _bp_dashboard_theme=False,
                     _bpview_keep_screen=False)
    view._update_on_phone = lambda: road.MiciAugmentedRoadViewBP._update_on_phone(view)
    view._alert_renderer.will_render.return_value = (None, True)
    view._side_panel_width.return_value = 0
    with (mock.patch.object(road, "ui_state", started=True), mock.patch.object(road, "bp_ui_log"),
          mock.patch.object(road, "bp_view_presenting", side_effect=[True, False]),
          mock.patch.object(road.rl, "begin_scissor_mode"), mock.patch.object(road.rl, "end_scissor_mode"),
          mock.patch.object(road.MiciCameraViewBP, "_render") as camera):
      for _ in range(road.ON_PHONE_CHECK_FRAMES):
        road.MiciAugmentedRoadViewBP._render(view, self.rect)
      self.assertEqual(view._render_on_phone.call_count, road.ON_PHONE_CHECK_FRAMES)
      view._refresh_bp_params.assert_called_once()  # the settings, read as the phone took the drive
      for callback in (camera, view._switch_stream_if_needed, view._update_calibration, view._dashboard.render,
                       view._model_renderer.render, view._hud_renderer.render):
        callback.assert_not_called()

      # The stream stopped: the road view is back. Stop the local frame after the camera draw
      camera.side_effect = StopIteration
      with self.assertRaises(StopIteration):
        road.MiciAugmentedRoadViewBP._render(view, self.rect)
      for callback in (camera, view._switch_stream_if_needed, view._update_calibration):
        callback.assert_called_once()
      self.assertEqual(view._refresh_bp_params.call_count, 2)

  def test_keep_screen_draws_the_road_view_while_the_phone_shows_the_drive(self):
    from openpilot.selfdrive.ui.bp.mici.onroad import augmented_road_view_bp as road

    view = mock.Mock(_on_phone_counter=0, _on_phone=False, _on_phone_param_counter=0, rect=self.rect, _bp_dashboard_theme=False,
                     _bpview_keep_screen=True)
    view._update_on_phone = lambda: road.MiciAugmentedRoadViewBP._update_on_phone(view)
    view._alert_renderer.will_render.return_value = (None, True)
    view._side_panel_width.return_value = 0
    with (mock.patch.object(road, "ui_state", started=True), mock.patch.object(road, "bp_ui_log"),
          mock.patch.object(road, "bp_view_presenting", return_value=True),
          mock.patch.object(road.rl, "begin_scissor_mode"), mock.patch.object(road.rl, "end_scissor_mode"),
          mock.patch.object(road.MiciCameraViewBP, "_render", side_effect=StopIteration) as camera):
      with self.assertRaises(StopIteration):
        road.MiciAugmentedRoadViewBP._render(view, self.rect)
    self.assertFalse(view._on_phone)
    view._render_on_phone.assert_not_called()
    camera.assert_called_once()

  def on_phone(self, hide_status: bool, warnings_only: bool, ball: bool = True):
    from openpilot.selfdrive.ui.bp.mici.onroad import augmented_road_view_bp as road

    view = mock.Mock(rect=self.rect, _rect=self.rect, _show_confidence_ball=ball, _bpview_hide_status=hide_status,
                     _bpview_warnings_only=warnings_only, BLIND_SPOT_WIDTH=125)
    state = mock.Mock(status=road.UIStatus.ENGAGED, always_on_dm=False)
    state.is_onroad.return_value = True
    with (mock.patch.object(road, "ui_state", state), mock.patch.object(road.rl, "draw_rectangle_rec"),
          mock.patch.object(road.rl, "draw_text_ex") as text, mock.patch.object(road.rl, "begin_scissor_mode"),
          mock.patch.object(road.rl, "end_scissor_mode"),
          mock.patch.object(road, "measure_text_cached", return_value=rl.Vector2(381, 32))):
      road.MiciAugmentedRoadViewBP._render_on_phone(view)
    return road, view, text

  def test_what_warns_the_driver_stays(self):
    road, view, text = self.on_phone(hide_status=False, warnings_only=False)
    content = view._content_rect
    self.assertEqual(content.width, 536 - road.SIDE_PANEL_WIDTH)  # the message keeps clear of the ball's panel
    names = [call[0] for call in view.mock_calls]
    kept = ("_driver_state_renderer.render", "_alert_renderer.render", "_draw_blindspot_screen_edges",
            "_confidence_ball.render", "_egpu_badge.update", "_egpu_icon.update_share", "_bookmark_icon.render")
    self.assertEqual([name for name in kept if name not in names], [])
    view._driver_state_renderer.set_should_draw.assert_called_once_with(True)
    view._alert_renderer.render.assert_called_once_with(content)
    self.assertEqual([c.args[1] for c in text.call_args_list], [road.ON_PHONE_TITLE, road.ON_PHONE_DETAIL])

  def test_bp_view_settings_leave_out_the_driver_monitor_ball_and_info_alerts(self):
    road, view, text = self.on_phone(hide_status=True, warnings_only=True)
    self.assertEqual(view._content_rect.width, 536)  # no ball, no panel
    view._driver_state_renderer.set_should_draw.assert_called_once_with(False)
    view._confidence_ball.render.assert_not_called()
    view._alert_renderer.render.assert_called_once()
    self.assertEqual(text.call_args_list[1].args[1], road.ON_PHONE_DETAIL_WARNINGS)

    # The alert filter leaves out info alerts only on BP view's screen
    from openpilot.selfdrive.ui.bp.tests.test_bpview_screen import AlertStatus, alert
    view._on_phone = True
    self.assertFalse(road.MiciAugmentedRoadViewBP._shows_alert(view, alert()))
    self.assertTrue(road.MiciAugmentedRoadViewBP._shows_alert(view, alert(AlertStatus.userPrompt)))
    view._on_phone = False
    self.assertTrue(road.MiciAugmentedRoadViewBP._shows_alert(view, alert()))

  def test_the_alert_renderer_draws_only_what_its_filter_shows(self):
    from openpilot.selfdrive.ui.bp.mici.onroad.alert_renderer_bp import MiciAlertRendererBP
    from openpilot.selfdrive.ui.bp.tests.test_bpview_screen import alert

    renderer = mock.Mock(shows=lambda a: False)
    self.assertIsNone(MiciAlertRendererBP._shown(renderer, alert()))
    self.assertIsNone(MiciAlertRendererBP._shown(renderer, None))
    renderer.shows = lambda a: True
    info = alert()
    self.assertIs(MiciAlertRendererBP._shown(renderer, info), info)
