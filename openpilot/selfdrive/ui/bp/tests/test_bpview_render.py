"""The streaming branch of the comma 3X drawing pass. No camera, textures or display required."""
from unittest import mock

import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase


class TestBpViewRender(OpenpilotTestCase):
  def test_stream_skips_camera_and_gauges_and_local_rendering_resumes(self):
    from openpilot.selfdrive.ui.bp.onroad import augmented_road_view_bp as road

    view = mock.Mock(_on_phone_counter=0, _on_phone=False, _param_counter=59, _show_confidence_ball=False)
    view._bp_params.get_bool.return_value = False
    rect = rl.Rectangle(0, 0, 2160, 1080)
    with (mock.patch.object(road, "ui_state", started=True), mock.patch.object(road, "bp_ui_log"),
          mock.patch.object(road, "bp_view_streaming", side_effect=[True, False]),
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
                                      mock.call.alert_renderer.render(rect)])
    self.assertEqual(text.call_args_list[1].args[1], road.ON_PHONE_DETAIL_WARNINGS)

    # The alert filter leaves out info alerts only on BP view's screen
    view._on_phone = True
    self.assertFalse(road.AugmentedRoadViewBP._shows_alert(view, alert()))
    self.assertTrue(road.AugmentedRoadViewBP._shows_alert(view, alert(AlertStatus.userPrompt)))
    view._on_phone = False
    self.assertTrue(road.AugmentedRoadViewBP._shows_alert(view, alert()))
