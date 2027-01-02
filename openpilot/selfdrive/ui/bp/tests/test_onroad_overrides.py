"""BluePilot's onroad overrides, called the way upstream's renderers call them.

No window here: fonts and textures are stubbed, and each case stops before anything is drawn.
"""
import unittest
from types import SimpleNamespace
from typing import cast
from unittest import mock

import numpy as np
import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.system.ui.lib.application import gui_app

RECT = rl.Rectangle(0, 0, 2160, 1080)
MICI_RECT = rl.Rectangle(10, 20, 536, 240)  # off the origin: upstream's bar is relative to the rect
# comma four test camera: center (268, 120), focal 500 px; car space x forward, y left, z down
MICI_TRANSFORM = np.array([[268, -500, 0], [120, 0, 500], [1, 0, 0]], dtype=np.float32)
ROAD_Z = 1.2  # camera height: the road is 1.2 m below it


class _SM(dict):
  valid = {"radarState": True}
  updated = {"modelV2": False}
  frame = 0  # upstream's StatusFade steps once per frame


class _HudSM(dict):
  data: dict = {}  # no laneNudgeBP: the HUD's Move Over for Trucks panel reads it (lane_shift_bp.py)
  recv_frame = {"carState": 1, "carStateBP": 1}
  valid = {"carStateBP": True}
  alive = {"controllerStateBP": False, "carStateBP": True}


def _lead_frame(present=True, available=True, d_rel=40.0):
  lead = SimpleNamespace(present=present, dRel=d_rel, yRel=0.0, vRel=0.0)
  no_lead = SimpleNamespace(present=False, dRel=0.0, yRel=0.0, vRel=0.0)
  return _SM(longitudinalPlan=SimpleNamespace(longitudinalPlanSource=None),
             radarState=SimpleNamespace(leadOne=lead, leadTwo=no_lead),
             selfdriveState=SimpleNamespace(enabled=available, engageable=available),
             carState=SimpleNamespace(brakePressed=False, vEgo=0.0),
             modelV2=SimpleNamespace(leadsV3=[], velocity=SimpleNamespace(x=[]), position=SimpleNamespace(x=[])))


class TestOnroadOverrides(OpenpilotTestCase):
  def setUp(self):
    from openpilot.selfdrive.ui.ui_state import ui_state  # inside the test's params prefix: building it writes params
    self.ui_state = ui_state
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture()),
                  mock.patch.object(ui_state, "rainbow_path", False)):
      patch.start()
      self.addCleanup(patch.stop)

  def _plain_model_renderer(self, cls):
    renderer = cls()
    renderer._rad_racer = False
    renderer._theme_pack = None
    return renderer  # empty path: the stock branch returns before drawing

  def test_mici_draw_path_takes_no_argument(self):
    from openpilot.selfdrive.ui.bp.mici.onroad.model_renderer_bp import ModelRendererBP
    self._plain_model_renderer(ModelRendererBP)._draw_path()  # upstream mici _render calls self._draw_path()

  def test_tici_draw_path_takes_no_argument(self):
    from openpilot.selfdrive.ui.bp.onroad.model_renderer_bp import ModelRendererBP
    self._plain_model_renderer(ModelRendererBP)._draw_path()  # upstream tici _render calls self._draw_path()

  def test_radar_rings_in_both_camera_renderers_without_longitudinal(self):
    from openpilot.cereal import messaging
    from openpilot.selfdrive.ui.bp.mici.onroad.model_renderer_bp import ModelRendererBP as Mici
    from openpilot.selfdrive.ui.bp.onroad.model_renderer_bp import ModelRendererBP as Tici
    sm = self.ui_state.sm
    scan = messaging.new_message("radarTracks", valid=True)
    points = scan.radarTracks.init("points", 3)
    for i, point in enumerate(points):
      point.trackId, point.dRel, point.yRel = i, 30., (i - 1) * 3.5

    with (mock.patch.dict(sm.data, {"radarTracks": scan.radarTracks}),
          mock.patch.dict(sm.valid, {"radarTracks": True, "modelV2": True, "radarState": False}),
          mock.patch.dict(sm.recv_time, {"modelV2": 10., "radarTracks": 10.}),
          mock.patch.dict(sm.logMonoTime, {"modelV2": 1, "radarTracks": 1}),
          mock.patch.dict(sm.recv_frame, {"modelV2": 2, "radarTracks": 2, "extrinsicsCalibration": 2}),
          mock.patch.object(self.ui_state, "_started_frame", 1),
          mock.patch("time.monotonic", return_value=10.05) as clock,
          mock.patch.object(rl, "draw_ring") as ring):
      for cls, rect in ((Mici, MICI_RECT), (Tici, RECT)):
        renderer = self._plain_model_renderer(cls)
        renderer._rect = rect
        renderer._counter = 1
        renderer._transform_dirty = False
        renderer._car_space_transform = MICI_TRANSFORM
        renderer._path.raw_points = np.array([[0., 0., 0.], [100., 0., 0.]])
        for enabled, now, count in ((False, 10.05, 0), (True, 10.05, 6), (True, 10.3, 0)):
          with self.subTest(device=cls.__module__, enabled=enabled, now=now):
            clock.return_value = now
            renderer._show_radar_tracks = enabled
            ring.reset_mock()
            renderer._render(rect)
            self.assertEqual(ring.call_count, count)

  def test_tici_render_reads_the_calibration_service_ui_subscribes_to(self):
    from openpilot.selfdrive.ui.bp.onroad.model_renderer_bp import ModelRendererBP
    renderer = self._plain_model_renderer(ModelRendererBP)
    with mock.patch.object(self.ui_state, "_started_frame", 1):
      renderer._render(RECT)  # no calibration received since start: returns before drawing

  def test_tici_render_reaches_draw_path(self):
    from openpilot.selfdrive.ui.bp.onroad.model_renderer_bp import ModelRendererBP
    renderer = self._plain_model_renderer(ModelRendererBP)
    renderer._transform_dirty = False  # no model data: skip the update and go straight to drawing
    with mock.patch.object(renderer, "_draw_path", wraps=renderer._draw_path) as draw_path:
      renderer._render(RECT)
    draw_path.assert_called_once_with()

  def test_scene_path_colors_with_the_far_path_doubling_back(self):
    from openpilot.selfdrive.ui.bp.onroad.model_renderer_bp import ModelRendererBP
    renderer = self._plain_model_renderer(ModelRendererBP)
    x = np.array([0.0, 10.0, 20.0, 30.0, 25.0], dtype=np.float32)
    renderer._path.raw_points = np.column_stack((x, np.zeros_like(x), np.zeros_like(x)))
    acceleration = np.array([-2.0, -2.0, -2.0, 1.0, 1.0], dtype=np.float32)
    renderer._acceleration_x = acceleration
    projected = renderer._path.projected_points
    sampled = []

    with mock.patch.object(renderer, "_update_path_gradient", side_effect=lambda: sampled.append(renderer._acceleration_x.copy())), \
         mock.patch.object(renderer, "_draw_path") as draw_path:
      renderer._paint_scene_path(np.zeros((4, 2), np.float32), np.array([5.0, 15.0, 5.0, 15.0], np.float32))

    draw_path.assert_called_once_with(edges=False)  # the rendered road's path has no status edges
    self.assertEqual(len(sampled), 1)
    np.testing.assert_allclose(sampled[0], [-2.0, -2.0, -2.0, -2.0])
    self.assertIs(renderer._acceleration_x, acceleration)
    self.assertIs(renderer._path.projected_points, projected)

  def test_path_edges_only_when_asked(self):
    from openpilot.selfdrive.ui.bp.onroad.model_renderer_bp import ModelRendererBP
    renderer = self._plain_model_renderer(ModelRendererBP)
    for edges in (True, False):
      with mock.patch("openpilot.selfdrive.ui.onroad.model_renderer.ModelRenderer._draw_path"), \
           mock.patch.object(renderer, "_draw_path_edges") as draw_edges:
        renderer._draw_path(edges=edges)
      self.assertEqual(draw_edges.called, edges)

  def test_tici_path_narrows_while_lateral_is_inactive(self):
    # upstream's _render sets the path's half width each frame (0.9 m steering, 0.4 m not)
    from openpilot.selfdrive.ui.bp.onroad.model_renderer_bp import ModelRendererBP
    renderer = self._plain_model_renderer(ModelRendererBP)
    renderer._transform_dirty = False
    with mock.patch.object(ModelRendererBP, "_lateral_active", False):
      for _ in range(30):
        renderer._render(RECT)
    self.assertLess(renderer._path_half_width, 0.5)

  def _mici_colored_path_alphas(self, visible: float, rainbow: bool = False) -> list[list[int]]:
    """The alphas of every path polygon BluePilot's comma four renderer draws with a custom path color."""
    from openpilot.selfdrive.ui.bp.mici.onroad import model_renderer_bp
    from openpilot.bluepilot.ui.lib import bp_shaders
    renderer = self._plain_model_renderer(model_renderer_bp.ModelRendererBP)
    renderer._rect = MICI_RECT
    renderer._path.projected_points = np.array([[100.0, 200.0], [120.0, 100.0], [140.0, 100.0], [160.0, 200.0]], dtype=np.float32)
    renderer._custom_path_gradient = model_renderer_bp.model_path_gradient("#FF334B")
    renderer._visible = visible
    drawn: list[list[int]] = []

    def polygon(rect, points, color=None, gradient=None):
      drawn.append([c.a for c in gradient.colors] if gradient is not None else [color.a if color is not None else 0])
    with mock.patch.object(model_renderer_bp, "draw_polygon", polygon), mock.patch.object(bp_shaders, "draw_polygon", polygon), \
         mock.patch.object(self.ui_state, "rainbow_path", rainbow):
      renderer._draw_path()
    return drawn

  def test_mici_colored_path_fades_with_engagement(self):
    for rainbow in (False, True):
      with self.subTest(rainbow=rainbow):
        full = self._mici_colored_path_alphas(1.0, rainbow)
        half = self._mici_colored_path_alphas(0.5, rainbow)
        self.assertEqual(len(full), 1)
        self.assertEqual(len(half), 1)
        self.assertAlmostEqual(max(half[0]), max(full[0]) / 2, delta=1)
        self.assertEqual(self._mici_colored_path_alphas(0.0, rainbow), [])  # disengaged: hidden, as upstream's path

  def _tici_path_edge_renderer(self):
    from openpilot.selfdrive.ui.bp.onroad.model_renderer_bp import ModelRendererBP
    renderer = ModelRendererBP.__new__(ModelRendererBP)
    renderer._rect = RECT
    renderer._path = SimpleNamespace(projected_points=np.array([  # ty: ignore[invalid-assignment]  # focused draw seam
      [900.0, 300.0], [850.0, 700.0], [800.0, 1000.0],
      [1360.0, 1000.0], [1310.0, 700.0], [1260.0, 300.0],
    ], dtype=np.float32))
    renderer._theme_pack = None
    renderer._model_path_color = "#FF334B"
    renderer._disable_lane_line_status_color = False
    return renderer

  def test_tici_rainbow_path_suppresses_custom_edge_color(self):
    from openpilot.selfdrive.ui.bp.onroad import model_renderer_bp
    from openpilot.selfdrive.ui.ui_state import UIStatus
    renderer = self._tici_path_edge_renderer()

    with (mock.patch.object(self.ui_state, "rainbow_path", True),
          mock.patch.object(self.ui_state, "status", UIStatus.ENGAGED),
          mock.patch.object(model_renderer_bp, "model_path_color_rgb", return_value=(255, 51, 75)) as custom_color,
          mock.patch.object(model_renderer_bp, "draw_polygon"),
          mock.patch.object(rl, "draw_line_ex")):
      renderer._draw_path_edges()

    custom_color.assert_not_called()

  def test_tici_custom_color_replaces_disengaged_path_edges(self):
    from openpilot.selfdrive.ui.bp.onroad import model_renderer_bp
    from openpilot.selfdrive.ui.ui_state import UIStatus
    renderer = self._tici_path_edge_renderer()

    with (mock.patch.object(self.ui_state, "rainbow_path", False),
          mock.patch.object(self.ui_state, "status", UIStatus.DISENGAGED),
          mock.patch.object(model_renderer_bp, "model_path_color_rgb", return_value=(255, 51, 75)),
          mock.patch.object(model_renderer_bp, "draw_polygon") as draw_polygon,
          mock.patch.object(rl, "draw_line_ex")):
      renderer._draw_path_edges()

    edge_colors = [call.args[2] for call in draw_polygon.call_args_list]
    self.assertGreater(len(edge_colors), 0)
    self.assertTrue(all((color.r, color.g, color.b) == (255, 51, 75) for color in edge_colors))

  def test_tici_hud_places_the_wheel_like_bp7(self):
    from openpilot.selfdrive.ui.bp.onroad.hud_renderer_bp import HudRendererBP
    with mock.patch("openpilot.selfdrive.ui.bp.onroad.hud_renderer_bp.SteeringWheelBP") as steering_wheel:
      hud = HudRendererBP()
    steering_wheel.assert_called_once_with(144)  # BP7's wheel icon size
    hud.is_cruise_available = False
    hud._draw_current_speed = mock.Mock()
    for name in ("developer_ui", "road_name_renderer", "speed_limit_renderer", "smart_cruise_control_renderer",
                 "turn_signal_controller", "circular_alerts_renderer", "rocket_fuel"):
      setattr(hud, name, mock.Mock())
    with mock.patch("raylib_nb.draw_rectangle_gradient_v"):
      hud._render(RECT)
    # BP7's sizes: border 30, button 192
    (button_rect,), _ = steering_wheel.return_value.render.call_args
    self.assertEqual((button_rect.x, button_rect.y, button_rect.width, button_rect.height), (2160 - 30 - 192, 30, 192, 192))

  def _tici_hud_speed_drawn(self, true_v_ego_ui=False, brakes_on=False, params=None):
    """One frame of the 3X HUD's current speed; returns (text, color) of the speed number, or None if not drawn."""
    from openpilot.common.params import Params
    from openpilot.selfdrive.ui.bp.onroad.hud_renderer_bp import HudRendererBP
    for key, value in (params or {}).items():
      Params().put_bool(key, value)
    with mock.patch("openpilot.selfdrive.ui.bp.onroad.hud_renderer_bp.SteeringWheelBP"):
      hud = HudRendererBP()
    for name in ("road_name_renderer", "speed_limit_renderer", "smart_cruise_control_renderer",
                 "turn_signal_controller", "circular_alerts_renderer"):
      setattr(hud, name, mock.Mock())
    car_state = SimpleNamespace(vEgo=26.8224, vEgoCluster=27.7166, vCruiseCluster=0.0,  # 60 mph true, 62 mph on the cluster
                                cruiseState=SimpleNamespace(speedCluster=0.0))
    light = SimpleNamespace(dataAvailable=True, brakeLightsOn=brakes_on)
    sm = _HudSM(carState=car_state, controlsState=SimpleNamespace(deprecated=SimpleNamespace(vCruise=0.0)),
                carStateBP=SimpleNamespace(brakeLightStatus=light))
    with (mock.patch.object(self.ui_state, "sm", sm), mock.patch.object(self.ui_state, "_started_frame", 0),
          mock.patch.object(self.ui_state, "is_metric", False), mock.patch.object(self.ui_state, "CP_SP", None),
          mock.patch.object(self.ui_state, "true_v_ego_ui", true_v_ego_ui, create=True), mock.patch.object(rl, "draw_text_ex") as draw):
      hud._update_state()
      hud._draw_current_speed(RECT)
    if not draw.call_args_list:
      return None
    (_, text, _, _, _, color), _ = draw.call_args_list[0]
    return text, (color.r, color.g, color.b)

  def test_tici_hud_speed_follows_true_v_ego_ui(self):
    self.assertEqual(self._tici_hud_speed_drawn(true_v_ego_ui=True)[0], "60")  # vEgo

  def test_tici_hud_speed_is_cluster_speed_without_true_v_ego_ui(self):
    self.assertEqual(self._tici_hud_speed_drawn(true_v_ego_ui=False)[0], "62")  # vEgoCluster

  def test_tici_hud_speed_red_while_braking(self):
    self.assertEqual(self._tici_hud_speed_drawn(true_v_ego_ui=True, brakes_on=True, params={"ShowBrakeStatus": True}),
                     ("60", (255, 60, 60)))
    self.assertEqual(self._tici_hud_speed_drawn(true_v_ego_ui=True, params={"ShowBrakeStatus": True}), ("60", (255, 255, 255)))

  def test_tici_hud_speed_hidden(self):
    self.assertIsNone(self._tici_hud_speed_drawn(true_v_ego_ui=True, params={"HideVEgoUI": True}))

  def _tici_alert_frame(self, alert, developer_ui=0):
    """One 3X alert frame; returns (alert box rect, brightness hook calls)."""
    from openpilot.selfdrive.ui.bp.onroad.alert_renderer_bp import AlertRendererBP
    renderer = AlertRendererBP()
    with (mock.patch("openpilot.selfdrive.ui.bp.onroad.alert_renderer_bp.get_alert", return_value=alert),
          mock.patch.object(self.ui_state, "developer_ui", developer_ui),
          mock.patch.object(self.ui_state, "onroad_brightness_handle_alerts") as hook,
          mock.patch.object(gui_app, "sunnypilot_ui", return_value=True),
          mock.patch.object(rl, "draw_rectangle_rounded") as box, mock.patch.object(rl, "draw_text_ex")):
      renderer._render(RECT)
    return (box.call_args.args[0] if box.call_args else None), hook.call_args_list

  def test_tici_alert_laid_out_by_sunnypilot(self):
    from openpilot.selfdrive.ui.onroad.alert_renderer import Alert, AlertSize, AlertStatus
    alert = Alert(text1="Steering Temporarily Unavailable Due To A Long Reason", text2="Take Control And Keep Steering",
                  size=AlertSize.mid, status=AlertStatus.userPrompt)
    box, _ = self._tici_alert_frame(alert, developer_ui=3)  # developer UI right and bottom
    # sunnypilot: 40 px margin, 230 px less for the right-side dev UI, 40 px up for the bottom one
    self.assertEqual((box.x, box.width, box.y + box.height), (40, 2160 - 80 - 230, 1080 - 40 - 40))

  def test_tici_pill_alert_unchanged(self):
    from openpilot.selfdrive.ui.onroad.alert_renderer import Alert, AlertSize, AlertStatus
    box, _ = self._tici_alert_frame(Alert(text1="Hi", size=AlertSize.small, status=AlertStatus.normal), developer_ui=3)
    # stub fonts measure 0 px: the pill is its padding wide, one line high, 40 px above the bottom, centered
    self.assertEqual((box.x, box.y, box.width, box.height), (1040, 930, 80, 110))

  def test_tici_alert_brightness_hook_once_per_frame(self):
    from openpilot.selfdrive.ui.onroad.alert_renderer import Alert, AlertSize, AlertStatus
    for alert in (None, Alert(text1="Hi", size=AlertSize.small, status=AlertStatus.normal),
                  Alert(text1="Take Control", text2="Now", size=AlertSize.mid, status=AlertStatus.critical)):
      with self.subTest(alert=alert):
        _, calls = self._tici_alert_frame(alert)
        self.assertEqual(calls, [mock.call(self.ui_state, alert)])

  def _mici_rad_racer(self):
    """comma four renderer on a straight flat road, and the Rad Racer theme with stub textures."""
    from openpilot.selfdrive.ui.bp.mici.onroad.model_renderer_bp import ModelRendererBP
    from openpilot.selfdrive.ui.bp.mici.onroad.rad_racer_mici import RadRacerThemeMici
    renderer = self._plain_model_renderer(ModelRendererBP)
    renderer._path.raw_points = np.array([[x, 0.0, 0.0] for x in range(0, 101, 5)], dtype=np.float32)
    renderer._camera_offset = 0.0
    renderer._path_offset_z = ROAD_Z
    renderer.set_transform(MICI_TRANSFORM)
    theme = RadRacerThemeMici()
    theme._loaded = True
    theme._ego_tex = cast(rl.Texture, SimpleNamespace(width=24, height=12))
    theme._lead_tex = [SimpleNamespace(width=16, height=8), SimpleNamespace(width=16, height=8)]
    return renderer, theme

  def _lead_sprites(self, renderer, theme, sm):
    """Run upstream's lead update for one frame, then the theme's foreground; return the lead sprites' rects."""
    with mock.patch.object(self.ui_state, "sm", sm), mock.patch.object(rl, "draw_texture_pro") as draw:
      renderer._update_lead_bars(sm)
      theme.render_foreground(MICI_RECT, renderer, MICI_RECT.y + MICI_RECT.height - 4)
    return [args[2] for args, _ in draw.call_args_list if any(args[0] is t for t in theme._lead_tex)]

  def test_mici_rad_racer_lead_sits_on_upstream_bar(self):
    renderer, theme = self._mici_rad_racer()
    (dst,) = self._lead_sprites(renderer, theme, _lead_frame(d_rel=40.0))
    # the lead's rear at road level, straight ahead: x = 40 m + radar-to-camera, 1.2 m below the camera
    x = 40.0 + RADAR_TO_CAMERA
    expected = (MICI_RECT.x + 268.0, MICI_RECT.y + 120.0 + 500.0 * ROAD_Z / x)
    self.assertAlmostEqual(dst.x + dst.width / 2, expected[0], places=2)  # bottom center of the sprite
    self.assertAlmostEqual(dst.y + dst.height, expected[1], places=2)

  def test_mici_rad_racer_no_lead_sprite_without_a_lead(self):
    renderer, theme = self._mici_rad_racer()
    self.assertEqual(self._lead_sprites(renderer, theme, _lead_frame(present=False)), [])

  def test_mici_rad_racer_no_lead_sprite_on_a_bar_upstream_stopped_showing(self):
    renderer, theme = self._mici_rad_racer()
    self.assertEqual(len(self._lead_sprites(renderer, theme, _lead_frame())), 1)
    # openpilot unavailable: upstream keeps the last bar and fades it out, though radar still has the lead
    self.assertEqual(self._lead_sprites(renderer, theme, _lead_frame(available=False)), [])

  def test_mici_rad_racer_ego_car_sits_on_the_road_at_its_own_row(self):
    renderer, theme = self._mici_rad_racer()
    # a path 0.1 m left of the camera (Camera Offset, say) that starts 1 m out: its nearest point projects ~500 px
    # below the 240 px screen, where the 0.1 m reads as 50 px
    renderer._path.raw_points = np.array([[x, 0.1, 0.0] for x in (1, 2, 3, *range(5, 101, 5))], dtype=np.float32)
    rect = rl.Rectangle(0, 0, 536, 240)
    renderer._clip_region = rl.Rectangle(-500, -500, 536 + 1000, 240 + 1000)
    renderer._path.projected_points = renderer._map_line_to_polygon(
      renderer._path.raw_points, 0.9, ROAD_Z, len(renderer._path.raw_points) - 1, 100.0, allow_invert=False)
    with mock.patch.object(self.ui_state, "sm", _lead_frame(present=False)), \
         mock.patch.object(rl, "draw_texture_pro") as draw:
      theme.render_foreground(rect, renderer, rect.height - 4)
    (dst,) = [args[2] for args, _ in draw.call_args_list if args[0] is theme._ego_tex]
    # the car's bottom row (240 - 4 - 2) is 500 * 1.2 / (234 - 120) m out; there the path is 500 * 0.1 / that left
    distance = 500.0 * ROAD_Z / (dst.y + dst.height - 120.0)
    self.assertAlmostEqual(dst.y + dst.height, 234.0, places=3)
    self.assertAlmostEqual(dst.x + dst.width / 2, 268.0 - 500.0 * 0.1 / distance, places=2)

  def _mici_bars_drawn(self, rad_racer):
    renderer, theme = self._mici_rad_racer()
    self._lead_sprites(renderer, theme, _lead_frame())  # gives lead one a bar
    renderer._rad_racer = rad_racer
    with mock.patch("openpilot.selfdrive.ui.mici.onroad.model_renderer.draw_polygon") as draw_polygon:
      renderer._draw_lead_indicator()  # upstream mici _render calls self._draw_lead_indicator()
    return draw_polygon.call_count

  def test_mici_rad_racer_hides_upstream_lead_bar(self):
    self.assertEqual(self._mici_bars_drawn(rad_racer=True), 0)

  def test_mici_other_themes_keep_upstream_lead_bar(self):
    self.assertGreater(self._mici_bars_drawn(rad_racer=False), 0)

  def test_confidence_ball_rests_at_the_bottom_while_disengaged(self):
    from openpilot.selfdrive.ui.bp.mici.onroad.confidence_ball_bp import ConfidenceBallMiciBP
    from openpilot.selfdrive.ui.ui_state import UIStatus
    ball = ConfidenceBallMiciBP()
    with mock.patch.object(self.ui_state, "status", UIStatus.DISENGAGED):
      for _ in range(100):
        ball._update_state()
    # BluePilot's ball maps [-0.5, 1] onto the bar, so -0.5 is the bottom (upstream rests at 0, a third of the way up)
    self.assertAlmostEqual(ball._confidence_filter.x, -0.5)

  def test_tici_confidence_ball_has_no_strip_behind_it(self):
    from openpilot.selfdrive.ui.bp.onroad import augmented_road_view_bp as road
    view = mock.Mock(_on_phone_counter=2, _on_phone=False, _param_counter=0, _show_confidence_ball=True)
    view._draw_blindspot_screen_edges.side_effect = StopIteration  # drawn right after the ball; the rest needs a real HUD
    with (mock.patch.object(road, "ui_state", started=True), mock.patch.object(road, "bp_ui_log"),
          mock.patch.object(road.rl, "begin_scissor_mode"), mock.patch.object(road.CameraViewBP, "_render"),
          mock.patch.object(road.theme_scene, "active_scene", return_value=None),
          mock.patch.object(road.rl, "draw_rectangle_gradient_h") as gradient, self.assertRaises(StopIteration)):
      road.AugmentedRoadViewBP._render(view, RECT)
    gradient.assert_not_called()
    (ball,), _ = view._confidence_ball.render.call_args  # still inside the border, at the left edge
    self.assertEqual((ball.x, ball.width), (45, road.ConfidenceBallTiciBP.BALL_WIDTH + 15))

  def test_mici_mads_beam_fills_the_side_panel(self):
    from openpilot.selfdrive.ui.bp.mici.onroad.confidence_ball_bp import ConfidenceBallMiciBP
    from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
    from openpilot.selfdrive.ui.ui_state import UIStatus
    ball = ConfidenceBallMiciBP()
    ball.set_rect(rl.Rectangle(536 - SIDE_PANEL_WIDTH, 0, SIDE_PANEL_WIDTH, 240))  # where the road view puts it
    with mock.patch.object(self.ui_state, "status", UIStatus.LAT_ONLY), \
         mock.patch.object(ball, "draw_mads_beam") as beam, mock.patch.object(ball, "_draw_circle") as circle:
      ball._render(None)
    x, _, width, _, _ = beam.call_args.args
    self.assertEqual((x, width), (536 - SIDE_PANEL_WIDTH, SIDE_PANEL_WIDTH))
    self.assertEqual(circle.call_args.args[0] + 24, 536)  # the ball sits against the screen's right edge, as in 7.1

  def test_torque_bar_estimate_on_angle_control_cars(self):
    from openpilot.selfdrive.ui.bp.onroad.torque_bar_state_bp import TorqueBarStateBP
    state = TorqueBarStateBP()
    state._torque_filter = mock.Mock()
    sm = {
      "controlsState": SimpleNamespace(lateralControlState=SimpleNamespace(which=lambda: "angleState"),
                                       curvature=0.01, desiredCurvature=0.012),
      "carState": SimpleNamespace(vEgo=10.0),
      "vehicleParameters": SimpleNamespace(roll=0.04),
      "carControl": SimpleNamespace(latActive=True),
    }
    with mock.patch.object(self.ui_state, "sm", sm), mock.patch.object(self.ui_state, "CP", None):
      state._update_torque_filter_bp()
    # actual 1.0 m/s^2, desired 1.2, roll 0.04 * 9.81 * 0.25 = 0.0981; (1.0 - 0.0981 + 0.2) / 3.0
    (value,), _ = state._torque_filter.update.call_args
    self.assertAlmostEqual(value, 0.36730, places=4)


if __name__ == "__main__":
  unittest.main()
