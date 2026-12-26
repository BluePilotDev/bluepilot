"""The comma 3X view projects each lane line, road edge and the path once a frame, and none of them under the rendered road (#848).

No window here: a straight flat road is projected and nothing is drawn.
"""
from types import SimpleNamespace
from unittest import mock

import numpy as np
import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.bp.onroad.model_renderer_bp import ModelRendererBP
from openpilot.system.ui.lib.application import gui_app

FOCAL = 1000.0
ROAD_Z = 1.2  # camera height, m
# car space (x forward, y right, z down) to a screen centered on (1080, 540)
TRANSFORM = np.array([[1080, FOCAL, 0], [540, 0, FOCAL], [1, 0, 0]], dtype=np.float32)
X = np.arange(0.0, 101.0, 5.0, dtype=np.float32)
PROBS = [0.5, 1.0, 0.8, 0.5]


def line(y: float) -> np.ndarray:
  return np.column_stack((X, np.full_like(X, y), np.full_like(X, ROAD_Z)))


class TestRoadProjection(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture())):
      patch.start()
      self.addCleanup(patch.stop)

  def _renderer(self, path_y=0.0, **state) -> ModelRendererBP:
    renderer = ModelRendererBP()
    renderer._rect = rl.Rectangle(0, 0, 2160, 1080)
    renderer.prepare_projection(renderer._rect)
    renderer.set_transform(TRANSFORM)
    for lane_line, y in zip(renderer._lane_lines, (-5.4, -1.8, 1.8, 5.4), strict=True):
      lane_line.raw_points = line(y)
    for road_edge, y in zip(renderer._road_edges, (-7.0, 7.0), strict=True):
      road_edge.raw_points = line(y)
    renderer._lane_line_probs = np.array(PROBS, dtype=np.float32)
    renderer._path.raw_points = line(path_y)
    renderer._path_offset_z = 0.0
    self._set(renderer, **{"hide_camera_view": False, "driving_scene": 0, "rad_racer": False, "theme_pack": None, **state})
    return renderer

  def _set(self, renderer: ModelRendererBP, **state) -> None:
    for name, value in state.items():
      setattr(renderer, f"_{name}", value)

  def _update(self, renderer: ModelRendererBP) -> int:
    """One model update; how many lines it projected."""
    with mock.patch.object(renderer, "_map_line_to_polygon", wraps=renderer._map_line_to_polygon) as project:
      renderer._update_model(None, renderer._path.raw_points[:, 0])
    return project.call_count

  def _half_width(self, polygon: np.ndarray) -> float:
    """m, from the polygon's far end, 100 m ahead."""
    mid = len(polygon) // 2
    return float(polygon[mid, 0] - polygon[mid - 1, 0]) / 2 * 100.0 / FOCAL

  def test_each_line_is_projected_once(self):
    for state in ({}, {"hide_camera_view": True}, {"rad_racer": True}):
      with self.subTest(**state):
        self.assertEqual(self._update(self._renderer(**state)), 7)  # four lane lines, two road edges, the path

  def test_lines_have_bluepilots_widths(self):
    theme = SimpleNamespace()
    for state, outer, inner, edge in (({}, 0.05, 0.05, 0.05),
                                      ({"hide_camera_view": True}, 0.09, 0.075, 0.075),
                                      ({"theme_pack": theme}, 0.09, 0.075, 0.075),
                                      ({"rad_racer": True}, 0.09, 0.075, 0.24)):
      with self.subTest(**state):
        renderer = self._renderer(**state)
        self._update(renderer)
        lanes = [self._half_width(lane_line.projected_points) for lane_line in renderer._lane_lines]
        edges = [self._half_width(road_edge.projected_points) for road_edge in renderer._road_edges]
        # a lane line narrows with its probability, a road edge doesn't
        np.testing.assert_allclose(lanes, np.array([outer, inner, inner, outer]) * PROBS, atol=1e-4)
        np.testing.assert_allclose(edges, [edge, edge], atol=1e-4)

  def test_rendered_road_projects_nothing(self):
    self.assertEqual(self._update(self._renderer(hide_camera_view=True, driving_scene=1)), 0)

  def test_camera_view_after_the_rendered_road_starts_from_the_current_path(self):
    renderer = self._renderer(path_y=-3.0)
    self._update(renderer)
    renderer.blendful._center_points = np.ones((4, 2), dtype=np.float32)
    self._set(renderer, hide_camera_view=True, driving_scene=1)
    self._update(renderer)
    self.assertEqual(renderer.blendful._center_points.size, 0)
    renderer._path.raw_points = line(0.0) + np.array([0, 0, 0.5], dtype=np.float32)  # now over another piece of road
    self._set(renderer, hide_camera_view=False)
    self._update(renderer)

    fresh = self._renderer()
    fresh._path.raw_points = renderer._path.raw_points
    self._update(fresh)
    np.testing.assert_array_equal(renderer._path.projected_points, fresh._path.projected_points)
