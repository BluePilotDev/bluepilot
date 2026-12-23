from types import SimpleNamespace
import unittest
from unittest import mock

import raylib_nb as rl

from openpilot.selfdrive.ui.bp.onroad.chevron_metrics_bp import ChevronMetricsBP
from openpilot.selfdrive.ui.bp.onroad.lead_readout_bp import LeadReadout


def _texture(texture_id: int, width: int = 64, height: int = 64) -> rl.Texture:
  texture = rl.Texture()
  texture.id = texture_id
  texture.width = width
  texture.height = height
  return texture


class TestChevronMetricsBP(unittest.TestCase):
  def _render_overlay(self, scale: float, is_radar: bool, inverted: bool, *, lead_x: float = 960.0,
                      label_widths: tuple[int, int, int] = (100, 100, 100), screen_x: int = 0):
    renderer = ChevronMetricsBP.__new__(ChevronMetricsBP)
    renderer.tag_boxes = None
    renderer._readouts = [LeadReadout(), LeadReadout()]
    renderer._font = rl.Font()
    renderer._lead_status_alpha = 1.0
    renderer.tag_boxes = None
    renderer.ford_overlay_enabled = True
    renderer.overlay_scale = scale
    renderer.lead_is_radar = [is_radar, False]
    renderer._inverted_mode = False
    renderer._radar_source_icon = _texture(11, 128, 128)
    renderer._vision_source_icon = _texture(12, 128, 128)

    triangle_calls = []
    texture_calls = []
    box_calls = []

    def capture_triangle(points, count, color):
      triangle_calls.append(list(points[:count]))

    def capture_texture(texture, source, dest, origin, rotation, tint):
      texture_calls.append((texture, source, dest, rotation))

    lead_vehicle = SimpleNamespace(
      chevron=[(lead_x - 110, 600.0), (lead_x, 550.0), (lead_x + 110, 600.0)],
      glow=[],
    )
    radar_state = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=25.0 if inverted else 60.0, vRel=0.0),
                                  leadTwo=None)
    sm = {"carState": SimpleNamespace(vEgo=20.0)}

    with (mock.patch("openpilot.selfdrive.ui.bp.onroad.chevron_metrics_bp.measure_text_cached",
                     side_effect=[rl.Vector2(width * scale, 60 * scale) for width in label_widths]),
          mock.patch.object(rl, "draw_rectangle_rounded", side_effect=lambda rect, *_: box_calls.append(rect)),
          mock.patch.object(rl, "draw_rectangle_rounded_lines_ex"),
          mock.patch.object(rl, "draw_text_ex"),
          mock.patch.object(rl, "draw_triangle_fan", side_effect=capture_triangle),
          mock.patch.object(rl, "draw_line_ex"),
          mock.patch.object(rl, "draw_circle_v"),
          mock.patch.object(rl, "draw_texture_pro", side_effect=capture_texture)):
      renderer.draw_lead_status(sm, radar_state, rl.Rectangle(screen_x, 0, 1920, 1080), [lead_vehicle])

    return renderer, triangle_calls, texture_calls, box_calls

  def test_source_icons_request_large_overlay_texture_size(self):
    with (mock.patch("openpilot.selfdrive.ui.bp.onroad.chevron_metrics_bp.ChevronMetrics.__init__", return_value=None),
          mock.patch("openpilot.selfdrive.ui.bp.onroad.chevron_metrics_bp.Params"),
          mock.patch("openpilot.selfdrive.ui.bp.onroad.chevron_metrics_bp.gui_app.texture", side_effect=[_texture(11), _texture(12)]) as texture):
      ChevronMetricsBP()

    self.assertEqual(texture.call_args_list, [
      mock.call("../../../bluepilot/assets/images/img_radar.png", 128, 128),
      mock.call("../../../bluepilot/assets/images/img_vision.png", 128, 128),
    ])

  def test_radar_and_vision_glyph_geometry_is_pinned_for_every_overlay_layout(self):
    expected_icon_size = {0.6: 45.6, 1.0: 76.8, 1.5: 115.2}
    for scale in (0.6, 1.0, 1.5):
      for is_radar in (False, True):
        for inverted in (False, True):
          with self.subTest(scale=scale, is_radar=is_radar, inverted=inverted):
            renderer, triangle_calls, texture_calls, box_calls = self._render_overlay(scale, is_radar, inverted)

            self.assertEqual(len(triangle_calls), 1)
            apex, base_a, base_b = triangle_calls[0]
            winding = ((base_a.x - apex.x) * (base_b.y - apex.y) -
                       (base_a.y - apex.y) * (base_b.x - apex.x))
            self.assertLess(winding, 0)
            self.assertNotEqual(base_a.x, base_b.x)

            self.assertEqual(len(texture_calls), 1)
            texture, source, dest, rotation = texture_calls[0]
            self.assertEqual(texture.id, renderer._radar_source_icon.id if is_radar else renderer._vision_source_icon.id)
            self.assertEqual((source.width, source.height), (128, 128))
            self.assertAlmostEqual(dest.width, expected_icon_size[scale], places=4)
            self.assertAlmostEqual(dest.height, expected_icon_size[scale], places=4)
            self.assertEqual(rotation, 90 if is_radar else 0)

            chevron_h = max(72, int(128 * scale))
            expected_box_y = 350 if inverted else 550 + chevron_h
            self.assertEqual(len(box_calls), 3)
            self.assertTrue(all(box.y == expected_box_y for box in box_calls))
            self.assertTrue(all(0 <= box.y and box.y + box.height <= 1080 for box in box_calls))

  def test_far_lead_glyph_stays_centered_when_metric_label_widths_differ(self):
    for scale in (0.6, 1.0, 1.5):
      for is_radar in (False, True):
        for label_widths in ((160, 120, 80), (80, 120, 160)):
          with self.subTest(scale=scale, is_radar=is_radar, label_widths=label_widths):
            _, (triangle,), (texture,), boxes = self._render_overlay(
              scale, is_radar, inverted=False, lead_x=700, label_widths=label_widths,
            )
            self.assertAlmostEqual(triangle[0].x, 700, delta=1)
            self.assertAlmostEqual(texture[2].x, 700, delta=1)
            self.assertAlmostEqual(boxes[1].x + boxes[1].width / 2, 700, delta=1)

  def test_far_lead_boxes_fit_inside_the_camera_view_at_either_edge(self):
    for lead_x, side in ((40, "left"), (1940, "right")):
      with self.subTest(side=side):
        _, (triangle,), (texture,), boxes = self._render_overlay(
          1.5, is_radar=False, inverted=False, lead_x=lead_x, label_widths=(160, 120, 80), screen_x=30,
        )
        self.assertGreaterEqual(boxes[0].x, 50)
        self.assertLessEqual(boxes[-1].x + boxes[-1].width, 1930)
        if side == "left":
          self.assertAlmostEqual(boxes[0].x, 50, delta=1)
        else:
          self.assertAlmostEqual(boxes[-1].x + boxes[-1].width, 1930, delta=1)
        self.assertAlmostEqual(triangle[0].x, boxes[1].x + boxes[1].width / 2)
        self.assertAlmostEqual(texture[2].x, triangle[0].x)

  def test_close_lead_is_centered_in_the_camera_view_not_the_screen(self):
    # the camera view starts right of the border, and right of the sidebar when it is open
    for screen_x in (0, 30, 330):
      with self.subTest(screen_x=screen_x):
        _, (triangle,), (texture,), _ = self._render_overlay(
          1.0, is_radar=False, inverted=True, lead_x=700, screen_x=screen_x,
        )
        self.assertEqual(triangle[0].x, screen_x + 960)
        self.assertEqual(texture[2].x, screen_x + 960)


if __name__ == "__main__":
  unittest.main()
