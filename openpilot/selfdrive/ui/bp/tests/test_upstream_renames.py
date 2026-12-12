"""BluePilot code that follows upstream renames inside functions, where an import test can't see it."""
import unittest
from unittest import mock

from openpilot.cereal.visionipc import VisionStreamType
from openpilot.selfdrive.ui.ui_state import ui_state


class TestUpstreamRenames(unittest.TestCase):
  def test_hide_camera_view_never_hides_the_cabin_camera(self):
    from openpilot.selfdrive.ui.bp.onroad.cameraview_bp import CameraViewBP
    from openpilot.selfdrive.ui.bp.mici.onroad.cameraview_bp import MiciCameraViewBP
    for cls in (CameraViewBP, MiciCameraViewBP):
      view = cls.__new__(cls)  # no window: skip the GL setup in __init__
      view.close = lambda: None  # and the GL teardown in __del__
      view._bp_hide_camera_view = True
      view._bp_rad_racer_theme = False
      with self.subTest(view=cls.__name__), mock.patch.object(ui_state, "is_onroad", return_value=True):
        view._stream_type = VisionStreamType.VISION_STREAM_CABIN
        self.assertFalse(view._should_hide_camera_view())
        view._stream_type = VisionStreamType.VISION_STREAM_WIDE_ROAD
        self.assertTrue(view._should_hide_camera_view())


if __name__ == "__main__":
  unittest.main()
