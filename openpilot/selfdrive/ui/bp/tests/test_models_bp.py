"""The comma four's Camera Offset control (bp/mici/layouts/models_bp.py): same param and range as the comma 3X."""
import unittest

from openpilot.common.params import Params
from openpilot.selfdrive.ui.bp.mici.layouts import models_bp


class TestCameraOffset(unittest.TestCase):
  def test_param_and_range_match_the_comma_3x(self):
    # the comma 3X: option_item_sp("CameraOffset", -35, 35, float scaling) = -0.35..0.35 m; sunnylink the same
    self.assertEqual(models_bp.CAMERA_OFFSET_PARAM, "CameraOffset")
    self.assertEqual(models_bp.CAMERA_OFFSET_RANGE, (-0.35, 0.35))
    self.assertEqual(models_bp.CAMERA_OFFSET_STEP, 0.01)
    Params().check_key(models_bp.CAMERA_OFFSET_PARAM)

  def test_format(self):
    self.assertEqual(models_bp.format_camera_offset(0.0), "0.00 m")
    self.assertEqual(models_bp.format_camera_offset(-0.0000001), "0.00 m")
    self.assertEqual(models_bp.format_camera_offset(0.05), "0.05 m left")
    self.assertEqual(models_bp.format_camera_offset(-0.12), "0.12 m right")
    self.assertEqual(models_bp.format_camera_offset(0.35), "0.35 m left")

  def test_speed_delay_param_registered(self):
    self.assertEqual(models_bp.SPEED_DELAY_PARAM, "BPSpeedDelay")
    Params().check_key(models_bp.SPEED_DELAY_PARAM)


if __name__ == "__main__":
  unittest.main()
