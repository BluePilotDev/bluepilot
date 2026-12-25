from contextlib import contextmanager

import raylib_nb as rl

from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.params import Params
from openpilot.selfdrive.ui.onroad.cameraview import CameraView as TiciCameraView
from openpilot.selfdrive.ui.ui_state import ui_state
# BluePilot: unified theme selector (BPThemePack param)
from openpilot.selfdrive.ui.bp.lib import theme_pack


@contextmanager
def frame_conversion_skipped():
  """Upstream's _render receives, converts and draws the camera frame in one go. Converting is about a quarter of the onroad
  UI's CPU, wasted on a hidden camera (#837), so the convert call does nothing in here; receiving and switching streams go on."""
  convert = rl.cpu.nv12
  rl.cpu.nv12 = lambda *args: None  # ty: ignore[invalid-assignment]  # stands in for the native call
  try:
    yield
  finally:
    rl.cpu.nv12 = convert


class CameraViewBP(TiciCameraView):
  """BluePilot camera view overrides."""

  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    self._bp_camera_params = Params()
    self._bp_hide_camera_view = self._bp_camera_params.get_bool("BPHideCameraView")
    self._bp_rad_racer_theme = theme_pack.rad_racer_active(self._bp_camera_params)
    self._bp_camera_param_counter = 0

  def _update_state(self):
    super()._update_state()
    self._bp_camera_param_counter += 1
    if self._bp_camera_param_counter >= 60:
      self._bp_camera_param_counter = 0
      self._bp_hide_camera_view = self._bp_camera_params.get_bool("BPHideCameraView")
      self._bp_rad_racer_theme = theme_pack.rad_racer_active(self._bp_camera_params)

  def _should_hide_camera_view(self) -> bool:
    return (
      (self._bp_hide_camera_view or self._bp_rad_racer_theme) and
      ui_state.is_onroad() and
      self._stream_type != VisionStreamType.VISION_STREAM_CABIN
    )

  def _render(self, rect: rl.Rectangle):
    if not self._should_hide_camera_view():
      TiciCameraView._render(self, rect)
      return

    with frame_conversion_skipped():
      TiciCameraView._render(self, rect)
    self._new_frame = True  # not converted yet: the first frame shown again must be, even if no newer one has come in
    self._calc_frame_matrix(rect)  # the road views set the model's transform here, also when no frame has come yet

  def _draw_placeholder(self, rect: rl.Rectangle):
    if self._should_hide_camera_view():
      rl.draw_rectangle_rec(rect, rl.BLACK)
    else:
      super()._draw_placeholder(rect)
