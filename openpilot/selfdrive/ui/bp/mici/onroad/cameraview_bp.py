import raylib_nb as rl

from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.params import Params
from openpilot.selfdrive.ui.mici.onroad.cameraview import CameraView as MiciCameraView
from openpilot.selfdrive.ui.ui_state import ui_state
# BluePilot: unified theme selector (BPThemePack param)
from openpilot.selfdrive.ui.bp.lib import theme_pack
from openpilot.selfdrive.ui.bp.onroad.cameraview_bp import frame_conversion_skipped


class MiciCameraViewBP(MiciCameraView):
  """BluePilot MICI camera view overrides."""

  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    self._bp_camera_params = Params()
    self._bp_hide_camera_view = self._bp_camera_params.get_bool("BPHideCameraView")
    # BluePilot: Rad Racer theme draws its own scene over a black sky (mirrors TICI)
    self._bp_rad_racer_theme = theme_pack.rad_racer_active(self._bp_camera_params)
    # BluePilot: the Dashboard theme draws an instrument panel instead of the camera
    self._bp_dashboard_theme = theme_pack.dashboard_active(self._bp_camera_params)
    self._bp_camera_param_counter = 0

  def _update_state(self):
    super()._update_state()
    self._bp_camera_param_counter += 1
    if self._bp_camera_param_counter >= 60:
      self._bp_camera_param_counter = 0
      self._refresh_bp_params()

  def _refresh_bp_params(self):
    """Rereads the cached settings, every 60 frames. Subclasses add theirs and call super()."""
    self._bp_hide_camera_view = self._bp_camera_params.get_bool("BPHideCameraView")
    self._bp_rad_racer_theme = theme_pack.rad_racer_active(self._bp_camera_params)
    self._bp_dashboard_theme = theme_pack.dashboard_active(self._bp_camera_params)

  def _should_hide_camera_view(self) -> bool:
    return (
      (self._bp_hide_camera_view or self._bp_rad_racer_theme or self._bp_dashboard_theme) and
      ui_state.is_onroad() and
      self._stream_type != VisionStreamType.VISION_STREAM_CABIN
    )

  def _render(self, rect: rl.Rectangle):
    if not self._should_hide_camera_view():
      MiciCameraView._render(self, rect)
      return

    with frame_conversion_skipped():
      MiciCameraView._render(self, rect)
    self._new_frame = True  # not converted yet: the first frame shown again must be, even if no newer one has come in
    self._calc_frame_matrix(rect)  # the road views set the model's transform here, also when no frame has come yet

  def _draw_placeholder(self, rect: rl.Rectangle):
    if self._should_hide_camera_view():
      rl.draw_rectangle_rec(rect, rl.BLACK)
    else:
      super()._draw_placeholder(rect)
