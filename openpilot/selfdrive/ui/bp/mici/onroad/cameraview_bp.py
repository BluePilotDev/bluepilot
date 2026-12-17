import numpy as np
import raylib_nb as rl

from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.params import Params
from openpilot.selfdrive.ui.mici.onroad.cameraview import CameraView as MiciCameraView
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
# BluePilot: unified theme selector (BPThemePack param)
from openpilot.selfdrive.ui.bp.lib import theme_pack

# BPRoadCameraColor index -> road camera saturation while engaged (index 0 is stock)
ROAD_SATURATIONS = (0.2, 0.4, 0.6, 0.8, 1.0)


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
    self._bp_road_saturation = self._read_road_saturation()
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
    self._bp_road_saturation = self._read_road_saturation()

  def _read_road_saturation(self) -> float:
    index = self._bp_camera_params.get("BPRoadCameraColor") or 0
    return ROAD_SATURATIONS[min(max(index, 0), len(ROAD_SATURATIONS) - 1)]

  def _frame_color(self) -> tuple[np.ndarray, float]:
    curve, saturation = super()._frame_color()
    if self._stream_type != VisionStreamType.VISION_STREAM_CABIN and ui_state.status != UIStatus.DISENGAGED:
      saturation = self._bp_road_saturation
    return curve, saturation

  def _should_hide_camera_view(self) -> bool:
    return (
      (self._bp_hide_camera_view or self._bp_rad_racer_theme or self._bp_dashboard_theme) and
      ui_state.is_onroad() and
      self._stream_type != VisionStreamType.VISION_STREAM_CABIN
    )

  def _render(self, rect: rl.Rectangle):
    MiciCameraView._render(self, rect)

    # BluePilot: upstream draws the frame inside _render now (no _render_egl/_render_textures to skip), so paint over it.
    # ponytail: the frame is still converted while hidden, the same CPU cost as showing it
    if self._should_hide_camera_view():
      self._calc_frame_matrix(rect)
      rl.draw_rectangle_rec(rect, rl.BLACK)

  def _draw_placeholder(self, rect: rl.Rectangle):
    if self._should_hide_camera_view():
      rl.draw_rectangle_rec(rect, rl.BLACK)
    else:
      super()._draw_placeholder(rect)
