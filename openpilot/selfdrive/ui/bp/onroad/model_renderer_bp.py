import time

import numpy as np
import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params, UnknownKeyName
from openpilot.selfdrive.ui.onroad.model_renderer import ModelRenderer, LeadVehicle, CLIP_MARGIN, MIN_DRAW_DISTANCE, MAX_DRAW_DISTANCE
from openpilot.selfdrive.ui.bp.onroad.chevron_metrics_bp import ChevronMetricsBP
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.polygon import draw_polygon, Gradient
# BluePilot: rainbow path kept in a BP module (CPU gradient since upstream removed shaders)
from openpilot.bluepilot.ui.lib.bp_shaders import draw_rainbow_polygon
from openpilot.selfdrive.ui.bp.lib.ui_debug_logger import bp_ui_log
# BluePilot: seasonal theme packs (colors.json overrides for road colors)
from openpilot.selfdrive.ui.bp.lib import theme_pack
from openpilot.selfdrive.ui.bp.onroad.radar_tracks_bp import draw_tracks
from openpilot.selfdrive.ui.bp.lib.model_path_color_bp import (
  PARAM_KEY as MODEL_PATH_COLOR_PARAM,
  model_path_color_rgb,
  model_path_gradient,
  normalize_model_path_color,
)

# BluePilot: Lane line colors by status (upstream removed LANE_LINE_COLORS dict)
LANE_LINE_COLORS_BP = {
  UIStatus.DISENGAGED: rl.Color(0, 0, 0, 255),
  UIStatus.ENGAGED: rl.Color(0, 255, 80, 255),
  UIStatus.OVERRIDE: rl.Color(145, 155, 149, 255),
}

# BluePilot: Radar/vision lead indicator colors
LEAD_RADAR_GLOW = rl.Color(0, 134, 233, 255)
LEAD_RADAR_CHEVRON_BASE = rl.Color(0, 100, 200, 255)
LEAD_VISION_GLOW = rl.Color(218, 202, 37, 255)
LEAD_VISION_CHEVRON_BASE = rl.Color(201, 34, 49, 255)
LEAD_LATERAL_SMOOTHING_S = 0.5
VISION_OVERLAY_LATERAL_SMOOTHING_S = 0.2

# BluePilot: Overlay size scale factors (Small=0, Medium=1, Large=2)
OVERLAY_SCALE_FACTORS = {0: 0.6, 1: 1.0, 2: 1.5}
LANE_CHANGE_NEAR_X = 2.0  # m: where the minimal view's lane change ribbon starts
CAMERA_LANE_CHANGE_ANCHOR = 0.985  # fraction down the camera viewport, just inside the bottom edge
FRAME_DT_MAX = 0.15       # s: a longer gap (a pause, the first frame onroad) moves the animations on by this at most
LANE_LINE_WIDTH = 0.05
MINIMAL_VIEW_LANE_LINE_WIDTH = 0.075
MINIMAL_VIEW_OUTER_LANE_LINE_WIDTH = 0.09
ROAD_EDGE_WIDTH = 0.05
MINIMAL_VIEW_ROAD_EDGE_WIDTH = 0.075
MINIMAL_VIEW_NEUTRAL_LANE_COLOR = rl.Color(185, 205, 225, 255)

# BluePilot: Rad Racer 8-bit theme road styling
# BluePilot: Rad Racer road constants + drawing methods moved to rad_racer_road.py so the
# comma four (MICI) renderer can share them; values unchanged.
from openpilot.selfdrive.ui.bp.onroad.lane_change_bp import LaneChangeOverlay, Ribbon, draw_ribbons
from openpilot.selfdrive.ui.bp.onroad.lane_shift_bp import LaneShiftIndicator
from openpilot.selfdrive.ui.bp.onroad.rad_racer_road import (
  RadRacerRoadMixin, RAD_RACER_ROAD_EDGE_WIDTH, RAD_RACER_DASH_LEN_M, RAD_RACER_GAP_LEN_M,
)
from openpilot.selfdrive.ui.bp.onroad.lead_readout_bp import JUMP_FRAC, JUMP_M
from openpilot.selfdrive.ui.bp.onroad.lead_tag_bp import LeadBox
from openpilot.selfdrive.ui.bp.onroad.map_roads_bp import MapRoads
from openpilot.selfdrive.ui.bp.onroad.scenic_sky import SKY_AUTO, SkyClock
from openpilot.selfdrive.ui.bp.onroad.rendered_world import (
  PATH_HALF_W,
  DRIVING_SCENE_SCENIC, DRIVING_SCENES_DRAWN, migrate_scenic_scene, RenderedWorld, SceneLead, SceneModel, SceneOptions,
)


def chevron_box(glow) -> LeadBox:
  xs, ys = zip(*glow, strict=True)
  return LeadBox(min(xs), min(ys), max(xs), max(ys))


class ModelRendererBP(RadRacerRoadMixin, ModelRenderer):
  """BluePilot ModelRenderer with enhanced lane lines, path smoothing, and radar overlay."""
  chevron_metrics: ChevronMetricsBP

  def __init__(self):
    super().__init__()
    self._bp_params = Params()
    self._rainbow_v = 1.0

    # BluePilot: Replace SP chevron metrics with BP version (horizontal boxed layout)
    self.chevron_metrics = ChevronMetricsBP()

    # Path smoothing: store previous smoothed path for temporal damping
    self._previous_path_projected_points = np.empty((0, 2), dtype=np.float32)
    self._path_smoothing_damping = 0.3

    # BluePilot: Track whether each lead is radar-sourced
    self._lead_is_radar = [False, False]

    # BluePilot: Overlay size scale factor (read from param periodically)
    self._overlay_scale = 1.0

    # BluePilot: Cache params to avoid per-frame disk I/O (refreshed in existing 60-frame block)
    self.ford_overlay_enabled = self._bp_params.get_bool("FordPrefShowRadarLeadOverlay")
    self._show_radar_tracks = self._bp_params.get_bool("BPShowRadarTracks")
    self._overlay_tag = self._read_overlay_tag()
    self._disable_lane_line_status_color = self._bp_params.get_bool("BPDisableLaneLineStatusColor")
    self._hide_camera_view = self._bp_params.get_bool("BPHideCameraView")
    self._rainbow_lane_lines = self._bp_params.get_bool("BPRainbowLines")
    # BluePilot: Rad Racer 8-bit theme (green game road, dash scroll animation state)
    self._rad_racer = theme_pack.rad_racer_active(self._bp_params)
    self._dash_phase = 0.0
    self._transform_dirty = True
    # BluePilot: seasonal theme pack (None when disabled)
    self._theme_pack = theme_pack.get_active_pack(force=True)
    # BluePilot: BP 6.0 model-path color selector, including literal #RRGGBB values.
    self._model_path_color = normalize_model_path_color(self._bp_params.get(MODEL_PATH_COLOR_PARAM, return_default=True))
    self._custom_path_gradient = model_path_gradient(self._model_path_color)
    # BluePilot: rendered world, the drawn road scene for the Minimal Driving View (BPDrivingScene)
    self._rendered_world = RenderedWorld()
    self._map_roads = MapRoads()
    self.map_status: str | None = None   # why no map roads show, this frame
    self._sky = SkyClock(self._bp_params)
    self._scene_sky = SKY_AUTO
    self._path_half_w = PATH_HALF_W
    self._driving_scene = 0
    self._scene_opts = SceneOptions()
    self._scene_model = SceneModel()
    migrate_scenic_scene(self._bp_params)
    self._read_scene_params()
    self._lane_change = LaneChangeOverlay()
    self._lane_change_anim = self._bp_params.get_bool("BPLaneChangeAnimation")
    self._lane_shift = LaneShiftIndicator(self._bp_params)  # Move Over for Trucks' ribbon (BPShowLaneShift)

    # BluePilot: Lead position smoothing filters to reduce radar jitter
    dt = 1 / gui_app.target_fps
    self._lead_d_filters = [FirstOrderFilter(0, 0.4, dt, initialized=False),
                            FirstOrderFilter(0, 0.4, dt, initialized=False)]
    self._lead_y_filters = [FirstOrderFilter(0, LEAD_LATERAL_SMOOTHING_S, dt, initialized=False),
                            FirstOrderFilter(0, LEAD_LATERAL_SMOOTHING_S, dt, initialized=False)]
    self._lead_v_filters = [FirstOrderFilter(0, 0.3, dt, initialized=False),
                            FirstOrderFilter(0, 0.3, dt, initialized=False)]
    self._lead_was_active = [False, False]

  def prepare_projection(self, rect: rl.Rectangle) -> None:
    """Set clip region so _map_to_screen works before render().

    Rad Racer draws skyline/signs behind the road and calls _map_to_screen during
    that background pass, before model_renderer.render() initializes the clip rect.
    """
    self._clip_region = rl.Rectangle(
      rect.x - CLIP_MARGIN, rect.y - CLIP_MARGIN, rect.width + 2 * CLIP_MARGIN, rect.height + 2 * CLIP_MARGIN
    )

  def _refresh_bp_params(self) -> None:
    """Refresh cached BluePilot params and invalidate model geometry when visual widths change."""
    hide_camera_view = self._bp_params.get_bool("BPHideCameraView")
    if hide_camera_view != self._hide_camera_view:
      self._transform_dirty = True
    self._hide_camera_view = hide_camera_view

    rad_racer = theme_pack.rad_racer_active(self._bp_params)
    if rad_racer != self._rad_racer:
      self._transform_dirty = True
    self._rad_racer = rad_racer

    self.ford_overlay_enabled = self._bp_params.get_bool("FordPrefShowRadarLeadOverlay")
    self._show_radar_tracks = self._bp_params.get_bool("BPShowRadarTracks")
    self._overlay_tag = self._read_overlay_tag()
    self._disable_lane_line_status_color = self._bp_params.get_bool("BPDisableLaneLineStatusColor")
    self._rainbow_lane_lines = self._bp_params.get_bool("BPRainbowLines")
    self._lane_change_anim = self._bp_params.get_bool("BPLaneChangeAnimation")
    new_pack = theme_pack.get_active_pack()
    if (new_pack is None) != (self._theme_pack is None):
      self._transform_dirty = True  # themed lane widths differ; re-project on toggle
    self._theme_pack = new_pack
    model_path_color = normalize_model_path_color(self._bp_params.get(MODEL_PATH_COLOR_PARAM, return_default=True))
    if model_path_color != self._model_path_color:
      self._model_path_color = model_path_color
      self._custom_path_gradient = model_path_gradient(self._model_path_color)
    was_rendered = self.rendered_world_active
    self._read_scene_params()
    if self.rendered_world_active != was_rendered:
      self._transform_dirty = True  # lead anchors move between the camera projection and the chase camera

  def _read_scene_params(self) -> None:
    try:
      self._driving_scene = int(self._bp_params.get("BPDrivingScene", return_default=True) or 0)
    except (TypeError, ValueError):
      self._driving_scene = 0
    def flag(key: str) -> bool:  # unset reads as the declared default (two of these default on)
      return bool(self._bp_params.get(key, return_default=True))

    self._scene_opts = SceneOptions(
      road_motion=flag("BPSceneRoadMotion"),
      dashed_lines=flag("BPSceneDashedLines"),
      lead_vehicle=flag("BPSceneLeadVehicle"),
      ground=flag("BPSceneGround"),
      map_roads=flag("BPSceneMapRoads"),
      scenery=flag("BPSceneScenery") or self._driving_scene == DRIVING_SCENE_SCENIC,
    )
    try:
      self._scene_sky = int(self._bp_params.get("BPSceneSky", return_default=True) or 0)
    except (TypeError, ValueError):
      self._scene_sky = SKY_AUTO

  @property
  def rendered_world_active(self) -> bool:
    """The rendered world replaces the plain Minimal Driving View; Rad Racer, a road of its own, wins over it."""
    return self._hide_camera_view and self._driving_scene in DRIVING_SCENES_DRAWN and not self._rad_racer

  def _read_overlay_tag(self) -> bool:
    try:
      return self._bp_params.get("FordPrefRadarOverlayStyle", return_default=True) == 1
    except UnknownKeyName:
      return False

  @property
  def overlay_tag_active(self) -> bool:
    return self.ford_overlay_enabled and self._overlay_tag and not self.rendered_world_active

  def _render(self, rect: rl.Rectangle):
    sm = ui_state.sm

    if ui_state.rainbow_path or self._rainbow_lane_lines:
      self._rainbow_v = np.clip(sm['carState'].vEgo, 2.5, 35) / 30

    if (sm.recv_frame["extrinsicsCalibration"] < ui_state._started_frame or
        sm.recv_frame["modelV2"] < ui_state._started_frame):
      bp_ui_log.visibility("ModelRenderer", False, reason=f"stale calib={sm.recv_frame['extrinsicsCalibration']} model={sm.recv_frame['modelV2']} " +
                                                          f"started={ui_state._started_frame}")
      return

    bp_ui_log.state("ModelRenderer", "render_active", True)

    self._clip_region = rl.Rectangle(
      rect.x - CLIP_MARGIN, rect.y - CLIP_MARGIN, rect.width + 2 * CLIP_MARGIN, rect.height + 2 * CLIP_MARGIN
    )

    live_calib = sm['extrinsicsCalibration']
    from openpilot.selfdrive.locationd.calibrationd import HEIGHT_INIT
    self._path_offset_z = live_calib.height[0] if live_calib.height else HEIGHT_INIT[0]

    if self._counter % 60 == 0:
      self._camera_offset = ui_state.params.get("CameraOffset", return_default=True) if ui_state.active_bundle else 0.0
      try:
        size_val = int(self._bp_params.get("FordPrefRadarOverlaySize", return_default=True))
      except (TypeError, ValueError):
        size_val = 1
      self._overlay_scale = OVERLAY_SCALE_FACTORS.get(size_val, 1.0)
      # BluePilot: Refresh cached params (avoids per-frame disk I/O)
      self._refresh_bp_params()
    self._counter += 1
    self._path_half_width = self._get_path_half_width()

    model = sm['modelV2']
    radar_state = sm['radarState'] if sm.valid['radarState'] else None
    lead_one = radar_state.leadOne if radar_state else None

    # BluePilot: Ford radar overlay feature - show leads even without longitudinal control
    render_lead_indicator = (ui_state.has_longitudinal_control or self.ford_overlay_enabled) and radar_state is not None
    bp_ui_log.state("ModelRenderer", "render_lead", render_lead_indicator)
    rendered_world = self.rendered_world_active
    self.map_status = None  # set below while the rendered world draws; the HUD shows it
    # BluePilot: the rendered world draws the lead as a car whenever its lead vehicle option is on
    track_leads = render_lead_indicator or (rendered_world and self._scene_opts.lead_vehicle and radar_state is not None)

    model_updated = sm.updated['modelV2']
    if model_updated or sm.updated['radarState'] or self._transform_dirty:
      if model_updated:
        self._update_raw_points(model)

      path_x_array = self._path.raw_points[:, 0]
      if path_x_array.size == 0:
        return

      self._update_model(lead_one, path_x_array)
      if track_leads:
        self._update_leads(radar_state, path_x_array)
        # BluePilot: Track radar vs vision status for lead coloring
        self._update_lead_radar_status(radar_state)
      if rendered_world:
        self._update_scene_model(path_x_array)

      self._transform_dirty = False

    # BluePilot: Advance dash scroll animation for the Rad Racer road
    if self._rad_racer:
      v_ego = sm['carState'].vEgo if sm.valid['carState'] else 0.0
      period = RAD_RACER_DASH_LEN_M + RAD_RACER_GAP_LEN_M
      self._dash_phase = (self._dash_phase + max(0.0, v_ego) / gui_app.target_fps) % period

    lane_change = self._update_lane_change(sm, model_updated)
    self._lane_shift.update(sm, ui_state._started_frame)
    lane_shift = self._lane_shift if self._lane_shift.visible and not self._rad_racer else None
    if rendered_world:
      # BluePilot: the rendered world draws the road, lines, path and leads itself
      v_ego = sm['carState'].vEgo if sm.valid['carState'] else 0.0
      yaw_rate = float(model.orientationRate.z[0]) if len(model.orientationRate.z) else 0.0
      self._rendered_world.advance(v_ego, self._frame_dt(), self._scene_opts.road_motion, yaw_rate)
      if self._scene_opts.scenery:
        self._sky.update(sm, ui_state.light_sensor)
        self._rendered_world.palette = self._sky.palette(self._scene_sky)
      self._update_map_roads(v_ego, yaw_rate)
      self._rendered_world.draw(self._rect, self._scene_model, self._scene_leads(radar_state), self._scene_opts,
                                self._paint_scene_path, self._path_half_w, lane_change=lane_change, lane_shift=lane_shift)
      # why no map roads show: the HUD draws it in the road name's place (HudRendererBP)
      self.map_status = self._map_roads.status if self._scene_opts.map_roads else None
    else:
      if self._map_roads.active:
        self._stop_map_roads()
      self._draw_lane_lines()
      lane_change_shapes = self._lane_change_shapes(lane_change) if lane_change is not None else []
      if lane_change_shapes:
        self._draw_lane_change([s for s in lane_change_shapes if not s.over_path])
      self._draw_path()
      if lane_change_shapes:  # the curve over the path
        self._draw_lane_change([s for s in lane_change_shapes if s.over_path])
      if lane_shift is not None:
        self._draw_lane_shift(lane_shift, lead_one)
      self.blendful.draw(self._rect)  # sunnypilot's lane-center line, as upstream's _render draws it

    if self._show_radar_tracks and not self._rad_racer:
      draw_tracks(self, ui_state, world=self._rendered_world if rendered_world else None,
                  hide_close_second=not rendered_world and self.ford_overlay_enabled and not self.overlay_tag_active)

    # BluePilot: In Rad Racer theme, leads are drawn as sprites by RadRacerTheme
    if render_lead_indicator and radar_state and not self._rad_racer:
      if not rendered_world:
        self._draw_lead_indicator()
      # BluePilot: Pass radar/overlay state to BP chevron metrics for boxed layout
      self.chevron_metrics.ford_overlay_enabled = self.ford_overlay_enabled
      self.chevron_metrics.lead_is_radar = self._lead_is_radar
      self.chevron_metrics.overlay_scale = self._overlay_scale
      if rendered_world and self.ford_overlay_enabled:
        primary = self._rendered_lead_box(radar_state.leadOne)
        self.chevron_metrics.tag_boxes = [primary, None]
      elif self.overlay_tag_active:
        self.chevron_metrics.tag_boxes = [chevron_box(lead.glow) if lead.glow else None for lead in self._lead_vehicles]
      else:
        self.chevron_metrics.tag_boxes = None
      self.chevron_metrics.draw_lead_status(sm, radar_state, self._rect, self._lead_vehicles)

  @staticmethod
  def _frame_dt() -> float:
    """s since the last frame, for the rendered world, map roads and lane change animation: the real time, so they
    keep pace with the car when a frame comes late instead of slowing for it, which shows as a stutter. Within
    FRAME_DT_MAX; the nominal frame time before raylib has measured one."""
    dt = rl.get_frame_time()
    return min(float(dt), FRAME_DT_MAX) if dt > 0 else 1 / gui_app.target_fps

  def _update_map_roads(self, v_ego: float, yaw_rate: float = 0.0) -> None:
    """The rendered world's side roads, while its map roads setting is on; the socket closes when it goes off."""
    if self._scene_opts.map_roads:
      self._rendered_world.side_roads = self._map_roads.update(v_ego, self._frame_dt(), time.monotonic(), yaw_rate)
      self._rendered_world.map_road = self._map_roads.road
    elif self._map_roads.active:
      self._stop_map_roads()

  def _stop_map_roads(self) -> None:
    self._map_roads.stop()
    self._rendered_world.side_roads = []
    self._rendered_world.map_road = None

  def _update_scene_model(self, path_x_array) -> None:
    """The model lines the rendered world draws (x forward, y right, camera offset applied)."""
    self._scene_model = SceneModel(
      lane_lines=[ln.raw_points[:, :2] for ln in self._lane_lines],
      lane_line_probs=self._lane_line_probs,
      road_edges=[re.raw_points[:, :2] for re in self._road_edges],
      path=self._path.raw_points,
      path_max_x=float(np.clip(path_x_array[-1], MIN_DRAW_DISTANCE, MAX_DRAW_DISTANCE)),
      edge_std=float(np.max(self._road_edge_stds)) if len(self._road_edge_stds) else 0.0,
      has_both_edge_stds=len(self._road_edge_stds) == 2,
    )

  def _get_path_half_width(self) -> float:
    # BluePilot: keep the width the camera view's path was given, for the rendered world's path
    self._path_half_w = super()._get_path_half_width()
    return self._path_half_w

  def _paint_scene_path(self, ribbon: np.ndarray, ribbon_x: np.ndarray) -> None:
    """Draw the rendered world's path polygon the way the camera view draws its path: the same colors (stock,
    acceleration, theme pack or rainbow), without its status edges. The acceleration colors go by point, so the
    model's acceleration is taken at each of the polygon's distances ahead (ribbon_x): its points are not the
    model's (it starts ahead of you and its end is rounded)."""
    saved, saved_accel = self._path.projected_points, self._acceleration_x
    self._path.projected_points = ribbon
    raw = self._path.raw_points
    n = min(len(raw), len(saved_accel))
    # over the path up to where it first stops heading forward: the ribbon is cut there (forward_path), and past
    # there distance ahead no longer orders the points
    back = np.nonzero(np.diff(raw[:n, 0]) <= 0)[0]
    n = n if len(back) == 0 else int(back[0]) + 1
    if n >= 2:
      self._acceleration_x = np.interp(ribbon_x, raw[:n, 0], saved_accel[:n]).astype(np.float32)
    try:
      self._update_path_gradient()
      self._draw_path(edges=False)  # no bright borders on the rendered road's path
    finally:
      self._path.projected_points, self._acceleration_x = saved, saved_accel

  def _rendered_lead_box(self, primary) -> LeadBox | None:
    if not self._scene_opts.lead_vehicle or not primary or not primary.present or not self._lead_was_active[0]:
      return None
    d_rel = float(self._lead_d_filters[0].x)
    y_right = float(-self._lead_y_filters[0].x + self._camera_offset)
    return self._rendered_world.lead_box(self._rect, d_rel, y_right)

  def _scene_leads(self, radar_state) -> list[SceneLead]:
    """Present leads at their smoothed positions, for the rendered world to draw as cars."""
    if radar_state is None or not self._scene_opts.lead_vehicle:
      return []
    leads = []
    for i, lead_data in enumerate((radar_state.leadOne, radar_state.leadTwo)):
      if lead_data and lead_data.present and self._lead_was_active[i]:
        leads.append(SceneLead(float(self._lead_d_filters[i].x), float(-self._lead_y_filters[i].x + self._camera_offset),
                               self._lead_is_radar[i]))
    return leads

  def _update_lane_change(self, sm, model_updated: bool) -> LaneChangeOverlay | None:
    """Advance the lane change animation; the overlay when it has something to draw this frame, else None."""
    if not self._lane_change_anim or self._rad_racer:
      return None
    meta = sm['modelV2'].meta
    cs = sm['carState']
    lines = [ln.raw_points for ln in self._lane_lines] if model_updated else None
    probs = list(self._lane_line_probs) if model_updated else None
    path = self._path.raw_points if model_updated else None
    v_ego = float(cs.vEgo) if sm.valid['carState'] else 0.0
    self._lane_change.update(meta.laneChangeState, meta.laneChangeDirection, cs.leftBlindspot, cs.rightBlindspot,
                             lines, probs, self._frame_dt(), path=path, v_ego=v_ego)
    return self._lane_change if self._lane_change.visible else None

  def _lane_change_shapes(self, lane_change: LaneChangeOverlay) -> list[Ribbon]:
    path = self._path.raw_points
    if not self._hide_camera_view:
      anchor_y = self._rect.y + CAMERA_LANE_CHANGE_ANCHOR * self._rect.height
      return lane_change.camera_shapes(path, self._project_lane_change, anchor_y)
    start_y = float(np.interp(LANE_CHANGE_NEAR_X, path[:, 0], path[:, 1])) if path.shape[0] >= 2 else 0.0
    return lane_change.shapes(near_x=LANE_CHANGE_NEAR_X, start_y=start_y)

  def _project_lane_change(self, points: np.ndarray) -> np.ndarray:
    clip = self._clip_region
    proj = self._car_space_transform @ points.T
    out = np.full((points.shape[0], 2), np.nan, dtype=np.float32)
    ok = proj[2] > 1e-3
    out[ok] = (proj[:2, ok] / proj[2, ok]).T
    inside = ((out[:, 0] >= clip.x) & (out[:, 0] <= clip.x + clip.width) &
              (out[:, 1] >= clip.y) & (out[:, 1] <= clip.y + clip.height))
    out[~inside] = np.nan
    return out

  def _draw_lane_change(self, shapes: list[Ribbon]) -> None:
    draw_ribbons(self._rect, shapes, self._project_lane_change)

  def _draw_lane_shift(self, lane_shift: LaneShiftIndicator, lead_one) -> None:
    """Move Over for Trucks' ribbon over the camera view's path, at the path's height (as _map_line_to_polygon)."""
    path = self._path.raw_points.copy()
    if path.shape[0] < 2:
      return
    path[:, 2] += self._path_offset_z
    lead_d = float(lead_one.dRel) if lead_one is not None and lead_one.present else None
    lane_shift.draw_ribbons(self._rect, path, self._path_half_width, self._project_lane_change, lead_d=lead_d)

  def _update_lead_radar_status(self, radar_state):
    """Track whether each lead is radar-sourced for coloring."""
    leads = [radar_state.leadOne, radar_state.leadTwo]
    for i, lead_data in enumerate(leads):
      if lead_data and lead_data.present:
        self._lead_is_radar[i] = getattr(lead_data, 'radar', False)
      else:
        self._lead_is_radar[i] = False

  def _update_leads(self, radar_state, path_x_array):
    """Update projected lead positions with visual smoothing."""
    self._lead_vehicles = [LeadVehicle(), LeadVehicle()]
    leads = [radar_state.leadOne, radar_state.leadTwo]

    dt = 1 / gui_app.target_fps
    boxed_overlay = self.ford_overlay_enabled and not self._rad_racer
    for i, lead_data in enumerate(leads):
      if lead_data and lead_data.present:
        # Reset filters when a lead first appears so we don't lerp from stale data, or when it jumps (a cut-in, or
        # the lead changing to another car), so the car is drawn at the new lead at once instead of sliding there
        d_was = self._lead_d_filters[i].x
        if not self._lead_was_active[i] or abs(lead_data.dRel - d_was) > max(JUMP_M, JUMP_FRAC * d_was):
          self._lead_d_filters[i] = FirstOrderFilter(lead_data.dRel, 0.4, dt)
          self._lead_y_filters[i] = FirstOrderFilter(lead_data.yRel, LEAD_LATERAL_SMOOTHING_S, dt)
          self._lead_v_filters[i] = FirstOrderFilter(lead_data.vRel, 0.3, dt)

        # Let vision chevrons follow lateral motion with less lag while retaining radar damping.
        lateral_smoothing = VISION_OVERLAY_LATERAL_SMOOTHING_S if boxed_overlay and not lead_data.radar else LEAD_LATERAL_SMOOTHING_S
        self._lead_y_filters[i].update_alpha(lateral_smoothing)
        d_rel = self._lead_d_filters[i].update(lead_data.dRel)
        y_rel = self._lead_y_filters[i].update(lead_data.yRel)
        v_rel = self._lead_v_filters[i].update(lead_data.vRel)

        idx = self._get_path_length_idx(path_x_array, d_rel)
        z = self._path.raw_points[idx, 2] if idx < len(self._path.raw_points) else 0.0
        if self.rendered_world_active:
          point = self._rendered_world.lead_anchor(self._rect, d_rel, -y_rel + self._camera_offset)
        else:
          point = self._map_to_screen(d_rel, -y_rel + self._camera_offset, z + self._path_offset_z)
        if point:
          self._lead_vehicles[i] = self._update_lead_vehicle(d_rel, v_rel, point, self._rect)

        self._lead_was_active[i] = True
      else:
        self._lead_was_active[i] = False

  def _update_lead_vehicle(self, d_rel, v_rel, point, rect):
    """Override to apply overlay size scale factor to chevron geometry."""
    speed_buff, lead_buff = 10.0, 40.0

    fill_alpha = 0
    if d_rel < lead_buff:
      fill_alpha = 255 * (1.0 - (d_rel / lead_buff))
      if v_rel < 0:
        fill_alpha += 255 * (-1 * (v_rel / speed_buff))
      fill_alpha = min(fill_alpha, 255)

    # Apply overlay scale factor to chevron size
    sz = np.clip((25 * 30) / (d_rel / 3 + 30), 15.0, 30.0) * 2.35 * self._overlay_scale
    x = np.clip(point[0], 0.0, rect.width - sz / 2)
    y = min(point[1], rect.height - sz * 0.6)

    g_xo = sz / 5
    g_yo = sz / 10

    glow = [(x + (sz * 1.35) + g_xo, y + sz + g_yo), (x, y - g_yo), (x - (sz * 1.35) - g_xo, y + sz + g_yo)]
    chevron = [(x + (sz * 1.25), y + sz), (x, y), (x - (sz * 1.25), y + sz)]

    return LeadVehicle(glow=glow, chevron=chevron, fill_alpha=int(fill_alpha))

  def _update_model(self, lead, path_x_array):
    """Update model with doubled lane line width and path smoothing."""
    super()._update_model(lead, path_x_array)

    # BluePilot: Redo lane lines and road edges with enhanced widths.
    max_distance = np.clip(path_x_array[-1], MIN_DRAW_DISTANCE, MAX_DRAW_DISTANCE)
    max_idx = self._get_path_length_idx(self._lane_lines[0].raw_points[:, 0], max_distance)

    for i, lane_line in enumerate(self._lane_lines):
      is_current_lane = (i == 1 or i == 2)
      lane_line_width = LANE_LINE_WIDTH
      if self._hide_camera_view or self._rad_racer or self._theme_pack is not None:
        lane_line_width = MINIMAL_VIEW_LANE_LINE_WIDTH if is_current_lane else MINIMAL_VIEW_OUTER_LANE_LINE_WIDTH
      lane_line.projected_points = self._map_line_to_polygon(
        lane_line.raw_points, lane_line_width * self._lane_line_probs[i], 0.0, max_idx, max_distance
      )

    # BluePilot: Rad Racer solid outer lines are thicker than minimal view
    if self._rad_racer:
      road_edge_width = RAD_RACER_ROAD_EDGE_WIDTH
    elif self._hide_camera_view or self._theme_pack is not None:
      road_edge_width = MINIMAL_VIEW_ROAD_EDGE_WIDTH
    else:
      road_edge_width = ROAD_EDGE_WIDTH
    for road_edge in self._road_edges:
      road_edge.projected_points = self._map_line_to_polygon(road_edge.raw_points, road_edge_width, 0.0, max_idx, max_distance)

    self._apply_smooth_path()

  # Pre-computed Gaussian kernel weights for spatial smoothing (exp(-0.5 * j^2) for j=-2..2)
  _GAUSS_KERNEL = np.array([np.exp(-0.5 * j * j) for j in range(-2, 3)], dtype=np.float32)

  def _apply_smooth_path(self):
    """Apply Gaussian-weighted spatial smoothing with temporal damping to reduce path sway."""
    if self._path.projected_points.size == 0:
      return

    n = len(self._path.projected_points)
    if n < 4:
      self._previous_path_projected_points = self._path.projected_points.copy()
      return

    smoothed = self._path.projected_points.copy()

    # Vectorized Gaussian smoothing of y-coordinates for interior points
    y = self._path.projected_points[:, 1]
    kernel = self._GAUSS_KERNEL
    # np.convolve with 'same' mode applies the kernel across all points; we only use interior results
    conv = np.convolve(y, kernel, mode='same')
    # Weight sums vary at edges; compute them the same way
    ones = np.ones(n, dtype=np.float32)
    weight_sums = np.convolve(ones, kernel, mode='same')
    # Apply only to interior points (indices 2..n-2)
    smoothed[2:n-1, 1] = conv[2:n-1] / weight_sums[2:n-1]

    # Vectorized temporal damping
    if (self._previous_path_projected_points.size > 0 and
        len(self._previous_path_projected_points) == n):
      damping = self._path_smoothing_damping
      smoothed[:, 1] = self._previous_path_projected_points[:, 1] + \
        (smoothed[:, 1] - self._previous_path_projected_points[:, 1]) * (1.0 - damping)

    self._previous_path_projected_points = smoothed.copy()
    self._path.projected_points = smoothed

  def _draw_lane_lines(self):
    """Draw lane lines with enhanced rendering and glow effects."""
    # BluePilot: Rad Racer theme replaces all road rendering with green game lines
    if self._rad_racer:
      self._draw_rad_racer_road()
      return
    self._draw_enhanced_lane_lines()

  # BluePilot: _rad_racer_road_color / _draw_rad_racer_road / _draw_curbed_line /
  # _draw_road_ribbon_quad / _draw_dashed_line moved verbatim to RadRacerRoadMixin
  # (rad_racer_road.py) so the comma four renderer can share them.

  def _get_ll_color(self, prob: float, is_current_lane: bool) -> rl.Color:
    """Get lane line color based on UI status with confidence-based brightness.

    Current lanes use status color (green when engaged, gray on override, black when disengaged).
    Outer lanes use white. All lanes go black when disengaged.
    When BPDisableLaneLineStatusColor is enabled, current lanes use white instead of status color.
    """
    if self._hide_camera_view and ui_state.status != UIStatus.ENGAGED:
      return MINIMAL_VIEW_NEUTRAL_LANE_COLOR

    if ui_state.status == UIStatus.DISENGAGED:
      return rl.Color(0, 0, 0, 255)

    # BluePilot: theme pack lane color replaces status/white coloring (disengaged stays black)
    if self._theme_pack is not None:
      pack_color = self._theme_pack.rl_colors().get("LaneLines")
      if pack_color is not None:
        return pack_color

    if not is_current_lane or self._disable_lane_line_status_color:
      return rl.Color(255, 255, 255, 255)

    base = LANE_LINE_COLORS_BP.get(ui_state.status, LANE_LINE_COLORS_BP[UIStatus.DISENGAGED])
    brightness = np.interp(prob, [0.0, 0.5, 1.0], [0.4, 0.7, 1.0])
    return rl.Color(int(base.r * brightness), int(base.g * brightness), int(base.b * brightness), 255)

  def _draw_enhanced_lane_lines(self):
    """Draw enhanced lane lines with glow effects and confidence-based brightness."""
    rainbow_lane_lines_active = self._rainbow_lane_lines_active(ui_state.sm)
    for i, lane_line in enumerate(self._lane_lines):
      if lane_line.projected_points.size == 0 or self._lane_line_probs[i] < 0.4:
        continue

      base_alpha = np.clip(self._lane_line_probs[i] * 0.8, 0.3, 0.8)
      is_current_lane = (i == 1 or i == 2)
      if not is_current_lane:
        base_alpha *= 0.4

      if rainbow_lane_lines_active and is_current_lane:
        draw_rainbow_polygon(self._rect, lane_line.projected_points, rainbow_v=self._rainbow_v, alpha=float(base_alpha * 0.75))
      else:
        base_color = self._get_ll_color(float(self._lane_line_probs[i]), is_current_lane)
        scaled_alpha = int(base_alpha * 255)
        color = rl.Color(base_color.r, base_color.g, base_color.b, scaled_alpha)
        draw_polygon(self._rect, lane_line.projected_points, color)

    self._draw_lane_glow_effects()

    for i, road_edge in enumerate(self._road_edges):
      if road_edge.projected_points.size == 0:
        continue
      edge_alpha = np.clip(1.0 - self._road_edge_stds[i], 0.0, 1.0) * 0.6
      edge_base = self._road_edge_base_color()
      color = rl.Color(edge_base.r, edge_base.g, edge_base.b, int(edge_alpha * 255))
      draw_polygon(self._rect, road_edge.projected_points, color)

    self._draw_road_edge_glow_effects()

  def _draw_lane_glow_effects(self):
    """Draw single glow layer around lane lines with confidence-based brightness.

    Reduced from 3 layers to 1 for performance (saves ~8 draw_polygon + _expand_polygon calls/frame).
    """
    rainbow_lane_lines_active = self._rainbow_lane_lines_active(ui_state.sm)
    for i, lane_line in enumerate(self._lane_lines):
      if lane_line.projected_points.size == 0 or self._lane_line_probs[i] < 0.4:
        continue
      base_alpha = np.clip(self._lane_line_probs[i] * 0.8, 0.3, 0.8)
      is_current_lane = (i == 1 or i == 2)
      if rainbow_lane_lines_active and is_current_lane:
        continue
      if not is_current_lane:
        base_alpha *= 0.4
      base_color = self._get_ll_color(float(self._lane_line_probs[i]), is_current_lane)
      expanded_points = self._expand_polygon(lane_line.projected_points, 12.0)
      if expanded_points.size > 0:
        # Themed lanes get a stronger halo so the pack color reads as glow, not just a line
        glow_mult = 0.22 if self._theme_pack is not None else 0.12
        alpha = int(base_alpha * glow_mult * 255)
        color = rl.Color(base_color.r, base_color.g, base_color.b, alpha)
        draw_polygon(self._rect, expanded_points, color)

  def _road_edge_base_color(self) -> rl.Color:
    """Road edge color: theme pack RoadEdges when set, stock red otherwise."""
    if self._theme_pack is not None:
      pack_color = self._theme_pack.rl_colors().get("RoadEdges")
      if pack_color is not None:
        return pack_color
    return rl.Color(255, 0, 0, 255)

  def _rainbow_lane_lines_active(self, sm) -> bool:
    """Return true when inner lane lines should use the rainbow gradient."""
    if not self._rainbow_lane_lines or self._disable_lane_line_status_color:
      return False

    if sm.valid.get('carControl', False) and sm['carControl'].longActive:
      return True

    return ui_state.status in (UIStatus.ENGAGED, UIStatus.LONG_ONLY)

  def _draw_road_edge_glow_effects(self):
    """Draw single glow layer around road edges.

    Reduced from 3 layers to 1 for performance (saves ~4 draw_polygon + _expand_polygon calls/frame).
    """
    for i, road_edge in enumerate(self._road_edges):
      if road_edge.projected_points.size == 0:
        continue
      edge_alpha = np.clip(1.0 - self._road_edge_stds[i], 0.0, 1.0)
      if edge_alpha < 0.3:
        continue
      expanded_points = self._expand_polygon(road_edge.projected_points, 18.0)
      if expanded_points.size > 0:
        glow_mult = 0.16 if self._theme_pack is not None else 0.08
        alpha = int(edge_alpha * glow_mult * 255)
        edge_base = self._road_edge_base_color()
        color = rl.Color(edge_base.r, edge_base.g, edge_base.b, alpha)
        draw_polygon(self._rect, expanded_points, color)

  def _expand_polygon(self, points: np.ndarray, width: float) -> np.ndarray:
    """Expand ribbon polygon outward for glow effect, tapering at ends.

    The polygon is a ribbon in [L0..Lk-1, Rk-1..R0] order. The expansion
    width is scaled proportionally to the local ribbon width so the glow
    tapers naturally where the line narrows (near the horizon and at the
    bottom of screen) instead of creating blobs at the ends.
    """
    if points.size == 0 or len(points) < 4:
      return np.empty((0, 2), dtype=np.float32)

    n = len(points)
    half = n // 2

    # Vectorized local ribbon widths
    left = points[:half]
    right = points[n - 1:n - 1 - half:-1]  # reversed right side
    local_widths = np.linalg.norm(right - left, axis=1)

    max_width = np.max(local_widths)
    if max_width < 1e-6:
      return np.empty((0, 2), dtype=np.float32)

    # Per-vertex scale: proportional to local ribbon width
    scales = np.empty(n, dtype=np.float32)
    s = local_widths / max_width
    scales[:half] = s
    scales[n - 1:n - 1 - half:-1] = s

    # Vectorized edge and normal computation
    prev_idx = np.arange(n) - 1
    prev_idx[0] = n - 1
    next_idx = np.arange(n) + 1
    next_idx[-1] = 0

    edge1 = points - points[prev_idx]  # (n, 2)
    edge2 = points[next_idx] - points  # (n, 2)

    len1 = np.linalg.norm(edge1, axis=1, keepdims=True)
    len2 = np.linalg.norm(edge2, axis=1, keepdims=True)
    len1 = np.where(len1 < 1e-6, 1.0, len1)
    len2 = np.where(len2 < 1e-6, 1.0, len2)
    edge1 = edge1 / len1
    edge2 = edge2 / len2

    # Normals: rotate edges 90 degrees ([-y, x])
    normal1 = np.stack([-edge1[:, 1], edge1[:, 0]], axis=1)
    normal2 = np.stack([-edge2[:, 1], edge2[:, 0]], axis=1)
    normal = (normal1 + normal2) * 0.5
    normal_len = np.linalg.norm(normal, axis=1, keepdims=True)
    normal_len = np.where(normal_len < 1e-6, 1.0, normal_len)
    normal = normal / normal_len

    return (points + normal * (width * scales)[:, None]).astype(np.float32)

  def _draw_path(self, edges: bool = True):
    """Draw path with status-colored edges (edges: False draws the path alone, as the rendered world does)."""
    # BluePilot: Rad Racer theme draws the path as a dashed center line in _draw_rad_racer_road
    if self._rad_racer:
      return

    if ui_state.rainbow_path:
      draw_rainbow_polygon(self._rect, self._path.projected_points, rainbow_v=self._rainbow_v)
    elif (themed_gradient := self._themed_path_gradient()) is not None:
      # BluePilot: theme pack path colors replace the throttle/no-throttle gradient
      draw_polygon(self._rect, self._path.projected_points, gradient=themed_gradient)
    elif self._custom_path_gradient is not None:
      draw_polygon(self._rect, self._path.projected_points, gradient=self._custom_path_gradient)
    else:
      super()._draw_path()

    if edges:
      self._draw_path_edges()

  def _themed_path_gradient(self) -> Gradient | None:
    """Bottom-to-top path gradient from the active theme pack, or None.

    PathEdge tints the near end, Path carries the ribbon and fades out at the horizon —
    same alpha profile as the stock throttle gradient so depth perception is unchanged.
    """
    if self._theme_pack is None:
      return None
    colors = self._theme_pack.rl_colors()
    path = colors.get("Path")
    if path is None:
      return None
    edge = colors.get("PathEdge", path)
    return Gradient(
      start=(0.0, 1.0),
      end=(0.0, 0.0),
      colors=[rl.Color(edge.r, edge.g, edge.b, 190), rl.Color(path.r, path.g, path.b, 150), rl.Color(path.r, path.g, path.b, 30)],
      stops=[0.0, 0.5, 1.0],
    )

  def _draw_path_edges(self):
    """Draw path edges (left, right, and front) with status-based colors.

    Uses rl.draw_line_strip for batched line rendering instead of individual draw_line_ex calls.
    """
    if not self._path.projected_points.size:
      return

    points = self._path.projected_points
    num_points = len(points)
    mid_point = num_points // 2
    if mid_point < 2:
      return

    left_edge = points[:mid_point]
    right_edge = points[mid_point:][::-1]

    pack_edge = self._theme_pack.rl_colors().get("PathEdge") if self._theme_pack is not None else None
    custom_rgb = None if ui_state.rainbow_path else model_path_color_rgb(self._model_path_color)
    if pack_edge is not None:
      # BluePilot: an active theme suppresses custom color; disengaged keeps the theme's status blackout.
      edge_color = pack_edge if ui_state.status != UIStatus.DISENGAGED else LANE_LINE_COLORS_BP[UIStatus.DISENGAGED]
    elif custom_rgb is not None:
      edge_color = rl.Color(*custom_rgb, 255)
    elif self._disable_lane_line_status_color and ui_state.status != UIStatus.DISENGAGED:
      edge_color = rl.Color(255, 255, 255, 255)
    else:
      edge_color = LANE_LINE_COLORS_BP.get(ui_state.status, LANE_LINE_COLORS_BP[UIStatus.DISENGAGED])

    # Convert each polyline edge into a thin ribbon polygon (2 draw_polygon calls vs ~65 draw_line_ex).
    # This preserves the ~4px visual thickness while batching into 2 GPU calls.
    half_w = 2.0  # Half of the 4px line thickness
    for edge_pts in (left_edge, right_edge):
      if len(edge_pts) < 2:
        continue
      # Offset each point perpendicular to its segment to form a ribbon
      ribbon = self._line_to_ribbon(edge_pts, half_w)
      if ribbon.size > 0:
        draw_polygon(self._rect, ribbon, edge_color)

    # Front connecting line (single call)
    if len(left_edge) > 0 and len(right_edge) > 0:
      rl.draw_line_ex(
        rl.Vector2(float(left_edge[-1][0]), float(left_edge[-1][1])),
        rl.Vector2(float(right_edge[-1][0]), float(right_edge[-1][1])),
        4.0, edge_color
      )

  @staticmethod
  def _line_to_ribbon(pts: np.ndarray, half_w: float) -> np.ndarray:
    """Convert a polyline into a ribbon polygon of given half-width.

    Returns points in [L0..Ln, Rn..R0] order suitable for draw_polygon.
    """
    n = len(pts)
    if n < 2:
      return np.empty((0, 2), dtype=np.float32)
    # Compute segment directions
    diffs = np.diff(pts, axis=0)  # (n-1, 2)
    lengths = np.linalg.norm(diffs, axis=1, keepdims=True)
    lengths = np.where(lengths < 1e-6, 1.0, lengths)
    dirs = diffs / lengths
    # Per-vertex normals: average of adjacent segment normals
    normals = np.empty((n, 2), dtype=np.float32)
    seg_normals = np.stack([-dirs[:, 1], dirs[:, 0]], axis=1)  # rotate 90°
    normals[0] = seg_normals[0]
    normals[-1] = seg_normals[-1]
    normals[1:-1] = (seg_normals[:-1] + seg_normals[1:]) * 0.5
    nlen = np.linalg.norm(normals, axis=1, keepdims=True)
    nlen = np.where(nlen < 1e-6, 1.0, nlen)
    normals = normals / nlen
    # Build ribbon: left side then right side reversed
    left = pts + normals * half_w
    right = pts - normals * half_w
    return np.vstack([left, right[::-1]]).astype(np.float32)

  def _draw_lead_indicator(self):
    """Draw lead vehicles with dynamic colors based on detection source (radar vs vision)."""
    if self.ford_overlay_enabled and not self.overlay_tag_active:
      # The boxed overlay draws its own chevron.
      return

    for i, lead in enumerate(self._lead_vehicles):
      if not lead.glow or not lead.chevron:
        continue

      is_radar = self._lead_is_radar[i] if i < len(self._lead_is_radar) else False

      # BluePilot: Blue for radar leads, yellow/red for vision leads
      if is_radar:
        glow_color = LEAD_RADAR_GLOW
        chevron_color = rl.Color(LEAD_RADAR_CHEVRON_BASE.r, LEAD_RADAR_CHEVRON_BASE.g,
                                 LEAD_RADAR_CHEVRON_BASE.b, lead.fill_alpha)
      else:
        glow_color = LEAD_VISION_GLOW
        # BluePilot: theme pack lead marker color for vision leads (radar leads stay blue)
        vision_base = LEAD_VISION_CHEVRON_BASE
        if self._theme_pack is not None:
          vision_base = self._theme_pack.rl_colors().get("LeadMarker", vision_base)
        chevron_color = rl.Color(vision_base.r, vision_base.g, vision_base.b, lead.fill_alpha)

      rl.draw_triangle_fan(lead.glow, len(lead.glow), glow_color)
      rl.draw_triangle_fan(lead.chevron, len(lead.chevron), chevron_color)
