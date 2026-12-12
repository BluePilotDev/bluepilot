"""Draws BluePilot's UI offscreen for one screen family; run by test_ui_frames.py in its own process.

usage: ui_frames_child.py tici|mici
Prints one line `RESULTS <json>`: {case: {"error": traceback or None, "calls": {"Class.method": count}}}.
Exits NO_WINDOW (77) only when raylib_nb can't load or raylib has no window after init; then the one
`NOWINDOW <reason>` line says why. Anything else that fails, init_window's own UI code included, is a crash.

raylib has one global window and BIG (tici) is read at import, so each family needs its own process.
Messages are synthetic (no route), and fake camera frames go through a local VisionIPC server so the
camera view sets the model transform and the model overlays really project and draw.
"""
import collections
import contextlib
import datetime
import importlib
import json
import math
import os
import sys
import tempfile
import time
import traceback
from pathlib import Path
from typing import Any

FAMILY = sys.argv[1]
# a folder to save each onroad case's last frame in, as a PNG, to look at what was drawn (unset: nothing saved)
PNG_DIR = os.environ.get("BP_UI_FRAMES_PNG")
if FAMILY == "tici":
  os.environ["BIG"] = "1"
os.environ["OFFSCREEN"] = "1"
# With SCALE unset, importing application.py on a PC opens and closes a 1x1 window to read the monitor size. raylib's
# macOS backend (RGFW) then segfaults about one time in four opening the next window, in [NSOpenGLContext setView:].
# SCALE also keeps the frames at full size whatever the monitor.
os.environ.setdefault("SCALE", "1")

import numpy as np

from openpilot.selfdrive.ui.bp.tests.test_ui_frames import COMPANION_BLUETOOTH_STATES, NO_WINDOW
from openpilot.selfdrive.ui.bp.tests.ui_frames_cases import onroad_cases

try:
  import raylib_nb as rl
except (ImportError, OSError) as e:  # e.g. Linux with no display and no EGL for the headless backend
  print(f"NOWINDOW raylib_nb can't load: {type(e).__name__}: {e}")
  sys.exit(NO_WINDOW)

from openpilot.common.prefix import OpenpilotPrefix

FRAMES = 8
CAMERA_W, CAMERA_H = 1928, 1208

# Draw methods counted per case (module, class, method). A case passes only if the ones it names were called.
COUNTED = {
  "tici": [
    ("openpilot.selfdrive.ui.bp.onroad.park_sensors_bp", None, "draw_park_sensors"),
    ("openpilot.selfdrive.ui.bp.onroad.model_renderer_bp", "ModelRendererBP", "_draw_lane_lines"),
    ("openpilot.selfdrive.ui.bp.onroad.model_renderer_bp", "ModelRendererBP", "_draw_path"),
    ("openpilot.selfdrive.ui.bp.onroad.model_renderer_bp", "ModelRendererBP", "_draw_lane_change"),
    ("openpilot.selfdrive.ui.bp.onroad.lane_change_bp", "LaneChangeOverlay", "camera_shapes"),
    ("openpilot.selfdrive.ui.bp.onroad.lane_change_bp", "LaneChangeOverlay", "shapes"),
    ("openpilot.selfdrive.ui.bp.onroad.model_renderer_bp", "ModelRendererBP", "_update_leads"),
    ("openpilot.selfdrive.ui.bp.onroad.model_renderer_bp", "ModelRendererBP", "_draw_lead_indicator"),
    ("openpilot.selfdrive.ui.bp.onroad.chevron_metrics_bp", "ChevronMetricsBP", "draw_lead_status"),
    ("openpilot.selfdrive.ui.bp.onroad.chevron_metrics_bp", "ChevronMetricsBP", "_draw_tag"),
    ("openpilot.selfdrive.ui.sunnypilot.onroad.blendful", "BlendfulRenderer", "draw"),
    ("openpilot.system.ui.lib.polygon", None, "draw_polygon"),
    ("openpilot.selfdrive.ui.bp.onroad.hud_renderer_bp", "HudRendererBP", "_render"),
    ("openpilot.selfdrive.ui.bp.onroad.steering_wheel_bp", "SteeringWheelBP", "_render"),
    ("openpilot.selfdrive.ui.bp.onroad.rad_racer_theme", "RadRacerTheme", "render_background"),
    ("openpilot.selfdrive.ui.bp.onroad.rad_racer_theme", "RadRacerTheme", "render_foreground"),
    ("openpilot.selfdrive.ui.bp.onroad.blindspot_renderer", "BlindspotRendererMixin", "_draw_blindspot_screen_edges"),
    ("openpilot.selfdrive.ui.bp.onroad.rendered_world", "RenderedWorld", "draw"),
    ("openpilot.selfdrive.ui.bp.onroad.rendered_world", "RenderedWorld", "_draw_road"),
    ("openpilot.selfdrive.ui.bp.onroad.rendered_world", "RenderedWorld", "_draw_lane_lines"),
    ("openpilot.selfdrive.ui.bp.onroad.rendered_world", "RenderedWorld", "_draw_roadside"),
    ("openpilot.selfdrive.ui.bp.onroad.rendered_world", "RenderedWorld", "_draw_side_roads"),
    ("openpilot.selfdrive.ui.bp.onroad.rendered_world", "RenderedWorld", "_draw_hills"),
    ("openpilot.selfdrive.ui.bp.onroad.rendered_world", "RenderedWorld", "_draw_tree"),
    ("openpilot.selfdrive.ui.bp.onroad.rendered_world", "RenderedWorld", "_draw_stars"),
    ("openpilot.selfdrive.ui.bp.onroad.rendered_world", "RenderedWorld", "_draw_headlights"),
    ("openpilot.selfdrive.ui.bp.onroad.rendered_world", "RenderedWorld", "_draw_grass"),
    ("openpilot.selfdrive.ui.bp.onroad.rendered_world", "RenderedWorld", "draw_lead_vehicle"),
    ("openpilot.selfdrive.ui.bp.widgets.section_header", "CollapsibleSectionHeader", "_render"),
    ("openpilot.selfdrive.ui.bp.widgets.float_control_item", "FloatControlAction", "_render"),
    ("openpilot.selfdrive.ui.bp.onroad.egpu_badge_bp", "EgpuBadgeBP", "draw"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.confidence_ball_bp", "ConfidenceBallBP", "draw_mads_beam"),
  ],
  "mici": [
    ("openpilot.selfdrive.ui.bp.mici.onroad.model_renderer_bp", "ModelRendererBP", "_draw_lane_lines"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.model_renderer_bp", "ModelRendererBP", "_draw_path"),
    ("openpilot.selfdrive.ui.mici.onroad.model_renderer", "ModelRenderer", "_draw_lead_indicator"),
    ("openpilot.selfdrive.ui.sunnypilot.onroad.blendful", "BlendfulRenderer", "draw"),
    ("openpilot.system.ui.lib.polygon", None, "draw_polygon"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.hud_renderer_bp", "MiciHudRendererBP", "_draw_steering_wheel"),
    ("openpilot.selfdrive.ui.mici.onroad.hud_renderer", "HudRenderer", "_draw_model_source"),
    ("openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators", "BlindSpotIndicators", "render"),
    ("openpilot.selfdrive.ui.mici.onroad.navigation", "NavigationPanel", "_render"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.complication", "MiciComplication", "_render_lead_speed"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.complication", "MiciComplication", "_render_current_speed"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.complication", "MiciComplication", "_render_lead_dist"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.complication", "MiciComplication", "_render_lead_time"),
    ("openpilot.selfdrive.ui.bp.onroad.rad_racer_theme", "RadRacerTheme", "render_background"),
    ("openpilot.selfdrive.ui.bp.onroad.rad_racer_theme", "RadRacerTheme", "render_foreground"),
    ("openpilot.selfdrive.ui.bp.onroad.blindspot_renderer", "BlindspotRendererMixin", "_draw_blindspot_screen_edges"),
    ("openpilot.selfdrive.ui.bp.onroad.egpu_badge_bp", "EgpuBadgeBP", "draw"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.confidence_ball_bp", "ConfidenceBallBP", "draw_mads_beam"),
    # the power-flow gauge's two drawings (its _render runs every frame and returns early when the gauge is off)
    ("openpilot.selfdrive.ui.bp.mici.onroad.powerflow_gauge", "MiciPowerflowGauge", "draw_vertical_gauge"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.powerflow_gauge", "MiciPowerflowGauge", "draw_circular_gauge"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.dashboard_mici", "DashboardMici", "_draw_long"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.dashboard_mici", "DashboardMici", "_draw_wheel"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.dashboard_mici", "DashboardMici", "_draw_info"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.dashboard_mici", "DashboardMici", "_draw_egpu"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.dashboard_mici", "DashboardMici", "_draw_follow"),
    ("openpilot.selfdrive.ui.bp.mici.onroad.dashboard_mici", "TargetWheelAngle", "update"),
  ],
}

# The torque bar's draw methods run every frame and return early (3X: setting off, faded out) or draw transparent
# (comma four: disengaged), so each counts only its draws with a visible color: (module, class, method, label,
# module holding the draw calls, the draw calls).
TORQUE_BAR_DRAWS = {
  "tici": [
    ("openpilot.selfdrive.ui.bp.onroad.torque_bar_renderer_bp", "TorqueBarRendererBP", "render", "torque bar arc drawn",
     "openpilot.selfdrive.ui.bp.onroad.torque_bar_renderer_bp", ("draw_polygon",)),
    ("openpilot.selfdrive.ui.bp.onroad.torque_bar_renderer_bp", "TorqueBarRendererBP", "render_strip", "torque bar strip drawn",
     "raylib_nb", ("draw_rectangle_rounded",)),
    ("openpilot.selfdrive.ui.bp.onroad.torque_bar_renderer_bp", "TorqueBarRendererBP", "render_strip_arched",
     "torque bar arched strip drawn", "openpilot.selfdrive.ui.bp.onroad.torque_bar_renderer_bp", ("draw_polygon",)),
  ],
  "mici": [  # upstream's drawing (TorqueBar._render), with BluePilot's torque math
    ("openpilot.selfdrive.ui.bp.mici.onroad.torque_bar_bp", "TorqueBarBP", "_render", "torque bar drawn",
     "openpilot.selfdrive.ui.mici.onroad.torque_bar", ("draw_polygon",)),
  ],
}

# The display params the cases touch; reset to their defaults before every case.
DISPLAY_PARAMS = ("FordPrefShowRadarLeadOverlay", "FordPrefRadarOverlayStyle", "BPThemePack", "BPThemeAutoSeasonal", "mici_complication",
                  "BPSteeringWheelIconStyle", "BPAnimateSteeringWheel", "BpShowLateralControl", "BlindSpot",
                  "ShowBlindspotOverlay", "ShowBrakeStatus", "BPRainbowLines", "BPHideCameraView", "BPHideOnroadBorder",
                  "mici_hide_onroad_fade", "FordPrefHybridBatteryStatus", "FordPrefHybridPowerFlow", "FordPrefGaugeStyle", "RainbowMode",
                  "NavigationEnabled", "NavDestination", "CustomModelPathColor", "BPShowMadsBeam", "TorqueBar",
                  "FordPrefHybridPowerFlowAlternate", "DevUIInfo", "BPEgpuBadge", "BPEgpuBadgeBar", "BPDrivingScene", "BPSceneRoadMotion",
                  "BPSceneDashedLines", "BPSceneLeadVehicle", "BPSceneScenery", "BPSceneGround", "BPSceneSky",
                  "BPSceneMapRoads", "BPLaneChangeAnimation", "BPParkSensors",
                  "BPShowConfidenceBall")


def build_messages(opts: dict) -> dict:
  from openpilot.cereal import custom, log, messaging
  engaged = opts.get("engaged", True)
  msgs = {}

  def msg(service, size=None):
    m = messaging.new_message(service, size) if size is not None else messaging.new_message(service)
    msgs[service] = m
    return getattr(m, service)

  ds = msg("deviceState")
  ds.started = opts.get("started", True)
  ds.chestnutPresent = bool(opts.get("chestnut"))
  ps = msg("pandaStates", 1)
  ps[0].ignitionLine = ds.started
  ps[0].pandaType = log.PandaState.PandaType.redPanda

  ss = msg("selfdriveState")
  ss.enabled = engaged
  ss.active = engaged
  ss.engageable = engaged
  ss.state = log.SelfdriveState.OpenpilotState.enabled if engaged else log.SelfdriveState.OpenpilotState.disabled

  if opts.get("mads"):  # steering only: MADS on, openpilot off reads as lat_only
    mads = msg("selfdriveStateSP").mads
    mads.available = mads.enabled = mads.active = True
    mads.state = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState.enabled

  cs = msg("carState")
  cs.vEgo = cs.vEgoCluster = 25.0
  cs.aEgo = -0.3
  cs.steeringAngleDeg = 20.0
  cs.vCruise = cs.vCruiseCluster = 110.0
  cs.cruiseState.enabled = cs.cruiseState.available = True
  cs.cruiseState.speed = 30.0
  cs.leftBlindspot = bool(opts.get("blind_spot"))
  if opts.get("reverse"):
    from opendbc.car.structs import car
    cs.gearShifter = car.CarState.GearShifter.reverse
  cs.rightBlindspot = bool(opts.get("blind_spot") or opts.get("right_blind_spot"))
  cs.brakePressed = bool(opts.get("brakes"))

  cc = msg("carControl")
  cc.latActive = engaged or bool(opts.get("mads"))
  cc.longActive = engaged and bool(opts.get("op_long"))
  co = msg("carOutput")
  co.actuatorsOutput.torque = 0.3
  ctl = msg("controlsState")
  ctl.curvature = 0.002
  ctl.desiredCurvature = 0.0025
  ctl.lateralControlState.init("angleState")

  cp = msg("carParams")
  cp.openpilotLongitudinalControl = bool(opts.get("op_long"))
  cp.brand = "ford"

  n = 33
  x = np.linspace(0.0, 100.0, n)
  md = msg("modelV2")
  md.position.x, md.position.y, md.position.z = x.tolist(), (0.0005 * x ** 2).tolist(), [0.0] * n
  md.acceleration.x = np.linspace(0.5, -0.5, n).tolist()
  lanes = md.init("laneLines", 4)
  for lane, offset in zip(lanes, (-5.4, -1.8, 1.8, 5.4), strict=True):
    lane.x, lane.y, lane.z = x.tolist(), (offset + 0.0005 * x ** 2).tolist(), [0.0] * n
  md.laneLineProbs = [0.9, 0.95, 0.95, 0.9]
  if lane_change := opts.get("lane_change"):
    md.meta.laneChangeState, md.meta.laneChangeDirection = lane_change
  md.laneLineStds = [0.2, 0.1, 0.1, 0.2]
  edges = md.init("roadEdges", 2)
  for edge, offset in zip(edges, (-7.0, 7.0), strict=True):
    edge.x, edge.y, edge.z = x.tolist(), (offset + 0.0005 * x ** 2).tolist(), [0.0] * n
  md.roadEdgeStds = [0.2, 0.2]
  leads = md.init("leadsV3", 2)
  for lead, d in zip(leads, (30.0, 60.0), strict=True):
    lead.prob = 0.9
    lead.x, lead.y, lead.v = [d] * 6, [0.0] * 6, [22.0] * 6

  bf = msg("modelDataV2SP")
  bf.blendfulTrust = 0.8
  bf.blendfulLeftProb = bf.blendfulRightProb = 0.9
  bf.blendfulLaneWidth = 3.6

  cal = msg("extrinsicsCalibration")
  cal.calStatus = log.ExtrinsicsCalibration.Status.calibrated
  cal.rpyCalib = [0.0, 0.0, 0.0]
  cal.height = [1.22]

  rs = msg("radarState")
  for lead, d in ((rs.leadOne, 30.0), (rs.leadTwo, 60.0)):
    lead.present = True
    lead.radar = True
    lead.dRel, lead.yRel, lead.vRel, lead.vLead = d, 0.5, -2.0, 23.0

  plan = msg("longitudinalPlan")
  plan.hasLead = not opts.get("no_plan_lead")
  if opts.get("e2e"):
    plan.longitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource.e2e
  events = msg("onroadEvents", 1 if opts.get("gas_override") else 0)  # built every case: a case's events stay otherwise
  if opts.get("gas_override"):
    events[0].name = log.OnroadEvent.EventName.gasPressedOverride

  bp = msg("controllerStateBP")
  bp.activeLateralMode = "angle"
  if opts.get("path_angle") is not None:  # BluePilot's controller, path angle on, adding this much (rad)
    bp.activeLateralMode = "curvature"
    bp.lateral.pathAngleEnabled = True
    bp.lateral.pathAngle = opts["path_angle"]
  csbp = msg("carStateBP")
  csbp.brakeLightStatus.dataAvailable = True
  csbp.brakeLightStatus.brakeLightsOn = bool(opts.get("brakes"))
  if opts.get("park_aid"):  # "near": something at the front right and the rear left; "clear": the sensors on, nothing near
    aid = csbp.parkAid
    aid.dataAvailable = True
    aid.frontStatus = aid.rearStatus = 1
    near = opts["park_aid"] == "near"
    aid.frontZones = [15, 15, 3, 7] if near else [15] * 4
    aid.rearZones = [12, 15, 15, 15] if near else [15] * 4
  gps = msg("gpsLocation")
  if sun := opts.get("sun"):
    gps.hasFix = True
    gps.latitude, gps.longitude = 1.0, 1.0
    utc_noon_ms = 1773230400000  # 2026-03-11 12:00 UTC
    gps.unixTimestampMillis = utc_noon_ms if sun == "day" else utc_noon_ms - 12 * 3600 * 1000
  if opts.get("hybrid"):
    hb, hd = csbp.hybridBattery, csbp.hybridDrive
    hb.dataAvailable = True
    hb.socActual, hb.socMinPerc, hb.socMaxPerc = 55.0, 20.0, 80.0
    hb.voltActual, hb.voltLowLimit, hb.voltHighLimit, hb.ampsActual = 250.0, 200.0, 300.0, -20.0
    hd.dataAvailable = True
    hd.throttleDemandPercent, hd.throttleThresholdPercent = 30.0, 60.0
  return msgs


def map_ahead_message():
  """What bp_map_ahead sends with three roads ahead (the UI's own socket is not read in this test)."""
  from openpilot.cereal import messaging
  m = messaging.new_message('mapAheadBP')
  m.mapAheadBP.status = "matched"
  roads = m.mapAheadBP.init('sideRoads', 4)
  for r, (d, angle, lanes, one_way, i) in zip(roads, ((25.0, -90.0, 2, False, 1), (25.0, 90.0, 2, False, 1),
                                                    (45.0, 22.0, 1, True, 2), (70.0, -60.0, 0, False, 3)), strict=True):
    r.distance, r.angleDeg, r.lanes, r.oneWay, r.id = d, angle, lanes, one_way, i
  m.mapAheadBP.sideRoads[2].shapeAlong = [0.0, 30.0, 60.0, 90.0]  # the ramp curves away; the rest are straight
  m.mapAheadBP.sideRoads[2].shapeRight = [0.0, 8.0, 24.0, 48.0]
  return m


def feed(msgs: dict) -> None:
  """Every frame, every service gets its message again (as patch_submaster does with a route)."""
  from openpilot.selfdrive.ui.ui_state import ui_state
  sm = ui_state.sm

  def update(timeout=None):
    sm.updated = dict.fromkeys(sm.services, False)
    now = time.monotonic()
    for service, m in msgs.items():
      if service in sm.data:
        sm.data[service] = getattr(m, service)
        sm.seen[service] = sm.updated[service] = sm.valid[service] = sm.alive[service] = True
        sm.logMonoTime[service] = m.logMonoTime
        sm.recv_time[service] = now
        sm.recv_frame[service] = sm.frame
    sm.frame += 1
  sm.update = update  # synthetic messages instead of sockets


def reset_theme_caches() -> None:
  from openpilot.selfdrive.ui.bp.lib import theme_pack, theme_scene
  theme_pack._cache.update(checked_at=0.0, name=None, pack=None)
  theme_scene._scene_cache.update(key=None, scene=None, checked_at=0.0)


def bluetooth_flags(folder: str) -> None:
  """The Companion page's switches write their flags under folder instead of /data."""
  from openpilot.bluepilot.system.bluetooth import setup
  setup.STATE = Path(folder)
  for name in ("ENABLED", "LIVE_PREVIEW", "CAMERA_PREVIEW", "ERROR"):
    setattr(setup, name, setup.STATE / getattr(setup, name).name)


def main() -> None:
  results: dict = {}
  calls: collections.Counter = collections.Counter()

  with OpenpilotPrefix(), contextlib.ExitStack() as stack:
    from openpilot.selfdrive.ui.tests.diff.replay import setup_state
    setup_state()
    from openpilot.common.params import Params
    params = Params()
    for k in params.all_keys():  # manager_init's defaults
      d = params.get_default_value(k)
      if d is not None and params.get(k) is None:
        params.put(k, d, block=True)
    flags = stack.enter_context(tempfile.TemporaryDirectory(prefix="bp-ui-frames-bluetooth-"))
    bluetooth_flags(flags)

    rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
    from openpilot.system.ui.lib.application import gui_app
    gui_app.init_window("bp ui frames", fps=60)  # it also runs UI code (fonts, patches): an exception is a failure
    if not rl.is_window_ready():
      print("NOWINDOW raylib has no window after init")
      sys.exit(NO_WINDOW)

    from openpilot.selfdrive.ui.ui_state import ui_state
    from openpilot.selfdrive.ui.bp.lib import theme_pack

    def wrap(modname: str, clsname: str | None, meth: str) -> None:
      try:
        mod = importlib.import_module(modname)
      except ModuleNotFoundError:
        return  # a case that needs it then fails with "never called"
      owner = getattr(mod, clsname) if clsname else mod
      f = getattr(owner, meth)
      key = f"{clsname}.{meth}" if clsname else meth

      def counted(*a, **k):
        calls[key] += 1
        return f(*a, **k)
      setattr(owner, meth, counted)
      if not clsname:  # module function: also patch the names it was imported under
        for m in list(sys.modules.values()):
          if getattr(m, meth, None) is f and getattr(m, "__name__", "").startswith("openpilot."):
            setattr(m, meth, counted)

    def attempt(name: str, fn) -> None:
      calls.clear()
      try:
        fn()
        results[name] = {"error": None, "calls": dict(calls)}
      except Exception:
        results[name] = {"error": traceback.format_exc(), "calls": dict(calls)}

    def draw(widget, n: int, before=None, last_frame=None, rect=None) -> None:
      rect = rect or rl.Rectangle(0, 0, gui_app.width, gui_app.height)
      for i in range(n):
        if before:
          before()
        ui_state.update()
        rl.begin_drawing()
        rl.clear_background(rl.BLACK)
        try:
          widget.render(rect)
          if last_frame and i == n - 1:
            last_frame()
        finally:
          rl.end_drawing()

    def pixel(x: float, y: float) -> tuple[int, int, int]:
      """The drawn color at screen point (x, y), read from the software renderer's framebuffer before it's shown."""
      screen = rl.cpu.screen()  # rows bottom up
      scale = screen.shape[1] / gui_app.width  # the framebuffer can be larger (HiDPI)
      r, g, b, _ = screen[screen.shape[0] - 1 - int(y * scale), int(x * scale)]
      return int(r), int(g), int(b)

    def save_png(folder: str, name: str) -> None:
      """The frame being drawn, as <folder>/<family> <name>.png."""
      from PIL import Image
      screen = rl.cpu.screen()[::-1, :, :3]  # rows bottom up
      os.makedirs(folder, exist_ok=True)
      Image.fromarray(np.ascontiguousarray(screen)).save(os.path.join(folder, f"{FAMILY} {name.replace('/', '-')}.png"))

    def put(key: str, value) -> None:
      params.put(key, value, block=True)

    # Main layout: the onroad view it builds must be BluePilot's
    if FAMILY == "tici":
      from openpilot.selfdrive.ui.layouts.main import MainLayout, MainState
      layout = MainLayout()
      onroad_view = layout._layouts[MainState.ONROAD]
    else:
      from openpilot.selfdrive.ui.mici.layouts.main import MiciMainLayout
      layout = MiciMainLayout()
      onroad_view = layout._car_onroad_layout
    gui_app.pop_widgets_to(layout, instant=True)  # skip onboarding
    view_cls: type[Any] = type(onroad_view)  # either device's road view; the checks below use each one's own attributes
    print("onroad view", view_cls.__module__, view_cls.__name__)

    # COUNTED wraps go on after the main layout exists, so module-level draw_polygon imports are all loaded
    for spec in COUNTED[FAMILY]:
      wrap(*spec)
    for modname, clsname, meth, label, draw_modname, draw_names in TORQUE_BAR_DRAWS[FAMILY]:
      count_visible_draws(getattr(importlib.import_module(modname), clsname), meth, label,
                          importlib.import_module(draw_modname), draw_names, calls)
    renderer_module = importlib.import_module(
      "openpilot.selfdrive.ui.bp.onroad.model_renderer_bp" if FAMILY == "tici"
      else "openpilot.selfdrive.ui.bp.mici.onroad.model_renderer_bp"
    )
    renderer_draw_polygon = renderer_module.draw_polygon

    def model_path_polygon(*args, **kwargs):
      if kwargs.get("gradient") is not None:
        calls["model path gradient"] += 1
      return renderer_draw_polygon(*args, **kwargs)
    renderer_module.draw_polygon = model_path_polygon  # ty: ignore[missing-attribute]  # counts the calls
    # polygons drawn by sunnypilot's lane-center line itself (BlendfulRenderer.draw returns early when lateral is off)
    from openpilot.selfdrive.ui.sunnypilot.onroad import blendful
    blendful_polygon = blendful.draw_polygon

    def lane_center_polygon(*a, **k):
      calls["lane-center line polygon"] += 1
      return blendful_polygon(*a, **k)
    blendful.draw_polygon = lane_center_polygon  # ty: ignore[invalid-assignment]  # counts the calls
    if FAMILY == "mici":  # textures the model-source (chestnut) icon really draws; the method returns early when there's none
      from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
      draw_model_source = HudRenderer._draw_model_source

      def model_source(self, rect):
        draw_texture_ex = rl.draw_texture_ex

        def counted_texture(*a, **k):
          calls["model source icon drawn"] += 1
          return draw_texture_ex(*a, **k)
        rl.draw_texture_ex = counted_texture  # ty: ignore[invalid-assignment]  # counts the calls
        try:
          return draw_model_source(self, rect)
        finally:
          rl.draw_texture_ex = draw_texture_ex
      HudRenderer._draw_model_source = model_source

      # what the longitudinal indicator really draws: its icons centered 46 px into the camera view (7.1's column;
      # the frames draw the view at x 0), whether the white lead car is lit, the green car and bars, and whether the
      # lit bars dim on one frame (the gas-override blink). Its clock steps 0.1875 s a frame, half the blink period, so
      # the blink alternates frame to frame.
      from openpilot.selfdrive.ui.bp.mici.onroad.long_indicator_bp import LongIndicatorBP
      long_render = LongIndicatorBP._render

      def long_indicator(self, rect):
        draw_texture_ex, get_time = rl.draw_texture_ex, rl.get_time
        self._frames_watched = getattr(self, "_frames_watched", 0) + 1
        now = 0.01 + 0.1875 * self._frames_watched
        (car, car_green), bars = self._txt_lead_car, self._txt_distance
        white_bars, green_bars = {w.id for w, _ in bars}, {g.id for _, g in bars}
        bar_alphas = []

        def placed(texture, pos, rotation, scale, tint):
          if tint.a > 0:
            calls["long indicator drawn"] += 1
            if abs(pos.x + texture.width / 2 - 46) > 1:
              calls["long indicator off its column"] += 1
            if texture.id == car.id and tint.a > 128:
              calls["long indicator lead lit"] += 1
            if texture.id == car_green.id:
              calls["long indicator green car"] += 1
            if texture.id in green_bars:
              calls["long indicator green bars"] += 1
            if texture.id in white_bars:
              bar_alphas.append(tint.a)
          return draw_texture_ex(texture, pos, rotation, scale, tint)
        rl.draw_texture_ex = placed  # ty: ignore[invalid-assignment]  # watches the calls
        rl.get_time = lambda: now  # ty: ignore[invalid-assignment]  # a fixed clock
        try:
          return long_render(self, rect)
        finally:
          rl.draw_texture_ex, rl.get_time = draw_texture_ex, get_time
          if bar_alphas:
            if max(bar_alphas) < 0.6 * getattr(self, "_bars_peak", 0):
              calls["long indicator bars blinked"] += 1
            self._bars_peak = max(bar_alphas)
      LongIndicatorBP._render = long_indicator

    # Fake camera frames
    from msgq.visionipc import VisionIpcServer
    from openpilot.cereal.visionipc import VisionStreamType
    streams = (VisionStreamType.VISION_STREAM_NARROW_ROAD, VisionStreamType.VISION_STREAM_WIDE_ROAD)
    vipc = VisionIpcServer("camerad")
    for st in streams:
      vipc.create_buffers(st, 5, CAMERA_W, CAMERA_H)
    vipc.start_listener()
    yuv = np.full(CAMERA_W * CAMERA_H * 3 // 2, 90, dtype=np.uint8).tobytes()
    frame_id = [0]

    def send_frame():
      frame_id[0] += 1
      for st in streams:
        vipc.send(st, yuv, frame_id[0], frame_id[0] * 1000, frame_id[0] * 1000)

    packs = sorted(theme_pack.list_packs())
    defaults = {k: params.get(k) for k in DISPLAY_PARAMS}
    from opendbc.car.structs import car
    from openpilot.selfdrive.ui.bp.onroad.map_roads_bp import MapRoads
    had_chestnut = [False]  # the last case drove with a chestnut
    for name, case_params, opts, required in onroad_cases(FAMILY, packs):
      def run(case_params=case_params, opts=opts, required=required, name=name):
        for k, v in defaults.items():
          if v is None:
            params.remove(k)
          else:
            put(k, v)
        for k, v in case_params.items():
          put(k, v)
        cp = car.CarParams.new_message(openpilotLongitudinalControl=bool(opts.get("op_long")), brand="ford")
        put("CarParams", cp.to_bytes())
        put("CarParamsPersistent", cp.to_bytes())
        reset_theme_caches()
        map_ahead = map_ahead_message() if opts.get("map_roads") else None
        MapRoads.poll = lambda self: map_ahead.mapAheadBP if map_ahead is not None else None
        # ui_state picks up the chestnut (or its absence) only offroad: pass through offroad first when a case adds a
        # chestnut or the last one left one behind (other cases stay onroad: the long indicator counts from the start)
        if opts.get("chestnut") or had_chestnut[0]:
          feed(build_messages({**opts, "started": False}))
          ui_state.update()
        had_chestnut[0] = bool(opts.get("chestnut"))
        msgs = build_messages(opts)
        feed(msgs)
        ui_state.update_params()
        view = view_cls()
        view.show_event()
        probed: list = []

        def probe_right_edge():  # 3 px inside the road view's right edge (left of the navigation panel when shown)
          content = view._content_rect
          probed.append(pixel(content.x + content.width - 3, content.y + content.height / 2))
        if opts.get("set_speed_settled"):  # the set speed shows for 2.5 s after engaging and hides the indicator: skip that
          view._hud_renderer.drawing_top_icons = lambda: False
        if opts.get("red_right_edge"):  # the edge pulses on a 3 s cycle: start it at its brightest (0.75 s in)
          view._blindspot_pulse_start_time = time.monotonic() - 0.75
        frame = [0]

        def before_frame():
          frame[0] += 1
          if opts.get("personality_change") and frame[0] == 4:  # aggressive (one bar) to relaxed (three)
            msgs["selfdriveState"].selfdriveState.personality = "relaxed"
          send_frame()
        def last_frame():
          if opts.get("red_right_edge"):
            probe_right_edge()
          if PNG_DIR:
            save_png(PNG_DIR, name)
        draw(view, FRAMES, before_frame, last_frame)
        view.hide_event()
        for r, g, b in probed:
          calls[f"right edge rgb {r},{g},{b}"] += 1
          if not (r > 30 and r > g + 20 and r > b + 20):
            raise AssertionError(f"no red blind-spot edge at the road view's right edge: rgb {(r, g, b)}")
        missing = [m for m in required if not m.startswith("!") and not calls[m]]
        unexpected = [m[1:] for m in required if m.startswith("!") and calls[m[1:]]]
        if missing or unexpected:
          raise AssertionError(f"draw methods never called: {missing}; called but shouldn't be: {unexpected}")
      attempt(f"onroad/{name}", run)

    if FAMILY == "tici":
      def lead_overlay_tracks_lateral_motion():
        frames_after_shift = gui_app.target_fps * 3 // 10

        def glyph_motion(is_radar):
          messages = build_messages({})
          radar_state = messages["radarState"].radarState
          lead = radar_state.leadOne
          lead.dRel, lead.yRel, lead.radar = 60.0, 0.0, is_radar
          radar_state.leadTwo.present = False
          feed(messages)
          view = view_cls()
          metrics = view.model_renderer.chevron_metrics
          glyph = metrics._radar_source_icon if is_radar else metrics._vision_source_icon
          original_draw = rl.draw_texture_pro
          positions = []

          def capture(texture, source, dest, origin, rotation, tint):
            if texture.id == glyph.id:
              positions.append(dest.x)
            return original_draw(texture, source, dest, origin, rotation, tint)

          def sample_position(frames):
            def before_frame():
              positions.clear()
              send_frame()

            draw(view, frames, before_frame)
            assert len(positions) == 1, "expected one far-lead glyph on the sampled frame"
            return positions[0]

          view.show_event()
          rl.draw_texture_pro = capture  # ty: ignore[invalid-assignment]  # records where the glyph lands
          try:
            start_x = sample_position(FRAMES)
            lead.yRel = -2.0
            first_step = sample_position(1) - start_x
            return first_step, sample_position(frames_after_shift - 1) - start_x
          finally:
            rl.draw_texture_pro = original_draw
            view.hide_event()

        case_params = {"FordPrefShowRadarLeadOverlay": True, "BPThemePack": "", "BPThemeAutoSeasonal": False}
        previous = {key: params.get(key) for key in case_params}
        try:
          for key, value in case_params.items():
            put(key, value)
          reset_theme_caches()
          ui_state.update_params()
          first_vision_step, vision_motion = glyph_motion(False)
          _, radar_motion = glyph_motion(True)
        finally:
          for key, value in previous.items():
            if value is None:
              params.remove(key)
            else:
              put(key, value)
          reset_theme_caches()
          ui_state.update_params()

        assert 0 < first_vision_step < vision_motion / 2, (first_vision_step, vision_motion)
        assert 35 <= radar_motion <= 50, radar_motion
        assert vision_motion > radar_motion + 15, (vision_motion, radar_motion)

      attempt("onroad/vision overlay follows lateral movement faster than radar", lead_overlay_tracks_lateral_motion)

    # The main layout itself, onroad
    def main_layout_onroad():
      feed(build_messages({}))
      if FAMILY == "mici":  # the mici scroller reaches the onroad page only through a timed scroll: show it directly
        gui_app.push_widget(onroad_view)
      draw(gui_app._nav_stack[-1], FRAMES, send_frame)
      gui_app.pop_widgets_to(layout, instant=True)
      if not calls["BlendfulRenderer.draw"]:
        raise AssertionError("the main layout never drew the onroad view")
    attempt("onroad/main layout", main_layout_onroad)

    if FAMILY == "tici":  # the 3X controls debug panel (slides over the onroad view): every tab and Other's sub-tabs
      def debug_panel():
        from bluepilot.ui.widgets.debug import ControlsDebugPanel
        panel = ControlsDebugPanel()
        panel.toggle_visibility()
        for tab in range(len(panel.TAB_LABELS)):
          panel._current_tab = tab
          for sub_tab in (range(5) if tab == 2 else [0]):
            panel._other_panel._current_sub_tab = sub_tab
            panel._other_panel._last_update_times = dict.fromkeys(range(5), 0.0)
            draw(panel, 30, send_frame)  # 30 frames: the panel slides in over ~0.3 s
        if not calls["DebugDataCard._render"]:
          raise AssertionError("no debug data card drawn")
        calls["debug panel tabs drawn"] = len(panel.TAB_LABELS)
      wrap("bluepilot.ui.widgets.debug.other_debug_panel", "DebugDataCard", "_render")
      attempt("onroad/controls debug panel", debug_panel)

    if FAMILY == "mici":  # the main scroller's pages: BluePilot's Driving Models page right of home (alerts open on top now)
      def page_order():
        assert isinstance(layout, MiciMainLayout)
        names = [type(item).__name__ for item in layout._scroller.items]
        expected = [type(w).__name__ for w in (layout._home_layout, layout._models_page,
                                               layout._car_onroad_layout, layout._body_onroad_layout)]
        if names != expected:
          raise AssertionError(f"pages {names}, expected {expected}")
      attempt("home/page order", page_order)

    # Settings pages (offroad)
    feed(build_messages({"started": False}))
    for k, v in defaults.items():
      if v is None:
        params.remove(k)
      else:
        put(k, v)
    reset_theme_caches()
    draw(layout, 5)
    if FAMILY == "tici":
      draw_home_software(layout, draw, attempt)
    draw_driving_models(layout, draw, attempt, calls, wrap, feed)
    if FAMILY == "tici":
      from bluepilot.ui.widgets.drive_stats import DriveStatsWidget

      stats = {"all": {"routes": 1284, "distance": 23817.6, "minutes": 41220}}
      for name, drive_stats in (("with stats", stats), ("no stats yet", {})):
        def draw_stats(drive_stats=drive_stats):
          card = DriveStatsWidget()
          card._running = False
          card._stats = drive_stats
          card._last_read = 0.0
          draw(card, 3, rect=rl.Rectangle(0, 0, 845, card.preferred_height()))
          if card._view.has_data != bool(drive_stats):
            raise AssertionError(f"Drive Stats availability: {card._view.has_data}, expected {bool(drive_stats)}")
        attempt(f"home/drive stats, {name}", draw_stats)

      draw_update_view(layout, draw, attempt, lambda name: save_png(PNG_DIR, name) if PNG_DIR else None)
      draw_tici_settings(layout, draw, attempt, calls)
      draw_big_model_panel(layout, draw, attempt)
      draw_big_model_log(layout, draw, attempt)
      draw_big_model_shortcut(layout, draw, attempt)
      draw_steering_database(layout, draw, attempt)
    else:
      draw_mici_settings(layout, draw, attempt)
    draw_jetson_stats(layout, draw, attempt)

    if FAMILY == "tici":
      draw_tici_software_panel(layout, draw, attempt, lambda name: save_png(PNG_DIR, name) if PNG_DIR else None)
    else:
      draw_mici_software_panel(layout, draw, attempt, lambda name: save_png(PNG_DIR, name) if PNG_DIR else None)
    draw_companion_bluetooth(layout, draw, attempt, lambda name: save_png(PNG_DIR, name) if PNG_DIR else None)

    # #285: the lateral settings with Blendful running (both Lanefull toggles locked off, with the reason), both modes
    def lanefull_locked():
      from openpilot.cereal import custom
      put("Blendful", True)
      put("ModelRunnerTypeCache", int(custom.ModelManagerSP.Runner.tinygrad))
      try:
        for mode in (0, 1):
          put("FordPrefLateralControl", mode)
          if FAMILY == "tici":
            from openpilot.selfdrive.ui.bp.layouts.settings.bluepilot import BluePilotLayout
            page = BluePilotLayout()
            page.show_event()
            # one section opens at a time: open the Lateral card, then both sub-sections inside it
            for header in (page._lateral_header, page._angle_header, page._curv_header):
              header._toggle()
            toggles = (page._enable_lane_full_mode, page._enable_lane_full_mode_ang)
            for item in toggles:
              item._set_description_visible(True)  # the reason is in the description
            locked = all(not t.action_item.get_state() and not t.action_item.enabled for t in toggles)
          else:
            from openpilot.selfdrive.ui.bp.mici.layouts.settings.lateral_mici import LateralLayoutMici
            page = LateralLayoutMici()
            page.show_event()
            toggles = (page.enable_lane_full_mode, page.enable_lane_full_mode_ang)
            locked = all(not t._checked and not t.enabled and t.value for t in toggles)
          if not locked:
            raise AssertionError("the Lanefull toggles are not locked off while Blendful runs")
          draw(page, 3)
          panel = page._scroller.scroll_panel
          for offset in range(0, 12000, 400):
            draw(page, 1, lambda offset=offset, panel=panel: panel.set_offset(-offset))
          calls["lanefull locked pages drawn"] += 1
      finally:
        put("Blendful", False)
    attempt("settings/lanefull locked", lanefull_locked)

  # flush: a line longer than the pipe buffer is written straight through while its newline stays buffered,
  # and raylib's close_window log (flushed C stdout) would land on the same line
  print("RESULTS " + json.dumps(results), flush=True)
  rl.close_window()


def count_visible_draws(owner, meth: str, label: str, module, names, calls) -> None:
  """While owner.meth runs, count `label` for each call to one of `names` on `module` with a visible color (alpha > 0)."""
  original = getattr(owner, meth)

  def watched(*a, **k):
    saved = {n: getattr(module, n) for n in names}

    def watch(f):
      def draw(*da, **dk):
        colors = [c for v in (*da, *dk.values()) for c in (getattr(v, "colors", None) or [v])]  # a Gradient's too
        if any(getattr(c, "a", 0) > 0 for c in colors):
          calls[label] += 1
        return f(*da, **dk)
      return draw
    for n, f in saved.items():
      setattr(module, n, watch(f))
    try:
      return original(*a, **k)
    finally:
      for n, f in saved.items():
        setattr(module, n, f)
  setattr(owner, meth, watched)


def jetlink_status(phase: str, **fields):
  """A JetLink status() with the link on and a host on the port (jetlink.openpilot.status.Status's fields)."""
  import types
  name = "Fairy Tale v1.1 (November 04, 2026)"
  base = {'phase': phase, 'progress': None, 'mode': 'usb', 'port_state': 'connected', 'transport': 'USB',
          'reason': None, 'enabled': True, 'active_model': name, 'model': name, 'holds_port': True, 'shown': True,
          'default_model': None}
  return types.SimpleNamespace(**{**base, **fields})


# the big model's states on both surfaces: (JetLink status(), the link's USB speed, chestnut fitted)
BIG_MODEL_STATES = {
  "no big model": (None, None, False),
  "preparing": (jetlink_status('preparing', active_model=None,
                               progress={'stage': 'compile', 'frac': 0.42, 'msg': 'about 2 min left'}), 'high-speed', False),
  "ready": (jetlink_status('prepared'), 'super-speed', False),
  "driving": (jetlink_status('active'), 'super-speed', False),
  "failed": (jetlink_status('failed', active_model=None), 'high-speed', False),
  "chestnut": (None, None, True),
}


def draw_driving_models(layout, draw, attempt, calls, wrap, feed) -> None:
  """The comma four's Driving Models page and the 3X's home card in each state they can show, offroad. The page is
  in the main scroller only with a big model; its USB speed badge is drawn whenever there is one."""
  from openpilot.bluepilot import jetlink_adapter
  from openpilot.selfdrive.ui.bp.lib.driving_models_reader import ViewReader
  if FAMILY == "mici":
    from openpilot.selfdrive.ui.bp.mici.layouts.driving_models_page import DrivingModelsPageMici as Surface
    chip = Surface._chip

    def counted_chip(text, *a, **k):  # a staticmethod: the generic wrap would bind it
      calls[f"chip {text}"] += 1
      return chip(text, *a, **k)
    Surface._chip = staticmethod(counted_chip)  # ty: ignore[invalid-assignment]  # counts the calls
    rects = {"": None}
  else:
    from bluepilot.ui.widgets.model_info import ModelInfoWidget as Surface
    wrap("bluepilot.ui.widgets.model_info", "ModelInfoWidget", "_no_big")
    rects = {", roomy": rl.Rectangle(0, 0, 1000, 860), ", compact": rl.Rectangle(0, 0, 1000, 420)}
  wrap(Surface.__module__, Surface.__name__, "_tile")
  real_status, real_speed, real_link = jetlink_adapter.status, jetlink_adapter.usb_speed, jetlink_adapter.link_on

  for state, (status, speed, chestnut) in BIG_MODEL_STATES.items():
    for size, rect in rects.items():
      def run(status=status, speed=speed, chestnut=chestnut, rect=rect, state=state, size=size):
        jetlink_adapter.status = lambda *a: status
        jetlink_adapter.usb_speed = lambda: speed  # ty: ignore[invalid-assignment]  # a synthetic link
        jetlink_adapter.link_on = lambda: status is not None  # ty: ignore[invalid-assignment]  # on with a status
        feed(build_messages({"started": False, "chestnut": chestnut}))
        try:
          surface = Surface()
          draw(surface, 3, rect=rect)
          big = status is not None or chestnut
          tiles = calls[f"{Surface.__name__}._tile"]
          if FAMILY == "mici":
            if surface.is_visible != big or bool(tiles) != big:
              raise AssertionError(f"page visible {surface.is_visible}, {tiles} tiles drawn, with a big model {big}")
            layout._models_page._reader = ViewReader()  # the main layout's own page, past its reader's rate limit
            visible = [type(i).__name__ for i in layout._scroller.items if i.is_visible]
            if ("DrivingModelsPageMici" in visible) != big:
              raise AssertionError(f"main scroller pages {visible} with a big model {big}")
            if speed and not calls["chip USB2" if speed == 'high-speed' else "chip USB3"]:
              raise AssertionError("the USB speed badge was not drawn")
          elif not tiles or (state == "no big model" and size == ", roomy" and not calls["ModelInfoWidget._no_big"]):
            raise AssertionError(f"{tiles} tiles drawn; the empty big-model slot {calls['ModelInfoWidget._no_big']} times")
        finally:
          jetlink_adapter.status, jetlink_adapter.usb_speed, jetlink_adapter.link_on = real_status, real_speed, real_link
          feed(build_messages({"started": False}))
      attempt(f"home/driving models, {state}{size}", run)

  if FAMILY == "mici":
    def gone_while_in_view():
      """The page in view loses its big model offroad: the main layout goes home, not to the next page."""
      from unittest import mock
      page, home = layout._models_page, layout._home_layout
      try:
        jetlink_adapter.status = lambda *a: jetlink_status('prepared')
        jetlink_adapter.link_on = lambda: True  # ty: ignore[invalid-assignment]  # the setting on
        page._reader = ViewReader()
        draw(layout, 3)
        layout._scroller.scroll_to(page.rect.x)
        draw(layout, 3)
        if abs(page.rect.x) >= 1:
          raise AssertionError(f"the Driving Models page is not in view: x {page.rect.x}")
        jetlink_adapter.status = lambda *a: None
        page._reader = ViewReader()
        with mock.patch.object(rl, "get_frame_time", return_value=1 / 60):  # the smooth scroll runs on frame time
          draw(layout, 120)  # the smooth scroll and its settle: 2 s at 60 fps
        if abs(home.rect.x) >= 1:
          raise AssertionError(f"home at x {home.rect.x} after the page went, not in view")
      finally:
        jetlink_adapter.status, jetlink_adapter.link_on = real_status, real_link
        page._reader = ViewReader()
    attempt("home/driving models page gone while in view", gone_while_in_view)

    def tap_opens_models():
      """A tap on the page opens sunnypilot's Models panel: main.py finds it on the settings layout by a BluePilot line
      an upstream sync could drop, and the page then has no tap at all."""
      from openpilot.selfdrive.ui.sunnypilot.mici.layouts.models import ModelsLayoutMici
      from openpilot.system.ui.lib.application import gui_app
      callback = layout._models_page._click_callback
      if callback is None:
        raise AssertionError("the Driving Models page has no tap action")
      try:
        callback()
        top = gui_app._nav_stack[-1]
        if not isinstance(top, ModelsLayoutMici):
          raise AssertionError(f"a tap pushed {type(top).__name__}, not the Models panel")
      finally:
        gui_app.pop_widgets_to(layout, instant=True)
    attempt("home/driving models page tap opens the Models panel", tap_opens_models)


SOFTWARE_STATES = {
  "not checked yet": {},
  "up to date": {"LastUpdateTime": datetime.datetime(2026, 12, 5, 12, 0)},
  "checking": {"UpdaterState": "checking..."},
  "failed": {"UpdateFailedCount": 2},
  "update available": {"UpdaterFetchAvailable": True},
  "update ready": {"UpdateAvailable": True, "UpdaterNewDescription": "8.0 / bp-dev / d41e2a9 / Dec 06"},
  "switching branch": {"UpdaterTargetBranch": "bp-dev"},
  "updates off": {"DisableUpdates": True},
}


def draw_home_software(layout, draw, attempt) -> None:
  """Check the home Software card and paired layout across updater states."""
  from openpilot.bluepilot.system.updated import status as st
  from openpilot.selfdrive.ui.bp.lib import updater_view as uv
  from openpilot.selfdrive.ui.lib.prime_state import PrimeType
  from openpilot.selfdrive.ui.ui_state import ui_state
  from bluepilot.ui.widgets.software_card import SoftwareCard, read_updater_params
  params = ui_state.params
  keys = ("UpdaterState", "UpdateFailedCount", "UpdaterFetchAvailable", "UpdateAvailable", "UpdaterNewDescription",
          "UpdaterTargetBranch", "DisableUpdates", "LastUpdateTime")
  params.put("UpdaterCurrentDescription", "8.0 / bp-8.0-tony-dev / bc11453 / Dec 05", block=True)

  for name, values in SOFTWARE_STATES.items():
    def software_run(values=values, name=name):
      for k in keys:
        params.remove(k)
      for k, v in values.items():
        params.put_bool(k, v, block=True) if isinstance(v, bool) else params.put(k, v, block=True)
      try:
        card = SoftwareCard()
        draw(card, 3, rect=rl.Rectangle(0, 0, 845, card.preferred_height()))
        want, _ = uv.card_view(uv.panel_view(read_updater_params(params), None, [], None, False, st.wall_time(), "never"),
                               "never")
        if card._view.status != want.status:
          raise AssertionError(f"pill {card._view.status!r}, the params say {want.status!r}")
        if want.action_text and card._button_rect.height == 0:
          raise AssertionError(f"{name}: the button was not drawn")
      finally:
        for k in keys:
          params.remove(k)
    attempt(f"home/software, {name}", software_run)

  for name in UPDATER_STATES:
    def bp_software_run(name=name):
      with updater_state(name) as want:
        card = SoftwareCard()
        draw(card, 3, rect=rl.Rectangle(0, 0, 845, card.preferred_height()))
        if card._view.status != want.title:
          raise AssertionError(f"pill {card._view.status!r}, BluePilot's status says {want.title!r}")
        if (card._progress is None) != (want.progress is None):
          raise AssertionError(f"progress {card._progress}, the status's {want.progress}")
        if want.tone == "bad" and not any(f.label == "Reason" for f in card._view.facts) and want.running is not False:
          raise AssertionError(f"no reason row: {card._view.facts}")
    attempt(f"home/software, bluepilot {name}", bp_software_run)

  for name, prime in (("paired", PrimeType.NONE), ("unpaired", PrimeType.UNPAIRED)):
    def home_run(prime=prime):
      home = layout._home_layout
      real = ui_state.prime_state.prime_type
      try:
        ui_state.prime_state.prime_type = prime
        drawn = {"software": 0, "models": 0}
        sw, mi = home._software._render, home._model_info._render
        home._software._render = lambda r: (drawn.__setitem__("software", drawn["software"] + 1), sw(r))[1]
        home._model_info._render = lambda r: (drawn.__setitem__("models", drawn["models"] + 1), mi(r))[1]
        draw(home, 3, rect=rl.Rectangle(0, 0, 1700, 1080))
        paired = prime != PrimeType.UNPAIRED
        if not drawn["software"] == (3 if paired else 0) or not drawn["models"]:
          raise AssertionError(f"drawn {drawn} paired {paired}")
        left = home.left_column_rect
        stats = home._drive_stats.rect
        below = home._software.rect if paired else home._model_info.rect
        if stats.height != min(home._drive_stats.preferred_height(), left.height):
          raise AssertionError(f"Drive Stats height {stats.height} does not match the compact card")
        if abs(below.y + below.height - left.y - left.height) > 1:
          raise AssertionError(f"the lower card does not fill the rest of the column: {below}")
      finally:
        ui_state.prime_state.prime_type = real
        home._software.__dict__.pop("_render", None)
        home._model_info.__dict__.pop("_render", None)
    attempt(f"home/cards, {name}", home_run)

  def tap_opens_software_panel():
    """A tap on the Software card, off its button, opens the Software panel; one on the button does not."""
    import subprocess
    from unittest import mock
    from openpilot.selfdrive.ui.layouts.home import HomeLayoutState
    from openpilot.selfdrive.ui.layouts.main import MainState, PanelType
    from openpilot.system.ui.lib.application import gui_app, MouseEvent, MousePos
    home, settings = layout._home_layout, layout._layouts[MainState.SETTINGS]
    real = ui_state.prime_state.prime_type

    def tap(x: float, y: float) -> None:
      """Press, then release a frame later, as a finger does."""
      for pressed in (True, False):
        gui_app.mouse_events.append(MouseEvent(MousePos(x, y), 0, pressed, not pressed, pressed, time.monotonic()))
        try:
          draw(layout, 1)
        finally:
          gui_app.mouse_events.clear()
      draw(layout, 2)  # and the frames after it: the panel stays open

    def at_home() -> None:
      layout.open_settings(PanelType.DEVICE)
      layout._set_current_layout(MainState.HOME)
      home._set_state(HomeLayoutState.HOME)
      draw(layout, 3)
      if layout._current_mode != MainState.HOME or home.current_state != HomeLayoutState.HOME:
        raise AssertionError(f"not on the home: {layout._current_mode!r} {home.current_state!r}")

    try:
      ui_state.prime_state.prime_type = PrimeType.NONE
      for k in keys:
        params.remove(k)
      at_home()
      card, button = home._software.rect, home._software._button_rect
      if card.height == 0 or button.height == 0:
        raise AssertionError(f"the card ({card}) or its button ({button}) was not drawn")
      tap(card.x + card.width / 2, card.y + (button.y - card.y) / 2)  # the card's facts, above its button
      if layout._current_mode != MainState.SETTINGS or settings._current_panel != PanelType.SOFTWARE:
        raise AssertionError(f"a tap on the card shows {layout._current_mode!r}, panel {settings._current_panel!r}")

      at_home()
      with mock.patch.object(subprocess, "run") as run:
        tap(button.x + button.width / 2, button.y + button.height / 2)
      if layout._current_mode != MainState.HOME:
        raise AssertionError(f"a tap on the button left the home for {layout._current_mode!r}")
      # the Software panel reads the submodules with git on a thread; only what the tap sent counts here
      sent = [c for c in run.call_args_list if c.args and c.args[0][:1] != ["git"]]
      if sent != [mock.call(["pkill", "-SIGUSR1", "-f", "openpilot.system.updated.updated"], check=False)]:
        raise AssertionError(f"the button sent {sent}")
    finally:
      ui_state.prime_state.prime_type = real
      layout.open_settings(PanelType.DEVICE)
      layout._set_current_layout(MainState.HOME)
  attempt("home/cards, Software card tap opens the Software panel", tap_opens_software_panel)


UPDATE_VIEW_CHANGELOG = """sunnypilot Version 2026.003.000 (2026-12-01)
========================
* What's Changed (sunnypilot/sunnypilot)
  * ui: faster settings by @dev in https://github.com/sunnypilot/sunnypilot/pull/1900
  * sunnylink: retry uploads by @dev in https://github.com/sunnypilot/sunnypilot/pull/1901
* Full Changelog: https://github.com/sunnypilot/sunnypilot/compare/v2026.002.000...v2026.003.000
************************
* Synced with commaai's openpilot (v0.11.3)
* Autospeed
  * On supported cars, openpilot decides what speed to drive, including:
    * stopping at red lights, and going at green lights

"""


def draw_update_view(layout, draw, attempt, snap) -> None:
  """The 3X home's update view (UpdateAlertBP) in each state it can show: a release with BluePilot, sunnypilot and
  openpilot notes and an AGNOS flash (each tab), a dev build that keeps its versions (its commits; sunnypilot's notes
  still shown, as upstream's view shows them), a new build it can't read (updated's release notes), and while the
  notes are read. The home opens it on an update."""
  import shutil
  import subprocess
  import tempfile
  from unittest import mock
  from openpilot.common.basedir import BASEDIR
  from openpilot.common.hardware import HARDWARE
  from openpilot.common.markdown import parse_markdown
  from openpilot.selfdrive.ui.bp.widgets.update_alert_bp import UpdateAlertBP, UpdateChangesPage, BLUEPILOT, SP, OP
  from openpilot.selfdrive.ui.layouts.home import HomeLayoutState
  from openpilot.selfdrive.ui.layouts.main import MainState
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app, MouseEvent, MousePos
  params = ui_state.params
  keys = ("UpdateAvailable", "UpdaterNewDescription", "UpdaterNewReleaseNotes", "UpdaterCurrentDescription", "GitCommit")
  rect = rl.Rectangle(0, 0, 1620, 895)  # the home's content area beside the BluePilot sidebar

  tmp = tempfile.mkdtemp(prefix="bp-update-view-")
  release = os.path.join(tmp, "release")
  os.makedirs(release)
  with open(os.path.join(BASEDIR, "BP_CHANGES.json")) as f:
    changes = json.load(f)
  changes["versions"] = {"8.0.1": {"agnos_version": "21.0", "changes": ["Update view: BluePilot and upstream notes side by "
                                   + "side, with the version and commits it brings", "Show Lane Changes on Cluster|C3X|C4"],
                                   "fixes": ["The Software card's button keeps its progress while the panel is open|C3X"],
                                   "known_issues": ["The first start after the update compiles for 10 to 15 minutes"]},
                         **changes["versions"]}
  with open(os.path.join(release, "BP_CHANGES.json"), "w") as f:
    json.dump(changes, f)
  for name, text in (("BPVERSION", "8.0.1\n"), ("launch_env.sh", 'export AGNOS_VERSION="21.0"\n')):
    with open(os.path.join(release, name), "w") as f:
      f.write(text)
  with open(os.path.join(BASEDIR, "CHANGELOG.md")) as f:
    changelog = f.read()
  with open(os.path.join(release, "CHANGELOG.md"), "w") as f:
    f.write(UPDATE_VIEW_CHANGELOG + changelog)
  shutil.copy(os.path.join(BASEDIR, "RELEASES.md"), release)

  # a dev build: a git repo with the installed build's notes and a few commits after it (CI's shallow clone has no
  # history of its own to read)
  dev = os.path.join(tmp, "dev")
  os.makedirs(dev)
  for name in ("BPVERSION", "BP_CHANGES.json", "CHANGELOG.md", "RELEASES.md"):
    shutil.copy(os.path.join(BASEDIR, name), dev)

  def git(*args: str) -> str:
    return subprocess.run(["git", "-c", "user.name=ui frames", "-c", "user.email=ui-frames@localhost", "-c",
                           "commit.gpgsign=false", "-c", "core.hooksPath=/dev/null", *args], cwd=dev, capture_output=True,
                          text=True, check=True).stdout.strip()
  git("init", "-q")
  git("add", "-A")
  git("commit", "-q", "-m", "installed build")
  installed = git("rev-parse", "HEAD")
  for subject in ("[BP 8.0] [UI] Update view: commits first on a dev build", "[BP 8.0] [Docs] Device validation scope",
                  "[BP 8.0] [Boot] Remove the Adreno EGL link repair"):
    git("commit", "-q", "--allow-empty", "-m", subject)

  def setup(new_root: str, desc: str, commit: str = "", notes: bytes = b""):
    for k in keys:
      params.remove(k)
    params.put_bool("UpdateAvailable", True, block=True)
    params.put("UpdaterCurrentDescription", "8.0 / bp-8.0-tony-dev / bc11453 / Dec 05", block=True)
    params.put("UpdaterNewDescription", desc, block=True)
    if commit:
      params.put("GitCommit", commit, block=True)
    if notes:
      params.put("UpdaterNewReleaseNotes", notes, block=True)
    view = UpdateAlertBP()
    view.new_root = new_root
    view.agnos_running = "20.6"
    view.set_dismiss_callback(lambda: None)
    return view

  def cases():
    return {
      "release, BluePilot": (release, "8.0 / bp-current / d41e2a9 / Dec 06", "", b"", BLUEPILOT),
      "release, SP": (release, "8.0 / bp-current / d41e2a9 / Dec 06", "", b"", SP),
      "release, OP": (release, "8.0 / bp-current / d41e2a9 / Dec 06", "", b"", OP),
      "dev build": (dev, "8.0 / bp-8.0-tony-dev / 29e908b / Dec 05", installed, b"", BLUEPILOT),
      "dev build, SP": (dev, "8.0 / bp-8.0-tony-dev / 29e908b / Dec 05", installed, b"", SP),
      "unreadable build": (os.path.join(tmp, "missing"), "8.0 / bp-current / d41e2a9 / Dec 06", "",
                           parse_markdown(UPDATE_VIEW_CHANGELOG.split("\n\n", 1)[0]).encode(), SP),
    }

  try:
    for name, (root, desc, commit, notes, tab) in cases().items():
      def run(root=root, desc=desc, commit=commit, notes=notes, tab=tab, name=name):
        view = setup(root, desc, commit, notes)
        view.load_now()
        view.show_event()
        pane = view._changes
        pane.select_tab(tab)
        with mock.patch.object(pane, "_chip", wraps=pane._chip) as chips:
          draw(view, 3, rect=rect, last_frame=lambda: snap(f"home/update view, {name}"))
        chip_labels = {call.args[2] for call in chips.call_args_list}
        if "unchanged" in chip_labels:
          raise AssertionError("release notes still show an unchanged badge")
        if name == "dev build" and any(label.startswith("AGNOS ") or label.endswith(" in this update") for label in chip_labels):
          raise AssertionError(f"duplicated AGNOS or commit count badge: {chip_labels}")
        if name == "release, BluePilot" and "AGNOS 21.0" not in chip_labels:
          raise AssertionError(f"the new release has no AGNOS badge: {chip_labels}")
        n = view._notes
        if not pane._rows:
          raise AssertionError(f"no rows drawn: {n}")
        if pane.tab != tab or tab not in pane.tabs():
          raise AssertionError(f"tab {tab} not shown: tabs {pane.tabs()}")
        if tab != BLUEPILOT and not any(kind == "section" for _, _, kind, _ in pane._rows):
          raise AssertionError(f"no notes under the release headers: {pane._rows}")
        if name.startswith("release") and (not n.bp or n.bp[0].version != "8.0.1" or n.agnos_to != "21.0"
                                           or n.sp[0].version != "2026.003.000" or not n.op):
          raise AssertionError(f"release notes read as {n}")
        if name.startswith("dev build") and (n.commits_total != 3 or not n.bp or not n.bp[0].installed or not n.sp[0].installed):
          raise AssertionError(f"dev build read as {n}")
        if name == "unreadable build" and (n.bp or n.op or not n.sp or n.sp[0].version != "2026.003.000"):
          raise AssertionError(f"unreadable build read as {n}")
        agnos = [value for label, value, _ in view._hero_facts()[2] if label == "AGNOS"]
        want = {"release": ["20.6 to 21.0"], "dev build": ["20.6"]}
        if (kind := name.split(",")[0]) in want and agnos != want[kind]:
          raise AssertionError(f"AGNOS row {agnos}, want {want[kind]}")
      attempt(f"home/update view, {name}", run)

    def loading():
      view = setup(release, "8.0 / bp-current / d41e2a9 / Dec 06")
      draw(view, 2, rect=rect)
      if view._changes._rows:
        raise AssertionError("rows drawn before the notes were read")
    attempt("home/update view, reading", loading)

    def home_opens_it():
      home = layout._home_layout
      setup(release, "8.0 / bp-current / d41e2a9 / Dec 06")
      if not isinstance(home.update_alert, UpdateAlertBP):
        raise AssertionError(f"the home's update view is {type(home.update_alert).__name__}")
      home.update_alert.new_root = release
      home._refresh()
      if home.current_state != HomeLayoutState.UPDATE:
        raise AssertionError(f"home in {home.current_state!r} with an update ready")
      draw(home, 3, rect=rl.Rectangle(0, 0, 1700, 1080))
      home._set_state(HomeLayoutState.HOME)
    attempt("home/update view, home opens it", home_opens_it)

    def install_requires_parked_and_ready():
      view = setup(release, "8.0 / bp-current / d41e2a9 / Dec 06")
      with mock.patch.object(HARDWARE, "reboot") as reboot, mock.patch.object(ui_state, "is_offroad", return_value=False) as offroad:
        view._install_btn._handle_mouse_release(MousePos(0, 0))
        reboot.assert_not_called()
        offroad.return_value = True
        params.remove("UpdateAvailable")
        view._install_btn._handle_mouse_release(MousePos(0, 0))
        reboot.assert_not_called()
        params.put_bool("UpdateAvailable", True, block=True)
        view._install_btn._handle_mouse_release(MousePos(0, 0))
        reboot.assert_called_once_with()
    attempt("home/update view, install requires parked and ready", install_requires_parked_and_ready)

    def fullscreen_changes():
      home = layout._home_layout
      update = home.update_alert
      pane = update._changes
      saved = update.new_root, update.agnos_running
      seen_version = params.get("BPLastSeenVersion")

      def center(r):
        return MousePos(r.x + r.width / 2, r.y + r.height / 2)

      def touch(widget, *positions):
        for i, pos in enumerate(positions):
          released = i == len(positions) - 1
          gui_app.mouse_events.append(MouseEvent(pos, 0, i == 0, released, not released, time.monotonic()))
          try:
            draw(widget, 1)
          finally:
            gui_app.mouse_events.clear()

      def tap(widget, rect):
        touch(widget, center(rect), center(rect))

      try:
        # The installed release's Recent Changes dialog was already dismissed.
        params.put("BPLastSeenVersion", home._bp_version, block=True)
        gui_app.pop_widgets_to(layout, instant=True)
        setup(dev, "8.0 / bp-8.0-tony-dev / 29e908b / Dec 05", installed)
        update.new_root = dev
        update.agnos_running = "20.6"
        update.load_now()
        layout._set_current_layout(MainState.HOME)
        home._open_update_view()
        draw(layout, 2, last_frame=lambda: snap("home/update view, changes expand control"))
        tap(layout, dict(pane._tab_rects)[SP])
        assert gui_app.get_active_widget() is layout and pane.tab == SP, (type(gui_app.get_active_widget()), pane.tab)
        tap(layout, dict(pane._tab_rects)[BLUEPILOT])
        start = center(pane._body)
        touch(layout, start, MousePos(start.x, start.y - 130), start, start)
        assert gui_app.get_active_widget() is layout, "a drag opened the fullscreen view"

        pane.scroll.set_offset(-80)
        draw(layout, 1)
        original_offset = pane.scroll.offset
        tap(layout, pane._body)
        page = gui_app.get_active_widget()
        assert isinstance(page, UpdateChangesPage) and page.covers_screen
        assert page._changes.tab == BLUEPILOT
        draw(page, 2, last_frame=lambda: snap("home/update view, fullscreen changes"))
        assert page.rect.width == gui_app.width and page._changes._rows
        start = center(page._changes._body)
        touch(page, start, MousePos(start.x, start.y - 70), MousePos(start.x, start.y - 140),
              MousePos(start.x, start.y - 140))
        assert page._changes.scroll.offset < 0, "the fullscreen notes did not scroll"
        tap(page, dict(page._changes._tab_rects)[SP])
        assert page._changes.tab == SP and gui_app.get_active_widget() is page
        tap(page, page._close.rect)
        assert gui_app.get_active_widget() is layout and home.current_state == HomeLayoutState.UPDATE
        assert pane.tab == BLUEPILOT and pane.scroll.offset == original_offset

        tap(layout, dict(pane._tab_rects)[SP])
        tap(layout, pane._expand)
        page = gui_app.get_active_widget()
        assert isinstance(page, UpdateChangesPage), "the fullscreen control did not open the view"
        assert page._changes.tab == SP, "fullscreen changes did not start on the active tab"
        with mock.patch.object(ui_state, "is_onroad", return_value=True):
          draw(page, 1)
        assert gui_app.get_active_widget() is layout, "fullscreen changes stayed open while on-road"
      finally:
        gui_app.pop_widgets_to(layout, instant=True)
        update.new_root, update.agnos_running = saved
        home._set_state(HomeLayoutState.HOME)
        if seen_version is None:
          params.remove("BPLastSeenVersion")
        else:
          params.put("BPLastSeenVersion", seen_version, block=True)

    attempt("home/update view, fullscreen changes", fullscreen_changes)

    def installed_release_changes():
      from bluepilot.ui.widgets import recent_changes

      seen = params.get("BPLastSeenVersion")
      gui_app.pop_widgets_to(layout, instant=True)
      params.put("BPLastSeenVersion", "8.0.0", block=True)
      try:
        with mock.patch.object(recent_changes, "BASEDIR", release):
          manager = recent_changes.RecentChangesManager()
          manager.show_if_needed()
          page = gui_app.get_active_widget()
          assert isinstance(page, UpdateChangesPage) and page.covers_screen
          draw(page, 2, last_frame=lambda: snap("home-update view, installed release changes"))
          notes = page._changes._notes
          assert notes is not None and [r.version for r in notes.bp] == ["8.0.1"]
          assert not notes.commits and not notes.sp and not notes.op and not page._changes._tab_rects
          assert params.get("BPLastSeenVersion") == "8.0.0"

          rect = page._close.rect
          pos = MousePos(rect.x + rect.width / 2, rect.y + rect.height / 2)
          for pressed in (True, False):
            gui_app.mouse_events.append(MouseEvent(pos, 0, pressed, not pressed, pressed, time.monotonic()))
            try:
              draw(page, 1)
            finally:
              gui_app.mouse_events.clear()
          assert gui_app.get_active_widget() is layout and params.get("BPLastSeenVersion") == "8.0.1"
          recent_changes.RecentChangesManager().show_if_needed()
          assert gui_app.get_active_widget() is layout, "startup reopened acknowledged release notes"

          layout._sidebar._handle_info_click()
          manual = gui_app.get_active_widget()
          assert isinstance(manual, UpdateChangesPage)
          draw(manual, 1)
          assert manual._changes._notes == notes
      finally:
        gui_app.pop_widgets_to(layout, instant=True)
        if seen is None:
          params.remove("BPLastSeenVersion")
        else:
          params.put("BPLastSeenVersion", seen, block=True)

    attempt("home/update view, installed release changes", installed_release_changes)
  finally:
    for k in keys:
      params.remove(k)
    shutil.rmtree(tmp, ignore_errors=True)


# BluePilot's updater status (bluepilot/system/updated/status.py) in each state the Software card and panels show:
# (the status's fields, the stock updater params, managerState's word on the updater, the history written)
UPDATER_STATES: dict[str, tuple[dict, dict, bool | None, bool]] = {
  "downloading": ({"phase": "downloading", "detail": "Receiving objects", "percent": 45.0, "done_bytes": 182_000_000,
                   "rate": 4_200_000}, {"UpdaterState": "downloading..."}, True, True),
  "large files": ({"phase": "lfs", "detail": "Downloading large files"}, {"UpdaterState": "downloading..."}, True, True),
  "agnos": ({"phase": "agnos", "detail": "Writing system", "percent": 30.0, "agnos": {"from": "16.1", "to": "17"}},
            {"UpdaterState": "downloading..."}, True, True),
  "ready": ({"check": {"result": "available", "ahead": 0, "behind": 4, "remote": "d41e2a9c0ffee"}},
            {"UpdateAvailable": True, "UpdaterNewDescription": "8.0 / bp-dev / d41e2a9 / Dec 06",
             "UpdaterNewReleaseNotes": b"<h1>8.0</h1><ul><li>Software panel</li></ul>"}, True, True),
  "local build": ({"check": {"result": "kept_local", "ahead": 3, "behind": 0, "remote": "abc1234def",
                             "branch": "bp-8.0-tony-dev"}}, {}, True, True),
  "diverged": ({"check": {"result": "diverged", "ahead": 2, "behind": 5, "remote": "abc1234def"}},
               {"UpdaterFetchAvailable": True}, True, True),
  "failed with reason": ({"failures": 2, "error": {"text": "Cloning into x\nfatal: unable to access: Could not resolve host"}},
                         {"UpdateFailedCount": 2}, True, True),
  "ssh key refused": ({"failures": 76, "error": {"text": "git@github.com: Permission denied (publickey).\nfatal: Could not "
                                                         + "read from remote repository.",
                                                 "reason": "Origin refused this device's SSH key"}},
                      {"UpdateFailedCount": 76}, True, True),
  "updater not running": ({}, {}, False, True),
  "up to date": ({"check": {"result": "up_to_date", "remote": "bc11453aa"}}, {}, True, True),
  "no history": ({"check": {"result": "up_to_date", "remote": "bc11453aa"}},
                 {"LastUpdateTime": datetime.datetime(2026, 12, 5, 12, 0)}, True, False),
}
UPDATER_KEYS = ("UpdaterState", "UpdateFailedCount", "UpdaterFetchAvailable", "UpdateAvailable", "UpdaterNewDescription",
                "UpdaterNewReleaseNotes", "UpdaterTargetBranch", "DisableUpdates", "LastUpdateTime", "BPUpdaterStatus",
                "BPUpdaterHistory")


@contextlib.contextmanager
def updater_state(name: str):
  """Writes UPDATER_STATES[name] to the params, with managerState's word on the updater faked, and yields the panel's
  view of it (updater_view.panel_view); clears it all after."""
  from unittest import mock
  from openpilot.bluepilot.system.updated import status as st
  from openpilot.selfdrive.ui.bp.lib import updater_reader as ur, updater_view as uv
  from openpilot.selfdrive.ui.ui_state import ui_state
  params = ui_state.params
  fields, stock, running, history = UPDATER_STATES[name]
  now = st.wall_time()
  status = st.Status(pid=1, started=now - 900, phase_since=now - 40, next_check=now + 600, **fields)
  events = [st.Event(now - 7200, st.FAILURE, "Update failed", "Could not resolve host"),
            st.Event(now - 3600, st.RECOVERED, "Working again"),
            st.Event(now - 600, st.FOUND, "Update found", "bp-8.0-tony-dev bc11453"),
            st.Event(now - 540, st.DOWNLOADED, "Ready to install", "bp-8.0-tony-dev bc11453"),
            st.Event(now - 180, st.INSTALLED, "Installed", "bp-8.0-tony-dev bc11453, was d41e2a9")] if history else []
  for k in UPDATER_KEYS:
    params.remove(k)
  try:
    params.put("UpdaterCurrentDescription", "8.0 / bp-8.0-tony-dev / bc11453 / Dec 05", block=True)
    if name == "up to date":
      params.put("LastUpdateTime", datetime.datetime.fromtimestamp(now - 185, datetime.UTC).replace(tzinfo=None), block=True)
    for k, v in stock.items():  # block: read back at once below
      params.put_bool(k, v, block=True) if isinstance(v, bool) else params.put(k, v, block=True)
    params.put(st.STATUS_PARAM, status.to_dict(), block=True)
    if events:
      params.put(st.HISTORY_PARAM, [e.__dict__ for e in events], block=True)
    with mock.patch.object(ur, "updater_running", lambda sm: running), mock.patch.object(ur, "os_version", return_value="20.6"):
      reader = ur.UpdaterReader(params)
      reader.read(None)
      yield reader.view(False, uv.last_check(reader.params.last_update, now), now=now)
  finally:
    for k in UPDATER_KEYS:
      params.remove(k)


def draw_tici_software_panel(layout, draw, attempt, snap=lambda name: None) -> None:
  """BluePilot's Software panel on the 3X in each updater state: the title, the progress, the main button and the
  actions under the history match the status."""
  from unittest import mock
  from openpilot.selfdrive.ui.bp.layouts.settings import software_bp as sb
  from openpilot.selfdrive.ui.bp.lib.comma_utility import DownloadState, comma_utility
  from openpilot.selfdrive.ui.bp.lib import updater_view as uv
  from openpilot.selfdrive.ui.layouts.main import MainState, PanelType
  from openpilot.system.ui.lib.application import FontWeight, gui_app
  from openpilot.system.ui.lib.multilang import tr
  from openpilot.system.ui.lib.text_measure import measure_text_cached
  settings = layout._layouts[MainState.SETTINGS]
  for name in UPDATER_STATES:
    def run(name=name):
      with updater_state(name) as want:
        layout.open_settings(PanelType.SOFTWARE)
        panel = settings._panels[PanelType.SOFTWARE].instance
        if not isinstance(panel, sb.SoftwareLayoutBP):
          raise AssertionError(f"the Software panel is {type(panel).__name__}")
        panel._reader.force()
        draw(layout, 3, last_frame=lambda: snap(f"software {name}"))
        v = panel._view
        if (v.title, v.action, v.action_enabled) != (want.title, want.action, want.action_enabled):
          got, said = (v.title, v.action, v.action_enabled), (want.title, want.action, want.action_enabled)
          raise AssertionError(f"{got}, the status says {said}")
        if (v.progress is None) != (want.progress is None) or len(v.history) != len(want.history):
          raise AssertionError(f"progress {v.progress} history {len(v.history)}, want {want.progress} {len(want.history)}")
        targets = {t[0] for t in panel._targets}
        if want.action_enabled and want.action_text and "main" not in targets:
          raise AssertionError(f"no main button: {targets}")
        if name == "up to date":
          button = next(rect for target, rect, _ in panel._targets if target == "main")
          label = measure_text_cached(gui_app.font(FontWeight.BOLD), tr(v.action_text), sb.BUTTON_SIZE)
          if label.x > button.width - 2 * sb.BUTTON_PAD_X:
            raise AssertionError(f"{v.action_text!r} is clipped in the main button")
        if want.notes and sb.NOTES not in targets:
          raise AssertionError(f"no What's New: {targets}")
        if want.error and "error" not in targets:
          raise AssertionError(f"the failure can't be opened: {targets}")
        if want.action == uv.INSTALL and v.action_text != "Install":
          raise AssertionError(v.action_text)
        if (sb.CHECK in targets) != want.check_enabled:
          raise AssertionError(f"Refresh {'missing' if want.check_enabled else 'drawn'}: {targets}")
        if bool(want.history) != (sb.HISTORY in targets):
          raise AssertionError(f"history {len(want.history)} but its tap {'missing' if want.history else 'there'}")
        if name == "up to date":
          with mock.patch.object(sb, "_text", wraps=sb._text) as labels:
            # the update card spans the panel: at 384 wide its button is as narrow as at the old 680-wide panel's
            draw(panel, 1, rect=rl.Rectangle(0, 0, 384, gui_app.height))
          button = next(rect for target, rect, _ in panel._targets if target == "main")
          button_lines = [call.args[:4] for call in labels.call_args_list
                          if rl.check_collision_point_rec(rl.Vector2(*call.args[1:3]), button)]
          assert len(button_lines) == 2, button_lines
          assert " ".join(line[0] for line in button_lines) == tr(v.action_text), button_lines
          for line, x, y, size in button_lines:
            measured = measure_text_cached(gui_app.font(FontWeight.BOLD), line, size)
            assert x + measured.x <= button.x + button.width and y + measured.y <= button.y + button.height, button_lines
    attempt(f"settings/software panel, {name}", run)
  draw_tici_software_history(layout, draw, attempt)

  from openpilot.bluepilot.system import github_key as gk
  from openpilot.selfdrive.ui.bp.layouts.settings import utilities_dialog as ud
  from openpilot.selfdrive.ui.bp.lib import github_key_jobs as kj

  def open_utilities(key: gk.KeyState, case: str = ""):
    """The Software panel's Utilities button, then the page it opens, drawn with the key in `key`'s state."""
    with mock.patch.object(kj.github_key_jobs, "state", return_value=key):
      layout.open_settings(PanelType.SOFTWARE)
      panel = settings._panels[PanelType.SOFTWARE].instance
      panel._reader.force()  # the panel reads the key with the updater, once a second
      draw(layout, 3)
      name, _, action = next(target for target in panel._targets if target[0] == sb.UTILITIES)
      row = next(row for row in panel._rows() if row.name == name)
      if row.title != tr("Repair & Utilities") or (row.value == tr("Restore the GitHub SSH key")) != key.needs_restore:
        raise AssertionError(f"Repair & Utilities reads {row.title!r}, {row.value!r} with {key}")
      action()
      page = gui_app.get_active_widget()
      if not isinstance(page, ud.UtilitiesDialog):
        raise AssertionError(f"Utilities opened {type(page).__name__}")
      draw(page, 2, last_frame=lambda: snap(f"utilities {case}") if case else None)
      return page

  for state in DownloadState:
    def run_utility(state=state):
      with mock.patch.object(comma_utility, "state", state):
        page = open_utilities(gk.KeyState())
        try:
          assert (ud.DOWNLOAD in {job for _, job in page._targets}) == (state is not DownloadState.DOWNLOADING)
        finally:
          gui_app.pop_widget()
    attempt(f"settings/software comma utility, {state.name}", run_utility)

  keys = {
    "no key": gk.KeyState(),
    "key not backed up": gk.KeyState(on_device=True, kept=True),
    "key only in home": gk.KeyState(on_device=True, backed_up=True, backup_current=True, backup_date="2026-12-11 23:12:00"),
    "key gone after AGNOS": gk.KeyState(backed_up=True, backup_date="2026-11-22 01:34:10"),
    "key backed up": gk.KeyState(on_device=True, kept=True, backed_up=True, backup_current=True, backup_date="2026-12-11 23:12:00"),
  }
  for case, key in keys.items():
    def run_key(key=key, case=case):
      page = open_utilities(key, case)
      try:
        jobs = {job for _, job in page._targets}
        want = {b[0] for b in ud.key_buttons(key, "", True) if b[2]}
        if not want <= jobs:
          raise AssertionError(f"{want - jobs} not drawn: {jobs}")
      finally:
        gui_app.pop_widget()
    attempt(f"settings/software utilities, {case}", run_key)

  draw_tici_repairs(layout, draw, attempt, snap)
  layout.open_settings(PanelType.DEVICE)


MODULES = [{"name": n, "path": n, "url": f"github.com/example/{n}", "pinned": "c94c58e3" + "0" * 32,
            "checkedOut": "c94c58e3" + "0" * 32, "state": "current", "dirty": False, "pinnedPresent": True}
           for n in ("opendbc_repo", "panda", "jetlink_repo", "msgq_repo", "rednose_repo", "teleoprtc_repo",
                     "tinygrad_repo", "openpilot/sunnypilot/neural_network_data")]
PREVIEW = {"branch": "bp-8.0-tony-dev", "url": "github.com/example/bluepilot", "head": "8482dbe4" + "0" * 32,
           "target": "6dda9787" + "0" * 32, "ahead": 2, "behind": 3, "changed": 3, "staged": True}


def draw_tici_repairs(layout, draw, attempt, snap) -> None:
  """The 3X Repair & Utilities page's repairs in each state, the Reset to Origin page in each phase (and a hold that
  starts the reset), and the Submodules page's cards."""
  from unittest import mock
  from openpilot.bluepilot.system import software_repair as sr
  from openpilot.bluepilot.system.updated import status as st
  from openpilot.selfdrive.ui.bp.layouts.settings import reset_dialog as rd
  from openpilot.selfdrive.ui.bp.layouts.settings import submodules_dialog as sd
  from openpilot.selfdrive.ui.bp.layouts.settings import utilities_dialog as ud
  from openpilot.selfdrive.ui.bp.lib import software_cards as sc
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app, MouseEvent, MousePos

  now = st.wall_time()
  differs = [dict(m) for m in MODULES]
  differs[1].update(state="differs", checkedOut="2d71f0b1" + "0" * 32, dirty=True)
  job = {"state": sr.RUNNING, "step": "Repairing file ownership", "started": now, "finished": None, "error": "", "result": {}}
  repairs = {
    "all clear": (sc.RepairData(MODULES, None, None), False),
    "update downloaded, a submodule differs": (sc.RepairData(differs, None, None), True),
    "repairing": (sc.RepairData(differs, None, {**job, "action": sr.OWNERSHIP}, busy=True), True),
    "reset failed": (sc.RepairData(MODULES, None, {**job, "action": sr.RESET, "state": sr.FAILED, "finished": now,
                                                    "error": "Origin didn't answer within 30 s"}), False),
    "prebuilt, submodules syncing": (sc.RepairData(differs, {"state": "running", "target": "all"}, None, prebuilt=True,
                                                    busy=True), False),
  }

  class Reader:
    def __init__(self, data):
      self.data = data

    def poll(self):
      pass

    def force(self):
      pass

  for case, (data, downloaded) in repairs.items():
    def run_repairs(case=case, data=data, downloaded=downloaded):
      ui_state.params.put_bool("UpdateAvailable", downloaded)
      page = ud.UtilitiesDialog()
      gui_app.push_widget(page)
      try:
        page._repairs = Reader(data)  # ty: ignore[invalid-assignment]
        draw(page, 2, last_frame=lambda: snap(f"repair {case}"))
        jobs = {job for _, job in page._targets}
        rows = page._rows()
        if [r.job for r in rows] != [ud.RESTART, ud.OWNERSHIP, ud.DISCARD, ud.SYNC, ud.REBUILD, ud.RESET]:
          raise AssertionError([r.job for r in rows])
        want = {r.job for r in rows if r.enabled}
        if {j for j in jobs if j in {r.job for r in rows}} != want:
          raise AssertionError(f"pressable {jobs}, want {want}")
        if (ud.DISCARD in want) != (downloaded and not data.busy):
          raise AssertionError(f"Discard {'on' if ud.DISCARD in want else 'off'} with downloaded={downloaded}")
        if data.repair_job and data.repair_job["action"] == sr.OWNERSHIP and \
           next(r for r in rows if r.job == ud.OWNERSHIP).detail != "Repairing file ownership...":
          raise AssertionError("the running repair isn't on its row")
        if data.prebuilt and ud.REBUILD in want:
          raise AssertionError("Rebuild offered on a prebuilt build")
      finally:
        gui_app.pop_widget()
        ui_state.params.remove("UpdateAvailable")
    attempt(f"settings/software repair, {case}", run_repairs)

  preview = {"action": sr.PREVIEW, "state": sr.DONE, "step": "", "started": now, "finished": now, "error": "",
             "result": PREVIEW}
  reset = {"action": sr.RESET, "state": sr.RUNNING, "step": "Saving a backup", "started": now, "finished": None,
           "error": "", "result": {"branch": PREVIEW["branch"], "target": PREVIEW["target"],
                                   "backup": "bp-backup/2026-12-11-214000"}}
  phases = {
    "asking": (None, False, set()),
    "ready": (preview, False, {rd.CANCEL, rd.HOLD}),
    "ready, matches origin": ({**preview, "result": {**PREVIEW, "ahead": 0, "behind": 0, "changed": 0, "staged": False}},
                              False, {rd.CANCEL, rd.HOLD}),
    "origin unreachable": ({**preview, "state": sr.FAILED, "error": "Could not resolve github.com"}, False,
                           {rd.CANCEL, rd.RETRY}),
    "resetting": (reset, True, set()),
    "reset failed": ({**reset, "state": sr.FAILED, "error": "git reset failed"}, True, {rd.CANCEL}),
    "rebooting": ({**reset, "state": sr.DONE, "step": "Rebooting"}, True, set()),
  }
  for case, (job_state, resetting, want) in phases.items():
    def run_reset(case=case, job_state=job_state, resetting=resetting, want=want):
      with mock.patch.object(rd.sr, "start"), mock.patch.object(rd.sr, "job", return_value=job_state):
        page = rd.ResetDialog()
        gui_app.push_widget(page)
        try:
          page._requested_at, page._resetting = now - 1, resetting
          draw(page, 2, last_frame=lambda: snap(f"reset {case}"))
          names = {name for _, name in page._targets}
          if names != want:
            raise AssertionError(f"{page.phase}: buttons {names}, want {want}")
        finally:
          gui_app.pop_widget()
    attempt(f"settings/software reset, {case}", run_reset)

  def hold_to_reset():
    clock = [1000.0]  # a quarter second a frame
    with mock.patch.object(rd.sr, "start") as start, mock.patch.object(rd.sr, "job", return_value=preview), \
         mock.patch.object(rd.time, "monotonic", lambda: clock[0]):
      page = rd.ResetDialog()
      gui_app.push_widget(page)
      try:
        page._requested_at = now - 1
        draw(page, 2)
        start.reset_mock()
        hold = page._hold_rect()
        assert hold is not None, "no Hold to Reset when ready"
        pos = MousePos(hold.x + hold.width / 2, hold.y + hold.height / 2)
        for i in range(12):  # held for 12 frames, 3 s by the patched clock
          gui_app.mouse_events.append(MouseEvent(pos, 0, i == 0, False, True, clock[0]))
          try:
            draw(page, 1)
          finally:
            gui_app.mouse_events.clear()
          clock[0] += 0.25
          if i == 6 and start.called:
            raise AssertionError("the reset started before the hold finished")
        start.assert_called_once_with(sr.RESET, PREVIEW["target"])
      finally:
        gui_app.pop_widget()
  attempt("settings/software reset, hold starts the reset", hold_to_reset)

  submodule_cases = {
    "all current": (MODULES, None),
    "one differs": (differs, None),
    "syncing": (differs, {"state": "running", "target": "all", "started": now, "finished": None, "error": ""}),
  }
  for case, (modules, sync) in submodule_cases.items():
    def run_submodules(case=case, modules=modules, sync=sync):
      with mock.patch.object(sd.submodules, "listing", return_value={"submodules": modules, "job": sync}):
        page = sd.SubmodulesDialog()
        gui_app.push_widget(page)
        try:
          page._read()
          page._read_at = float("inf")
          draw(page, 2, last_frame=lambda: snap(f"submodules {case}"))
          targets = {t for _, t in page._targets}
          want = set() if sync else {m["path"] for m in modules if m["state"] != "current"}
          if want:
            want.add("all")
          if targets != want:
            raise AssertionError(f"Sync on {targets}, want {want}")
        finally:
          gui_app.pop_widget()
    attempt(f"settings/software submodules, {case}", run_submodules)


def draw_tici_software_history(layout, draw, attempt) -> None:
  """The 3X Software panel's Refresh beside Install, and the full history it opens: from the card, with the updater's
  40 events and a long failure (scrolled to the end), empty, and closed by its X."""
  from unittest import mock
  from openpilot.bluepilot.system.updated import status as st
  from openpilot.selfdrive.ui.bp.layouts.settings import software_bp as sb
  from openpilot.selfdrive.ui.bp.layouts.settings.updater_history import UpdaterHistoryDialog
  from openpilot.selfdrive.ui.layouts.main import MainState, PanelType
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app, MouseEvent, MousePos
  settings = layout._layouts[MainState.SETTINGS]

  def tap(widget, rect) -> None:
    pos = MousePos(rect.x + rect.width / 2, rect.y + rect.height / 2)
    for pressed in (True, False):
      gui_app.mouse_events.append(MouseEvent(pos, 0, pressed, not pressed, pressed, time.monotonic()))
      try:
        draw(widget, 1)
      finally:
        gui_app.mouse_events.clear()

  def panel_target(panel, name):
    target = next((t for t in panel._targets if t[0] == name), None)
    if target is None:
      raise AssertionError(f"{name} not drawn: {[t[0] for t in panel._targets]}")
    return target[1]

  def open_panel():
    layout.open_settings(PanelType.SOFTWARE)
    panel = settings._panels[PanelType.SOFTWARE].instance
    panel._reader.force()
    panel._waiting_since = 0.0
    draw(layout, 3)
    return panel

  def refresh():
    with updater_state("ready"):
      panel = open_panel()
      calls = []
      # the panel's git reads of the submodules run on a thread: only what the tap sent counts
      with mock.patch.object(sb.subprocess, "run", lambda *a, **k: a[0][:1] == ["git"] or calls.append(a[0])):
        tap(layout, panel_target(panel, sb.CHECK))
      if calls != [["pkill", "-SIGUSR1", "-f", sb.STOCK_TITLE]]:
        raise AssertionError(f"Refresh sent {calls}")
      draw(layout, 2)
      if panel._view.action != sb.uv.INSTALL or not panel._view.action_enabled:
        raise AssertionError(f"Install went with the check: {panel._view}")
      if panel._view.check_text != "Waiting..." or sb.CHECK in {t[0] for t in panel._targets}:
        raise AssertionError(f"Refresh still pressable while updated answers: {panel._view.check_text}")
  attempt("settings/software history, refresh beside install", refresh)

  def full_history():
    with updater_state("failed with reason"):
      now = st.wall_time()
      kinds = [(st.FOUND, "Update found", "bp-8.0-tony-dev d41e2a9, 4 commits"),
               (st.FAILURE, "Update failed", "Could not resolve host: github.com (the device was offline for the "
                                             + "whole attempt, after 3 retries)"),
               (st.RECOVERED, "Working again", "after 2 failed attempts"),
               (st.DOWNLOADED, "Ready to install", "bp-8.0-tony-dev d41e2a9"),
               (st.INSTALLED, "Installed", "bp-8.0-tony-dev d41e2a9, was bc11453")]
      events = [st.Event(now - (st.HISTORY_LEN - i) * 5400, *kinds[i % len(kinds)]) for i in range(st.HISTORY_LEN)]
      ui_state.params.put(st.HISTORY_PARAM, [e.__dict__ for e in events], block=True)
      panel = open_panel()
      try:
        tap(layout, panel_target(panel, sb.HISTORY))
        dialog = gui_app._nav_stack[-1]
        if not isinstance(dialog, UpdaterHistoryDialog):
          raise AssertionError(f"a tap on History pushed {type(dialog).__name__}")
        draw(dialog, 3)
        if len(dialog._entries) != st.HISTORY_LEN or not dialog._error:
          raise AssertionError(f"{len(dialog._entries)} entries, error {dialog._error!r}")
        if [event.title for event in dialog._entries[:2]] != ["Installed", "Downloaded"]:
          raise AssertionError(f"latest events {dialog._entries[:2]}")
        if dialog._content_h <= gui_app.height:
          raise AssertionError(f"40 events fit in {dialog._content_h}: nothing to scroll")
        dialog._scroll.set_offset(-dialog._content_h)
        draw(dialog, 3)
        tap(dialog, dialog._close.rect)
        if gui_app._nav_stack[-1] is dialog:
          raise AssertionError("Close did not close the history")
      finally:
        if gui_app._nav_stack[-1] is not layout and layout in gui_app._nav_stack:
          gui_app.pop_widgets_to(layout, instant=True)
  attempt("settings/software history, full", full_history)

  def empty_history():
    with updater_state("no history"):
      dialog = UpdaterHistoryDialog()
      dialog.show_event()
      draw(dialog, 3)
      if dialog._entries:
        raise AssertionError(f"entries {dialog._entries}")
  attempt("settings/software history, empty", empty_history)


def draw_companion_bluetooth(layout, draw, attempt, snap=lambda name: None) -> None:
  """The Companion page with Bluetooth in each state setup.status() reports: the comma 3X panel's status line, the
  comma four page's Bluetooth row. The radio is AGNOS's own, so there is no install state."""
  from unittest import mock
  from openpilot.bluepilot.system.bluetooth import setup
  from openpilot.system.ui.lib.application import gui_app

  for name, (status, enabled, available) in COMPANION_BLUETOOTH_STATES.items():
    def run(name=name, status=status, enabled=enabled, available=available):
      with (mock.patch.object(setup, "status", return_value=status), mock.patch.object(setup, "enabled", return_value=enabled),
            mock.patch.object(setup, "available", return_value=available),
            mock.patch.object(setup, "pairing_available", return_value=status == "Bluetooth is on")):
        if FAMILY == "tici":
          from openpilot.selfdrive.ui.bp.layouts.settings.companion_panel import CompanionPanel
          panel = CompanionPanel()
          draw(panel, 3, last_frame=lambda: snap(f"companion {name}"))
          if panel._status != status:
            raise AssertionError(f"status line {panel._status!r}, setup says {status!r}")
        else:
          from openpilot.selfdrive.ui.bp.widgets.companion_setup import CompanionSetup, short_status
          page = CompanionSetup()
          gui_app.push_widget(page)
          try:
            draw(page, 20, last_frame=lambda: snap(f"companion {name}"))  # past the push animation
            row = page._bluetooth
            if row.get_value() != short_status(status) or row.enabled != (enabled or available):
              raise AssertionError(f"bluetooth row {row.get_value()!r} enabled={row.enabled} for {status!r}")
            # one line, as tall as a one-word value: a wrapped value shrinks the row's title
            width = row._width_hint()
            height = row._sub_label.get_content_height(width)
            row._sub_label.set_text("Off")
            if height > row._sub_label.get_content_height(width):
              raise AssertionError(f"bluetooth row {short_status(status)!r} wraps")
          finally:
            gui_app.pop_widgets_to(layout, instant=True)
    attempt(f"companion/bluetooth, {name}", run)


def draw_mici_software_panel(layout, draw, attempt, snap=lambda name: None) -> None:
  """BluePilot's Software panel on the comma four: the status card after the version in each updater state, the restart
  button before uninstall, and the history page it opens; the utilities page in each download and key state, and
  install now asking to back the GitHub key up before an AGNOS flash."""
  from openpilot.system.ui.lib.application import gui_app
  from openpilot.selfdrive.ui.ui_state import ui_state
  from unittest import mock
  from openpilot.selfdrive.ui.bp.lib.comma_utility import DownloadState, comma_utility
  from openpilot.selfdrive.ui.bp.mici.layouts.settings.software_mici import SoftwareLayoutMiciBP, UpdaterHistoryMici
  real_push = gui_app.push_widget

  def order():
    panel = SoftwareLayoutMiciBP()
    items = panel._scroller._items
    names = [getattr(i, "text", type(i).__name__) for i in items]
    if (items[1] is not panel._status or items[-3] is not panel._submodules_button
        or items[-2] is not panel._utility_button or "uninstall" not in names[-1]):
      raise AssertionError(f"items {names}")
  attempt("settings/software mici, order", order)

  for name in UPDATER_STATES:
    def run(name=name):
      with updater_state(name) as want:
        panel = SoftwareLayoutMiciBP()
        card = panel._status
        real_push(panel)
        try:
          draw(panel, 3)
          card._reader.force()
          draw(card, 2, rect=rl.Rectangle(0, 0, card.rect.width, card.rect.height))
          if card._title != want.title:
            raise AssertionError(f"card {card._title!r}, the status says {want.title!r}")
          pushed: list = []
          gui_app.push_widget = pushed.append  # ty: ignore[invalid-assignment]
          try:
            tap = card._click_callback
            assert tap is not None, "the status card has no tap action"
            tap()
          finally:
            gui_app.push_widget = real_push
          if len(pushed) != 1 or not isinstance(pushed[0], UpdaterHistoryMici):
            raise AssertionError(f"a tap pushed {pushed}")
          page = pushed[0]
          rows = len(page._scroller._items)
          if rows != max(1, len(want.history)):
            raise AssertionError(f"{rows} history rows for {len(want.history)} events")
          real_push(page)
          draw(page, 20)  # past the push animation
        finally:
          gui_app.pop_widgets_to(layout, instant=True)
    attempt(f"settings/software mici, {name}", run)

  from openpilot.bluepilot.system import github_key as gk
  from openpilot.selfdrive.ui.bp.lib import github_key_jobs as kj
  from openpilot.selfdrive.ui.bp.mici.layouts.settings import utilities_mici as um
  from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
  from openpilot.system.ui.lib.application import MousePos

  def open_utilities(key: gk.KeyState, case: str = ""):
    """The Software panel's utilities button, then the page it pushes, drawn with the key in `key`'s state."""
    with mock.patch.object(kj.github_key_jobs, "state", return_value=key):
      panel = SoftwareLayoutMiciBP()
      button = panel._utility_button
      panel._update_state()
      draw(button, 3, rect=rl.Rectangle(0, 0, button.rect.width, button.rect.height))
      want = "restore ssh key" if key.needs_restore else "reset, rebuild, key"
      if button.get_value() != want:
        raise AssertionError(f"utilities reads {button.get_value()!r} with {key}")
      pushed: list = []
      gui_app.push_widget = pushed.append  # ty: ignore[invalid-assignment]
      try:
        tap = button._click_callback
        assert tap is not None, "utilities has no tap action"
        tap()
      finally:
        gui_app.push_widget = real_push
      if len(pushed) != 1 or not isinstance(pushed[0], um.UtilitiesMici):
        raise AssertionError(f"utilities pushed {pushed}")
      page = pushed[0]
      real_push(page)
      draw(page, 20, last_frame=lambda: snap(f"utilities {case}") if case else None)  # past the push animation
      return page

  values = ("download to /data", "downloading...", "saved to /data", "failed, tap to retry")
  for state, value in zip(DownloadState, values, strict=True):
    def run_utility(state=state, value=value):
      with mock.patch.object(comma_utility, "state", state):
        try:
          button = open_utilities(gk.KeyState())._utility
          assert button.get_value() == value, button.get_value()
          assert button.enabled == (state is not DownloadState.DOWNLOADING)
          assert button._click_callback == comma_utility.start
        finally:
          gui_app.pop_widgets_to(layout, instant=True)
    attempt(f"settings/software comma utility, {state.name}", run_utility)

  keys = {  # (state, the second key button's label, which key buttons are enabled)
    "no key": (gk.KeyState(), "restore key", (False, False, False)),
    "key not backed up": (gk.KeyState(on_device=True, kept=True), "restore key", (True, False, True)),
    "key only in home": (gk.KeyState(on_device=True, backed_up=True, backup_current=True), "keep key", (True, True, True)),
    "key gone after AGNOS": (gk.KeyState(backed_up=True, backup_date="2026-11-22 01:34:10"), "restore key", (False, True, False)),
    "key backed up": (gk.KeyState(on_device=True, kept=True, backed_up=True, backup_current=True), "restore key",
                      (True, True, True)),
  }
  for case, (key, second, enabled) in keys.items():
    def run_key(key=key, second=second, enabled=enabled, case=case):
      try:
        page = open_utilities(key, case)
        buttons = (page._backup, page._restore, page._test)
        if page._restore.text != second:
          raise AssertionError(f"{page._restore.text!r}, want {second!r}")
        if tuple(b.enabled for b in buttons) != enabled:
          raise AssertionError(f"enabled {[b.enabled for b in buttons]}, want {enabled}")
      finally:
        gui_app.pop_widgets_to(layout, instant=True)
    attempt(f"settings/software utilities mici, {case}", run_key)

  def install_guard():
    panel = SoftwareLayoutMiciBP()
    install = next(i for i in panel._scroller._items if isinstance(i, um.InstallUpdateButton))
    if not isinstance(install, um.InstallUpdateButtonBP):
      raise AssertionError(f"install now is {type(install).__name__}")
    pushed: list = []
    gui_app.push_widget = pushed.append  # ty: ignore[invalid-assignment]
    try:
      with mock.patch.object(kj, "backup_due", return_value="20.7"), \
           mock.patch.object(ui_state.params, "put_bool") as put_bool:
        install._handle_mouse_release(MousePos(0, 0))
        put_bool.assert_not_called()
    finally:
      gui_app.push_widget = real_push
    if len(pushed) != 1 or not isinstance(pushed[0], BigConfirmationDialog):
      raise AssertionError(f"install now pushed {pushed}")
    real_push(pushed[0])
    try:
      draw(pushed[0], 20, last_frame=lambda: snap("install guard"))
    finally:
      gui_app.pop_widgets_to(layout, instant=True)
  attempt("settings/software mici, install guard", install_guard)

  draw_mici_repairs(layout, draw, attempt, snap)


def mici_one_line(button, what: str) -> None:
  """A comma four button's value on one line, as tall as a one-word value: a wrapped value shrinks the button's title."""
  width, value = button._subtitle_width_hint(), button.get_value()
  if width <= 0:
    raise AssertionError(f"{what} not drawn")
  height = button._sub_label.get_content_height(width)
  button._sub_label.set_text("Off")
  try:
    if height > button._sub_label.get_content_height(width):
      raise AssertionError(f"{what} {value!r} wraps")
  finally:
    button._sub_label.set_text(value)


def snap_buttons(draw, snap, name: str, buttons) -> None:
  """Each comma four button on its own, for a look at the saved frames (a page's list shows only the first)."""
  if not PNG_DIR:
    return
  for i, button in enumerate(buttons):
    draw(button, 1, rect=rl.Rectangle(0, 0, button.rect.width, button.rect.height),
         last_frame=lambda i=i: snap(f"{name} {i}"))


def draw_mici_repairs(layout, draw, attempt, snap) -> None:
  """The comma four's repairs on its repair & tools page in each state (with the Software panel's value for each), the
  reset page in each phase and its slider starting the reset, and the submodules page; every value on one line."""
  from unittest import mock
  from openpilot.bluepilot.system import software_repair as sr
  from openpilot.bluepilot.system.updated import status as st
  from openpilot.bluepilot.system import github_key as gk
  from openpilot.selfdrive.ui.bp.lib import github_key_jobs as kj
  from openpilot.selfdrive.ui.bp.lib import software_cards as sc
  from openpilot.selfdrive.ui.bp.mici.layouts.settings import repair_mici as rm
  from openpilot.selfdrive.ui.bp.mici.layouts.settings import utilities_mici as um
  from openpilot.selfdrive.ui.mici.widgets.button import BigButton
  from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app
  real_push = gui_app.push_widget

  class Reader:
    def __init__(self, data):
      self.data = data

    def poll(self):
      pass

    def force(self):
      pass

  now = st.wall_time()
  differs = [dict(m) for m in MODULES]
  differs[1].update(state="differs", checkedOut="2d71f0b1" + "0" * 32, dirty=True)
  differs[3].update(state="missing", checkedOut="")
  job = {"state": sr.RUNNING, "step": "Repairing file ownership", "started": now, "finished": None, "error": "", "result": {}}
  free = {rm.RESTART, sr.OWNERSHIP, sr.REBUILD, sr.RESET}
  repairs = {  # data, an update downloaded, the enabled buttons, {button: value}
    "all clear": (sc.RepairData(MODULES, None, None), False, free,
                  {rm.SYNC: "8 of 8 current", sr.DISCARD: "none downloaded"}),
    "update downloaded, submodules differ": (sc.RepairData(differs, None, None), True, free | {sr.DISCARD, rm.SYNC},
                                             {rm.SYNC: "2 out of sync", sr.DISCARD: "ready to install"}),
    "repairing": (sc.RepairData(differs, None, {**job, "action": sr.OWNERSHIP}, busy=True), True, {rm.RESTART},
                  {sr.OWNERSHIP: "repairing..."}),
    "ownership fixed": (sc.RepairData(MODULES, None, {**job, "action": sr.OWNERSHIP, "state": sr.DONE, "finished": now,
                                                      "result": {"paths": 1204}}), False, free,
                        {sr.OWNERSHIP: "fixed 1204 files"}),
    "resetting": (sc.RepairData(MODULES, None, {**job, "action": sr.RESET, "step": "Syncing submodules"}, busy=True),
                  False, {rm.RESTART}, {sr.RESET: "syncing..."}),
    "reset failed": (sc.RepairData(MODULES, None, {**job, "action": sr.RESET, "state": sr.FAILED, "finished": now,
                                                   "error": "Origin didn't answer within 30 s"}), False, free,
                     {sr.RESET: "reset failed"}),
    "prebuilt, submodules syncing": (sc.RepairData(differs, {"state": "running", "target": "all"}, None, prebuilt=True,
                                                   busy=True), False, {rm.RESTART},
                                     {sr.REBUILD: "came prebuilt", rm.SYNC: "syncing..."}),
  }
  for case, (data, downloaded, enabled, values) in repairs.items():
    def run_repairs(case=case, data=data, downloaded=downloaded, enabled=enabled, values=values):
      ui_state.params.put_bool("UpdateAvailable", downloaded)
      with mock.patch.object(kj.github_key_jobs, "state", return_value=gk.KeyState(on_device=True, kept=True)):
        page = um.UtilitiesMici()
        page._reader = page._repairs._reader = Reader(data)  # ty: ignore[invalid-assignment]
        real_push(page)
        try:
          draw(page, 20, last_frame=lambda: snap(f"repair mici {case}"))  # past the push animation
          buttons = page._repairs.buttons
          if list(buttons) != list(rm.REPAIRS) or page._scroller._items[:len(buttons)] != list(buttons.values()):
            raise AssertionError(f"repairs {list(buttons)}")
          on = {job for job, button in buttons.items() if button.enabled}
          if on != enabled:
            raise AssertionError(f"enabled {sorted(on)}, want {sorted(enabled)}")
          for job, value in values.items():
            if buttons[job].get_value() != value:
              raise AssertionError(f"{job} reads {buttons[job].get_value()!r}, want {value!r}")
          for job, button in buttons.items():
            mici_one_line(button, job)
          snap_buttons(draw, snap, f"repair mici {case}", buttons.values())
          summary = rm.summary(data, False, now)
          if data.repair_job and summary == "reset, rebuild, key":
            raise AssertionError(f"the Software panel misses the repair: {summary!r}")
        finally:
          gui_app.pop_widgets_to(layout, instant=True)
          ui_state.params.remove("UpdateAvailable")
    attempt(f"settings/software repair mici, {case}", run_repairs)

  preview = {"action": sr.PREVIEW, "state": sr.DONE, "step": "", "started": now, "finished": now, "error": "",
             "result": PREVIEW}
  reset = {"action": sr.RESET, "state": sr.RUNNING, "step": "Saving a backup", "started": now, "finished": None,
           "error": "", "result": {"branch": PREVIEW["branch"], "target": PREVIEW["target"],
                                   "backup": "bp-backup/2026-12-11-214000"}}
  phases = {  # job, resetting, the status, the buttons after it
    "asking": (None, False, "asking origin...", []),
    "ready": (preview, False, "origin 6dda978", ["local commits", "changed files", "downloaded update", "kept",
                                                 "removed work", "slide to reset"]),
    "ready, matches origin": ({**preview, "result": {**PREVIEW, "ahead": 0, "behind": 0, "changed": 0, "staged": False}},
                              False, "origin 6dda978", ["nothing to remove", "kept", "removed work", "slide to reset"]),
    "origin unreachable": ({**preview, "state": sr.FAILED, "error": "Could not resolve github.com"}, False,
                           "origin unreachable", ["Could not resolve github.com", "try again"]),
    "resetting": (reset, True, "saving backup...", []),
    "reset failed": ({**reset, "state": sr.FAILED, "error": "git reset failed"}, True, "reset failed",
                     ["git reset failed", "backup branch"]),
    "rebooting": ({**reset, "state": sr.DONE, "step": "Rebooting"}, True, "rebooting...", []),
  }
  for case, (job_state, resetting, status, rows) in phases.items():
    def run_reset(case=case, job_state=job_state, resetting=resetting, status=status, rows=rows):
      with mock.patch.object(rm.sr, "start"), mock.patch.object(rm.sr, "job", return_value=job_state):
        page = rm.ResetMici()
        real_push(page)
        try:
          page._requested_at, page._resetting, page._read_at = now - 1, resetting, 0.0
          draw(page, 20, last_frame=lambda: snap(f"reset mici {case}"))
          items = [b for b in page._scroller._items if isinstance(b, BigButton)]
          if items[0] is not page._status or [b.text for b in items[1:]] != rows:
            raise AssertionError(f"{page.phase}: {[getattr(b, 'text', b) for b in items]}, want {rows}")
          if page._status.get_value() != status:
            raise AssertionError(f"{page.phase}: status {page._status.get_value()!r}, want {status!r}")
          for button in items:
            if not getattr(button, "_scroll", False):
              mici_one_line(button, button.text)
          snap_buttons(draw, snap, f"reset mici {case}", items)
          if "slide to reset" in rows and not page._confirm.enabled:
            raise AssertionError("slide to reset is off while parked")
        finally:
          gui_app.pop_widgets_to(layout, instant=True)
    attempt(f"settings/software reset mici, {case}", run_reset)

  def slide_starts_reset():
    with mock.patch.object(rm.sr, "start") as start, mock.patch.object(rm.sr, "job", return_value=preview):
      page = rm.ResetMici()
      real_push(page)
      try:
        page._requested_at, page._read_at = now - 1, 0.0
        draw(page, 20)
        start.reset_mock()
        pushed: list = []
        gui_app.push_widget = pushed.append  # ty: ignore[invalid-assignment]
        try:
          tap = page._confirm._click_callback
          assert tap is not None, "slide to reset has no tap action"
          tap()
        finally:
          gui_app.push_widget = real_push
        if len(pushed) != 1 or not isinstance(pushed[0], BigConfirmationDialog):
          raise AssertionError(f"slide to reset pushed {pushed}")
        start.assert_not_called()
        pushed[0]._confirm_callback()
        start.assert_called_once_with(sr.RESET, PREVIEW["target"])
        if not page._resetting:
          raise AssertionError("the page didn't move on to the reset")
      finally:
        gui_app.pop_widgets_to(layout, instant=True)
  attempt("settings/software reset mici, slider starts the reset", slide_starts_reset)

  submodule_cases = {  # data, the enabled rows, sync all's value
    "all current": (sc.RepairData(MODULES, None, None), set(), "8 of 8 current"),
    "two differ": (sc.RepairData(differs, None, None), {"all", differs[1]["path"], differs[3]["path"]}, "2 out of sync"),
    "syncing": (sc.RepairData(differs, {"state": "running", "target": "all"}, None, busy=True), set(), "syncing..."),
  }
  for case, (data, enabled, value) in submodule_cases.items():
    def run_submodules(case=case, data=data, enabled=enabled, value=value):
      page = rm.SubmodulesMici()
      page._reader = Reader(data)  # ty: ignore[invalid-assignment]
      real_push(page)
      try:
        draw(page, 20, last_frame=lambda: snap(f"submodules mici {case}"))
        if list(page._rows) != [m["path"] for m in data.modules or []]:
          raise AssertionError(f"rows {list(page._rows)}")
        on = {path for path, row in page._rows.items() if row.enabled} | ({"all"} if page._sync_all.enabled else set())
        if on != enabled:
          raise AssertionError(f"enabled {sorted(on)}, want {sorted(enabled)}")
        if page._sync_all.get_value() != value:
          raise AssertionError(f"sync all reads {page._sync_all.get_value()!r}, want {value!r}")
        for button in (page._sync_all, *page._rows.values()):
          mici_one_line(button, button.text)
        snap_buttons(draw, snap, f"submodules mici {case}", (page._sync_all, *page._rows.values()))
        calls = []
        with mock.patch.object(rm.submodules, "start", calls.append):
          for row in page._rows.values():
            if row.enabled:
              tap = row._click_callback
              assert tap is not None
              tap()
        if calls != [p for p in page._rows if p in enabled]:
          raise AssertionError(f"taps synced {calls}")
      finally:
        gui_app.pop_widgets_to(layout, instant=True)
    attempt(f"settings/software submodules mici, {case}", run_submodules)


def steering_database_states() -> dict:
  """The FordLateralSupport record for each way a start can go (None: not read yet), as the Steering Database card
  shows them."""
  from opendbc.bluepilot_lateral.core.strategy import NO_ANSWER, STRATEGY_TABLE, UNKNOWN_DATA_FILE, UNKNOWN_STRATEGY
  from opendbc.bluepilot_lateral.host_types import LateralController as C, SupportLevel as L

  def row(level, limit=None):
    return next(r for r in STRATEGY_TABLE if r.level == level and r.modules and r.modules[0][1] != "*" and
                (limit is None or (r.lat_accel_limit is not None) == limit))

  def rec(r=None, **fields):
    strategy, data_file = r.modules[0] if r is not None else ("", "")
    base = {"vin": "VIN", "fingerprint": "FORD_F_150_MK14", "matchedBy": "fw", "fuzzy": False, "active": True,
            "controller": int(C.firmware), "firmwareSetting": True, "level": int(r.level if r is not None else L.fallback),
            "reason": "", "pathAngle": bool(r is not None and r.path_angle), "strategy": strategy, "dataFile": data_file,
            "calibration": r.calibrations[0] if r is not None and r.calibrations else "", "otaCounter": "",
            "fromLastAnswer": False, "degradedReason": "", "dashcamOnly": False, "passive": False}
    return {**base, **fields}

  classic = int(C.classic)
  return {
    "full": rec(row(L.full, limit=True)),
    "full, no limit": rec(row(L.full, limit=False)),
    "curvature": rec(row(L.curvature)),
    "next start": rec(row(L.full, limit=True), firmwareSetting=False, controller=classic),
    "not read": None,
    "no answer": rec(None, controller=classic, reason=NO_ANSWER),
    "not in database": rec(None, strategy="ZZ9Z-14D003-AA", dataFile="ZZ9Z-14D004-AA", calibration="ZZ9Z-14D005-AA",
                           otaCounter="0a1b", reason=UNKNOWN_STRATEGY, controller=classic),
    "other data file": rec(None, strategy=row(L.full).modules[0][0], dataFile="ZZ9Z-14D004-AA", reason=UNKNOWN_DATA_FILE,
                           controller=classic),
    "kept on bp lateral": rec(row(L.fallback), controller=classic),
    "not supported": rec(row(L.not_supported), passive=True, dashcamOnly=True),
    "bp lateral off": rec(row(L.full), active=False, controller=int(C.stock)),
    "degraded": rec(row(L.full, limit=True), degradedReason="Steering module inputs faulty"),
  }


def draw_steering_database(layout, draw, attempt) -> None:
  """The comma 3X's Steering Database card in each state, at the bottom of the BluePilot panel, scrolled to: it is
  drawn, it fits on the screen whole, and it is gone with "Database Tuning" off."""
  from openpilot.common.params import Params
  from openpilot.selfdrive.ui.layouts.main import MainState, PanelType

  params = Params()
  saved = {k: params.get(k) for k in ("FordPrefFirmwareLateral", "FordLateralSupport")}
  page = layout._layouts[MainState.SETTINGS]._panels[PanelType["BLUEPILOT"]].instance
  card = page._steering_db_card
  drawn = []
  real_render = card._render

  def counted(rect):
    drawn.append(True)
    return real_render(rect)
  card._render = counted

  def bottom():
    draw(layout, 2)  # lays the list out with the card's height
    page._scroller.scroll_to(card)  # clamped to the end of the list: the card is last
    draw(layout, 2)

  try:
    for state, record in steering_database_states().items():
      def run(record=record, state=state):
        params.put_bool("FordPrefFirmwareLateral", True, block=True)
        if record is None:
          params.remove("FordLateralSupport")
        else:
          params.put("FordLateralSupport", record, block=True)
        layout.open_settings(PanelType["BLUEPILOT"])
        page._update_toggles()
        drawn.clear()
        bottom()
        assert card.is_visible and drawn, "the card was not drawn with Database Tuning on"
        view = page._scroller._rect
        assert card.rect.y >= view.y and card.rect.y + card.rect.height <= view.y + view.height + 1, \
          f"the card {card.rect.y:.0f}..{card.rect.y + card.rect.height:.0f} is not whole on screen {view.y:.0f}..{view.y + view.height:.0f}"
      attempt(f"settings/steering database, {state}", run)

    def off():
      params.put_bool("FordPrefFirmwareLateral", False, block=True)
      layout.open_settings(PanelType["BLUEPILOT"])
      page._update_toggles()
      drawn.clear()
      bottom()
      assert not card.is_visible and not drawn, "the card is shown with Database Tuning off"
    attempt("settings/steering database, off", off)
  finally:
    card._render = real_render
    for k, v in saved.items():
      if v is None:
        params.remove(k)
      else:
        params.put(k, v, block=True)
    layout.open_settings(PanelType.DEVICE)



def draw_tici_settings(layout, draw, attempt, calls) -> None:
  from openpilot.common.params import Params
  from openpilot.selfdrive.ui.layouts.main import MainState, PanelType
  from openpilot.system.ui.lib.application import gui_app, MouseEvent, MousePos

  settings = layout._layouts[MainState.SETTINGS]

  def radar_overlay_size_persists():
    params = Params()
    size_key, enabled_key = "FordPrefRadarOverlaySize", "FordPrefShowRadarLeadOverlay"
    previous_size, previous_enabled = params.get(size_key), params.get(enabled_key)
    try:
      params.put(size_key, 1, block=True)
      params.put_bool(enabled_key, True, block=True)
      layout.open_settings(PanelType["BLUEPILOT"])
      page = settings._panels[PanelType["BLUEPILOT"]].instance
      selector = page._radar_overlay_size_btn.action_item
      draw(selector, 1)
      pos = MousePos(selector.rect.x + selector.button_width / 2, selector.rect.y + selector.rect.height / 2)
      now = time.monotonic()
      gui_app.mouse_events.extend([
        MouseEvent(pos, 0, True, False, True, now),
        MouseEvent(pos, 0, False, True, False, now),
      ])
      try:
        draw(selector, 1)
      finally:
        gui_app.mouse_events.clear()
      assert selector.selected_button == 0, "tapping Small did not select it"
      deadline = time.monotonic() + 1
      while params.get(size_key) != 0:
        assert time.monotonic() < deadline, "Small was not saved"
        time.sleep(0.01)
      layout.open_settings(PanelType.DEVICE)
      layout.open_settings(PanelType["BLUEPILOT"])
      assert selector.selected_button == 0, f"reopening showed size index {selector.selected_button}, expected Small (0)"
    finally:
      for key, previous in ((size_key, previous_size), (enabled_key, previous_enabled)):
        if previous is None:
          params.remove(key)
        else:
          params.put(key, previous, block=True)
      layout.open_settings(PanelType.DEVICE)

  attempt("settings/BLUEPILOT/Small radar overlay size survives reopening", radar_overlay_size_persists)

  for panel_type, info in list(settings._panels.items()):
    def run(panel_type=panel_type, info=info):
      layout.open_settings(panel_type)
      draw(layout, 3)
      inst = info.instance
      if panel_type == PanelType["BLUEPILOT"]:
        for row in (inst._driving_scene_btn, inst._scene_map_roads, inst._scene_lead_vehicle, inst._park_sensors, inst._theme_pack_btn):
          texture = row._icon_texture
          assert texture is not None and texture.id != 0, f"{row.title} did not load its icon"
        calls["settings icons loaded"] += 1
      scroller = getattr(inst, "_scroller", None)
      panel = getattr(scroller, "scroll_panel", None)

      def scroll_through():
        draw(layout, 2)
        if panel is not None:
          for y in range(0, 12000, 600):
            draw(layout, 1, lambda y=y: panel.set_offset(-y))

      # open each collapsible section in turn (BluePilot's sections are one-open-at-a-time) and draw it
      sections = [item for item in (getattr(scroller, "_items", None) or getattr(scroller, "items", None) or [])
                  if getattr(item, "_expanded", True) is False and hasattr(item, "_toggle")]
      for item in sections:
        if not item._expanded:
          item._toggle()
          calls["sections expanded"] += 1
        scroll_through()
      if not sections:
        scroll_through()
    attempt(f"settings/{getattr(panel_type, 'name', panel_type)}", run)


def draw_mici_settings(layout, draw, attempt) -> None:
  from openpilot.system.ui.lib.application import gui_app
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.settings import SettingsLayoutSP
  from openpilot.selfdrive.ui.bp.mici.layouts.settings.bluepilot import BluePilotLayoutMici
  real_push = gui_app.push_widget
  # Keep visited pages alive so a newly opened dialog cannot reuse a visited object ID.
  seen: dict[int, object] = {}

  def scroll_items(widget):
    scroller = getattr(widget, "_scroller", None)
    return list(getattr(scroller, "items", None) or getattr(scroller, "_items", None) or [])

  def press_and_collect(item) -> list:
    pushed: list = []
    gui_app.push_widget = pushed.append  # ty: ignore[invalid-assignment]  # collect the pages a press opens
    try:
      if hasattr(item, "plus_clicked"):
        item.plus_clicked()
      else:
        item._handle_mouse_release(rl.Vector2(0, 0))
    finally:
      gui_app.push_widget = real_push
    return pushed

  def visit(widget, path: str, press_all: bool, depth: int = 0) -> None:
    if id(widget) in seen:
      return
    seen[id(widget)] = widget
    path = f"{path}/{type(widget).__name__}"

    def run():
      real_push(widget)
      draw(widget, 3)
      panel = getattr(getattr(widget, "_scroller", None), "scroll_panel", None)
      if panel is not None:
        for x in range(0, 6000, 400):
          draw(widget, 1, lambda x=x: panel.set_offset(-x))
    attempt(f"settings{path}", run)
    items = scroll_items(widget)
    if type(widget).__name__ in ("VehicleMakeSelectMici", "VehicleModelSelectMici"):
      # the vehicle picker's lists: one button per car_list entry, all the same widget. Press the first only, or every
      # make and model (about 450) is a case, and the count moves whenever sunnypilot's car list does.
      items = items[:1]
    for item in items:
      # the settings root: follow the buttons that open a page; BluePilot's pages: press everything;
      # stock pages are drawn, not pressed
      if not press_all and (depth > 0 or type(item).__name__ not in ("SettingsBigButton", "BigButton", "BigButtonBP")):
        continue
      pages: list = []
      attempt(f"settings{path}/press {getattr(item, 'text', type(item).__name__)}",
              lambda item=item, pages=pages: pages.extend(press_and_collect(item)))
      for page in pages:
        visit(page, path, press_all or isinstance(page, BluePilotLayoutMici), depth + 1)
    gui_app.pop_widgets_to(layout, instant=True)

  visit(SettingsLayoutSP(), "", False)


def jetson_stats_states() -> dict:
  from openpilot.selfdrive.ui.bp.lib.jetson_stats import View
  host = {'temp_c': 61.4, 'memory_temp_c': 55.2, 'power_w': 11.25, 'power_limit_w': 25.0, 'gpu_load_pct': 87,
          'gpu_clock_mhz': 1020, 'fan_rpm': 3100, 'supply_mv': 19120, 'supply_ma': 588}
  server = {'device': 'Orin Nano Super', 'backend': 'trt', 'trt_version': '10.16'}
  return {
    "waiting": View(reason='waiting'),
    "link off": View(source='parked', reason='link_off'),
    "asleep": View(source='parked', reason='asleep'),
    "parked reading": View(source='parked', host=host, server=server, engine={'engine_state': 'ready'}, round_trip_ms=1.8),
    "busy with last reading": View(source='parked', reason='busy', host=host, age_s=12.0),
    "driving": View(source='drive', host=host, link={'server_gpu_ms': 9.1, 'server_queue_ms': 0.3,
                                                     'server_total_ms': 9.8, 'held': 2, 'over': 1, 'lost': 0}),
    "small model driving": View(source='drive', reason='not_driving'),
    "driving, no recent reading": View(source='drive', reason='stale'),
    "unknown reason": View(source='parked', reason='something new'),
  }


def draw_jetson_stats(layout, draw, attempt) -> None:
  """The Jetson stats in each state: on the comma 3X the Big Model panel with a JetLink host ready, on the comma four
  the JetLink page's card. The reader is given each View, so nothing here reads the device."""
  if FAMILY == "tici":
    from openpilot.selfdrive.ui.bp.lib import big_model_panel as bmp, driving_models as dm
    from openpilot.selfdrive.ui.layouts.main import MainState, PanelType
    page = layout._layouts[MainState.SETTINGS]._panels[PanelType["BIG_MODEL"]].instance
    status = jetlink_status('prepared')

    def show(view) -> None:
      inputs = bmp.Inputs(models=dm.view(None, status, 'super-speed'), status=status, speed='super-speed', stats=view,
                          host_name=view.server.get('device'))
      page._reader.update = lambda: bmp.view(inputs)
    widgets, rect = [page], rl.Rectangle(0, 0, 1560, 1030)
  else:
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.jetlink_mici import JetsonStatsCard
    card = JetsonStatsCard()

    def show(view) -> None:
      card._reader.get = lambda: view
    widgets, rect = [card], None

  for state, view in jetson_stats_states().items():
    def run(view=view):
      show(view)
      for widget in widgets:
        draw(widget, 3, rect=rect or rl.Rectangle(0, 0, widget.rect.width or 800, widget.rect.height or 200))
    attempt(f"settings/jetson stats, {state}", run)


def big_model_panel_states() -> dict:
  """The Big Model panel's inputs in each state it shows: a JetLink host in each phase, a chestnut in each state and
  fault, nothing in play."""
  from openpilot.selfdrive.ui.bp.lib import big_model_panel as bmp, driving_models as dm
  from openpilot.selfdrive.ui.bp.lib.egpu_badge import ChestnutFaults
  host = jetson_stats_states()
  small = "Down To Ride"
  reading = bmp.ChestnutReading(temp_c=71, memory_temp_c=64, power_w=142, power_limit_w=150, gpu_pct=64,
                                gpu_clock_mhz=1890, fan_rpm=1450, supply_mv=12100, supply_ma=9800)

  def jet(phase, stats, offroad=True, wake_asked=False, **fields):
    st = jetlink_status(phase, **fields)
    return bmp.Inputs(offroad=offroad, models=dm.view(small, st, 'super-speed'), status=st, speed='super-speed', stats=stats,
                      host_name='Orin Nano Super', wake_asked=wake_asked)

  def nut(state, faults=None, chestnut=reading, offroad=True):
    return bmp.Inputs(offroad=offroad, models=dm.view(small, None, None, state, "Big Chestnut Model"), chestnut_state=state,
                      chestnut=chestnut, faults=faults or ChestnutFaults())
  drops = {'stage': 'connect', 'frac': 0.0, 'msg': 'reconnecting', 'drops': 4}
  return {
    "jetlink preparing": jet('preparing', host["waiting"], active_model=None,
                             progress={'stage': 'compile', 'frac': 0.42, 'msg': 'about 2 min left'}),
    "jetlink connecting": jet('connecting', host["waiting"], progress={'stage': 'connect', 'frac': 0.0, 'msg': ''}),
    "jetlink ready": jet('prepared', host["parked reading"]),
    "jetlink asleep": jet('prepared', host["asleep"]),
    "jetlink waking": jet('prepared', host["asleep"], wake_asked=True),
    "jetlink waiting": jet('waiting', host["small model driving"], offroad=False),
    "jetlink driving": jet('active', host["driving"], offroad=False),
    "jetlink reconnecting": jet('reconnecting', host["small model driving"], offroad=False, progress=drops),
    "jetlink failed": jet('failed', host["waiting"], active_model=None,
                          progress={'stage': 'failed', 'frac': 0.0, 'msg': 'the engine build failed'}),
    "jetlink unavailable": jet('unavailable', host["link off"], reason="JetLink needs a newer API on the host"),
    "chestnut loading": nut('loading', chestnut=None, offroad=False),
    "chestnut driving": nut('active', offroad=False),
    "chestnut uncompiled": nut('uncompiled'),
    "chestnut overheated": nut('ready', faults=ChestnutFaults(overheated=True)),
    "chestnut not detected": nut('disconnected', faults=ChestnutFaults(not_detected=True), chestnut=None),
    "nothing": bmp.Inputs(models=dm.view(small)),
  }


def draw_big_model_shortcut(layout, draw, attempt) -> None:
  from openpilot.selfdrive.ui.layouts.main import MainState, PanelType
  from openpilot.system.ui.lib.application import MousePos

  def tap_shortcut():
    settings = layout._layouts[MainState.SETTINGS]
    big_model = PanelType["BIG_MODEL"]
    layout._set_mode_for_state()
    layout._sidebar._big_model_btn._handle_mouse_release(MousePos(0, 0))
    draw(layout, 1)

    assert layout._current_mode == MainState.SETTINGS and settings._current_panel == big_model, "shortcut did not open Big Model"
    nav = settings._sidebar_scroller
    row = settings._panels[big_model].button_rect
    assert nav.rect.y <= row.y and row.y + row.height <= nav.rect.y + nav.rect.height, "selected row is clipped"

    nav.scroll_panel.set_offset(0)
    draw(layout, 1)
    assert nav.scroll_panel.offset == 0, "the menu jumped back after scrolling away"

  attempt("settings/big model, shortcut reveals selected row", tap_shortcut)


def big_model_panel_view(inputs):
  """The panel's view of `inputs` with a minute's trend under each reading, as PanelReader keeps them."""
  from openpilot.selfdrive.ui.bp.lib import big_model_panel as bmp
  from openpilot.selfdrive.ui.bp.lib.big_model_panel_reader import TREND_LEN
  view = bmp.view(inputs)
  if view.stats is None:
    return view
  return bmp.with_trends(view, {r.label: tuple((r.num or 0.0) * (0.95 + 0.05 * math.sin(i / 5)) for i in range(TREND_LEN))
                                for r in view.stats.rings})


def draw_big_model_log(layout, draw, attempt) -> None:
  """The JetLink log view a failed Big Model panel opens (layouts/settings/big_model_log.py), with lines (a traceback and
  a long line that wraps) and with none. The reader is stubbed, so nothing here reads the device's swaglog."""
  import raylib_nb as rl
  from openpilot.selfdrive.ui.bp.layouts.settings import big_model_log as bml
  from openpilot.selfdrive.ui.bp.lib import jetlink_log

  traceback = ("12:00:05 ERROR jetlink: provisioning failed\nTraceback (most recent call last):\n"
               + '  File "provision.py", line 301, in run\n    self.provision()\n'
               + "RuntimeError: a long message that has to wrap across the card")
  sample = ["12:00:01 WARNING jetlink: starting a provisioning run: the link dropped", traceback]
  from unittest import mock
  rect = rl.Rectangle(0, 0, 2160, 1080)

  def shown(lines, note):
    def run():
      # the stub stays until the frame is drawn: the layout's reader thread calls it, not this function
      with mock.patch.object(jetlink_log, 'read_lines', lambda *a, **k: (lines, note)):
        widget = bml.BigModelLogLayout()
        widget._note, widget._entries = note, lines
        draw(widget, 3, rect=rect)
    return run

  attempt("settings/big model log, lines", shown(sample, ""))
  attempt("settings/big model log, no lines", shown([], jetlink_log.EMPTY))


def draw_big_model_panel(layout, draw, attempt) -> None:
  """The comma 3X's Big Model panel in each state, then its shortcut cards: the Onroad Badge's opens its choices and
  Off disables the Heat Bar's, Charge Phone's shows with the iOS link and asks first, an "i" explains its card, Wake (on
  the main card and the Jetson's card) asks the reader to wake the Jetson. The panel's reader is given each state, so
  nothing here reads the device."""
  import raylib_nb as rl
  from openpilot.common.params import Params
  from openpilot.selfdrive.ui.bp.lib import big_model_panel as bmp, egpu_badge, jetlink_settings
  from openpilot.selfdrive.ui.layouts.main import MainState, PanelType
  from openpilot.system.ui.lib.application import gui_app, MouseEvent, MousePos
  from openpilot.system.ui.widgets import DialogResult
  from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
  from openpilot.system.ui.widgets.option_dialog import MultiOptionDialog

  page = layout._layouts[MainState.SETTINGS]._panels[PanelType["BIG_MODEL"]].instance
  rect = rl.Rectangle(0, 0, 1560, 1030)
  for state, inputs in big_model_panel_states().items():
    def run(inputs=inputs):
      page._reader.update = lambda: big_model_panel_view(inputs)
      draw(page, 3, rect=rect)
    attempt(f"settings/big model, {state}", run)

  def names() -> set:
    return {n for n, _, _ in page._targets}

  def tap(name: str) -> None:
    targets = {n: r for n, r, _ in page._targets}
    assert name in targets, f"{name} is not drawn: {sorted(targets)}"
    r = targets[name]
    pos, now = MousePos(r.x + r.width / 2, r.y + r.height / 2), time.monotonic()
    gui_app.mouse_events.extend([MouseEvent(pos, 0, True, False, True, now), MouseEvent(pos, 0, False, True, False, now)])
    try:
      draw(page, 1, rect=rect)
    finally:
      gui_app.mouse_events.clear()

  def wait_for(key: str, value) -> None:
    deadline = time.monotonic() + 1
    while params.get(key) != value:
      assert time.monotonic() < deadline, f"{key} was not saved as {value}"
      time.sleep(0.01)

  def show(state: str) -> None:
    page._reader.update = lambda: big_model_panel_view(states[state])
    page.show_event()
    draw(page, 2, rect=rect)

  params = Params()
  states = big_model_panel_states()

  def taps():
    saved = {k: params.get(k) for k in (egpu_badge.MODE_PARAM, jetlink_settings.LINK_PARAM)}
    reader_wake = page._reader.wake
    woken = []
    try:
      # Wake, on a sleeping Jetson, from the main card and from the Jetson's card: the reader is asked, nothing else is
      # (the reader's own wake touches the device)
      page._reader.wake = lambda: woken.append(True)
      show("jetlink asleep")
      tap(bmp.WAKE)
      tap("jetson")
      assert len(woken) == 2, f"Wake asked the reader {len(woken)} times, not twice"

      # the heat bar is a chestnut's setting, and the badge's choices open in a dialog: Off disables the heat bar
      params.put(egpu_badge.MODE_PARAM, int(egpu_badge.BadgeMode.always), block=True)
      show("chestnut driving")
      assert "bar" in names(), "the heat bar is not drawn with a chestnut"
      tap("badge")
      dialog = gui_app.get_active_widget()
      assert isinstance(dialog, MultiOptionDialog), f"the badge's card opened {type(dialog).__name__}"
      dialog.selection = "Off"
      dialog._set_result(DialogResult.CONFIRM)
      wait_for(egpu_badge.MODE_PARAM, int(egpu_badge.BadgeMode.off))
      draw(page, 1, rect=rect)
      tap("bar")
      assert isinstance(gui_app.get_active_widget(), ConfirmDialog), "the heat bar's card does not explain why it is off"
      gui_app.pop_widgets_to(layout, instant=True)

      # Charge Phone: only with the iOS link, and it asks first
      params.put(jetlink_settings.LINK_PARAM, 2, block=True)
      show("jetlink ready")
      assert "charge" in names(), "no Charge Phone card with the iOS link"
      tap("charge")
      assert isinstance(gui_app.get_active_widget(), ConfirmDialog), "Charge Phone did not ask first"
      gui_app.pop_widgets_to(layout, instant=True)
      params.put(jetlink_settings.LINK_PARAM, 1, block=True)
      show("jetlink ready")
      assert "charge" not in names(), "Charge Phone shows with the USB link"

      # the link opens its choices; an "i" explains its card
      tap("link")
      assert isinstance(gui_app.get_active_widget(), MultiOptionDialog), "the link's card did not open its choices"
      gui_app.pop_widgets_to(layout, instant=True)
      tap("help:link")
      assert isinstance(gui_app.get_active_widget(), ConfirmDialog), "the link's i mark did not explain it"
    finally:
      page._reader.wake = reader_wake
      gui_app.pop_widgets_to(layout, instant=True)
      for k, v in saved.items():
        if v is None:
          params.remove(k)
        else:
          params.put(k, v, block=True)
  attempt("settings/big model, taps", taps)


if __name__ == "__main__":
  main()
