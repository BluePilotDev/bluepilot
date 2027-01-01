"""BP view's onroad data: one JSON message per model frame, sent to the phone beside the road camera's video.

The phone draws the road, the lead and the instruments itself from these. Lane lines, road edges and the path are sent as
modelV2 gives them (camera-relative, z down); the phone lowers lines to the road by the calibration height. Nothing here
carries a location, GPS, VIN or device identifier.
"""
import math
import os
import time

from bluepilot.ui.radar_tracks import MAX_AGE_NS, diagnostic_scan, extra_tracks
from bluepilot.system.bluetooth import egpu_share
from bluepilot.system.bluetooth.camera import queue_path

# Read only. Each is subscribed once its publisher has made the queue: the Companion service runs as root, and a root
# subscriber that made the queue first would leave the comma-user publisher unable to publish.
SERVICES = ("modelV2", "carState", "selfdriveState", "radarState", "radarTracks", "controlsState", "extrinsicsCalibration",
            "narrowRoadCameraState", "deviceState", "driverStateV2", "driverMonitoringState", "longitudinalPlan",
            "carOutput", "controllerStateBP", "carStateBP", "longitudinalPlanSP", "liveMapDataSP", "carControl",
            "selfdriveStateSP", "onroadEvents", "pandaStates", "navInstruction", "chestnutState", "laneNudgeBP")
POLL_SECONDS = .05
FALLBACK_HEIGHT_M = 1.22
SETTINGS_SECONDS = 5.
E2E_ALERT_SECONDS = 3.  # the comma shows a green-light or lead-departing alert this long (circular_alerts.py)

# The comma's own onroad settings, so the phone shows what the comma's screen shows. Param, then the names of its values.
SPEED_LIMIT_MODES = ("off", "information", "warning", "assist")  # sunnypilot speed_limit/common.py Mode
DEV_UI = ("off", "bottom", "right", "both")  # developer_ui DeveloperUiState
PERSONALITIES = ("relaxed", "standard", "aggressive", "yolo", "texas")  # BluePilot adds YOLO and Texas (personality_bp.py)
DEFAULT_SETTINGS = {"speedLimitMode": "information", "standstillTimer": False, "parkSensors": False, "devUi": "off",
                    "longitudinal": False, "batteryTemp": False, "navigation": False, "wheelHand": False,
                    "moveOver": False, "laneShift": True}
# Move Over for Trucks (bluepilot/selfdrive/controls/radar/lane_nudge.py): laneNudgeBP's state and gate, by number
LANE_SHIFT_STATES = ("idle", "nudge", "hold", "blocked")
LANE_SHIFT_GATES = ("ok", "speed", "lat", "laneChange", "blinker", "driver", "lines", "curve", "noModel", "radar")
NO_GAP_M = 99.  # laneNudgeBP's gap when no vehicle is near on that side
RADAR_TO_CAMERA = 1.52  # m, selfdrive/controls/radard.py
STOP_SPEED = 1.  # m/s, a planned speed that counts as stopping (the comma four's mici/onroad/model_renderer.py StopPoint)
MODEL_LEAD_PROB = .5
NAV_STALE_SECONDS = 3.  # the comma four's navigation panel: navInstruction alive
EGPU_SECONDS = 1.  # the external GPU badge is decided once a second, as the comma's own (egpu_badge.SLOW_PERIOD_S)
# The comma's onroad view shows the wide road camera below WIDE_CAM_MAX_SPEED and the road camera again above
# ROAD_CAM_MIN_SPEED (selfdrive/ui/onroad and mici/onroad augmented_road_view.py).
WIDE_CAM_MAX_SPEED = 5.  # m/s (11 mph)
ROAD_CAM_MIN_SPEED = 10.  # m/s (22 mph)


def _num(value, places=3):
  value = float(value)
  return round(value, places) if math.isfinite(value) else 0.


def _nums(values):
  return [_num(v) for v in values]


def _xyz(line):
  return {"x": _nums(line.x), "y": _nums(line.y), "z": _nums(line.z)}


# How much closer the comma's own onroad view frames the wide road camera than the road camera, for the phone to frame
# it the same way: the 3X draws the wide camera at 2x and the road camera at about 1.12x, covering its 2160 x 1080 screen
# (selfdrive/ui/onroad/augmented_road_view.py), and the comma four at 1.05x and 0.8x, its road zoom below 10 m/s, where
# the wide camera shows (selfdrive/ui/mici/onroad/augmented_road_view.py)
WIDE_ZOOM = {"mici": round(1.05 / 0.8, 4)}
WIDE_ZOOM_3X = round(1928 / 1080, 4)


def road_camera(device_type, sensor, wide=False):
  """The road camera's focal length, or the wide road camera's, as fractions of its frame's width and height."""
  from openpilot.common.transformations.camera import DEVICE_CAMERAS

  config = DEVICE_CAMERAS.get((device_type, sensor)) or DEVICE_CAMERAS[("tici", "ox03c10")]
  road = config.wide_road if wide else config.narrow_road
  return {"fx": _num(road.focal_length / road.width, 5), "fy": _num(road.focal_length / road.height, 5)}


def wide_road(wide, speed, longitudinal):
  """Whether the comma's onroad view shows the wide road camera, given whether it does now (_switch_stream_if_needed
  in selfdrive/ui/onroad and mici/onroad augmented_road_view.py): only with openpilot's longitudinal, wide below
  WIDE_CAM_MAX_SPEED, the road camera above ROAD_CAM_MIN_SPEED, and between the two whichever it is."""
  if not longitudinal:
    return False
  if speed < WIDE_CAM_MAX_SPEED:
    return True
  if speed > ROAD_CAM_MIN_SPEED:
    return False
  return wide


def _status(selfdrive):
  if not selfdrive.enabled:
    return "disengaged"
  if str(selfdrive.state) == "overriding":
    return "override"
  alert_status = str(selfdrive.alertStatus)
  return {"userPrompt": "warning", "critical": "critical"}.get(alert_status, "engaged")


def _alert(selfdrive):
  size = str(selfdrive.alertSize)
  if size == "none" or not (selfdrive.alertText1 or selfdrive.alertText2):
    return None
  status = {"userPrompt": "prompt", "critical": "critical"}.get(str(selfdrive.alertStatus), "normal")
  # Added for the comma four's alert and wheel looks: the event ("preLaneChangeLeft" of "preLaneChangeLeft/warning"), and
  # whether the alert asks the driver to steer, which turns the comma four's wheel orange.
  return {"title": selfdrive.alertText1, "detail": selfdrive.alertText2, "status": status, "size": size,
          "event": str(selfdrive.alertType).split("/")[0][:48] or None,
          "steerRequired": str(selfdrive.alertHudVisual) == "steerRequired"}


def _ui_status(selfdrive, selfdrive_sp, events):
  """The comma's own status, which colors its border, as sunnypilot's UIStateSP.update_status decides it: MADS can steer
  with openpilot's longitudinal off (lat_only), and the reverse (long_only). Without selfdriveStateSP, as upstream."""
  state = str(selfdrive.state)
  mads = selfdrive_sp.mads if selfdrive_sp is not None else None
  available = mads is not None and mads.available
  mads_state = str(mads.state) if mads is not None else "disabled"
  if state == "preEnabled":
    return "override"
  if state == "overriding" and (not available or any(event.overrideLongitudinal for event in events or [])):
    return "override"
  if mads_state in ("paused", "overriding"):
    return "override"
  if not available:
    return "engaged" if selfdrive.enabled else "disengaged"
  if mads.enabled and selfdrive.enabled:
    return "engaged"
  if mads.enabled:
    return "lat_only"
  return "long_only" if selfdrive.enabled else "disengaged"


def _mads(selfdrive_sp):
  """sunnypilot's MADS as the comma reports it, or None where the car or the user has it off."""
  if selfdrive_sp is None or not selfdrive_sp.mads.available:
    return None
  mads = selfdrive_sp.mads
  return {"enabled": bool(mads.enabled), "active": bool(mads.active), "state": str(mads.state)}


def _lateral_mode(controller):
  if controller is None:
    return None
  mode = str(controller.activeLateralMode)
  lateral = controller.lateral
  path_angle = bool(lateral.pathAngleEnabled) or abs(lateral.pathAngle) > 1e-6
  return {"openpilot": "openpilot", "angle": "angle",
          "curvature": "curvature+angle" if path_angle else "curvature"}.get(mode)


def _driver(state, monitoring):
  if state is None or monitoring is None:
    return None
  side = state.rightDriverData if monitoring.isRHD else state.leftDriverData
  policy = monitoring.visionPolicyState
  orientation = list(side.faceOrientation) or [0., 0., 0.]
  # The 3X projects the raw head orientation. The C4 cone uses the monitoring pose with the UI yaw convention.
  pose = policy.pose
  return {"faceDetected": bool(side.faceProb > .5), "distracted": bool(policy.isDistracted),
          "awareness": _num(min(max(policy.awarenessPercent / 100, 0.), 1.)),
          "yawDeg": _num(math.degrees(orientation[1] if len(orientation) > 1 else 0.)),
          "pitchDeg": _num(math.degrees(orientation[0])),
          "rollDeg": _num(math.degrees(orientation[2] if len(orientation) > 2 else 0.), 1),
          "visionActive": monitoring.activePolicy == "vision",
          "poseYawDeg": _num(math.degrees(pose.yaw) * (1 if monitoring.isRHD else -1), 1),
          "posePitchDeg": _num(math.degrees(pose.pitch), 1)}


def _hybrid(car_bp):
  if car_bp is None:
    return None
  drive, battery = car_bp.hybridDrive, car_bp.hybridBattery
  if not (drive.dataAvailable or battery.dataAvailable):
    return None
  threshold = drive.throttleThresholdPercent
  return {"socPct": _num(battery.socActual), "demandPct": _num(drive.throttleDemandPercent),
          "evThresholdPct": _num(threshold) if threshold else None, "mode": drive.powerFlowMode}


def _leads(radar):
  one, two = radar.leadOne, radar.leadTwo
  leads = [one] if one.present else []
  if two.present and (not one.present or abs(two.dRel - one.dRel) > 3):
    leads.append(two)
  return [{"distanceM": _num(lead.dRel), "offsetM": _num(-lead.yRel), "relSpeedMps": _num(lead.vRel),
           "radar": bool(lead.radar)} for lead in leads]


def _lane_shift(nudge):
  """Move Over for Trucks' move in the lane while it runs (laneNudgeBP, enabled: Move Over for Trucks and Blendful on);
  None when it doesn't. Offsets are left-positive meters; side is where the vehicle is, the car moves the other way."""
  if nudge is None or not nudge.enabled:
    return None

  def name(names, value):
    return names[value] if 0 <= value < len(names) else str(value)

  def gap(value):
    return _num(value, 2) if value < NO_GAP_M else None

  return {"offsetM": _num(nudge.offset), "targetM": _num(nudge.target),
          "side": {1: "left", 2: "right"}.get(int(nudge.threatSide)),
          "state": name(LANE_SHIFT_STATES, int(nudge.state)), "gate": name(LANE_SHIFT_GATES, int(nudge.gate)),
          "largeLeft": bool(nudge.largeLeft), "largeRight": bool(nudge.largeRight),
          "gapLeftM": gap(nudge.gapLeft), "gapRightM": gap(nudge.gapRight), "roomM": _num(nudge.room, 2)}


def openpilot_longitudinal(params):
  """Whether openpilot controls the speed, as the comma's ui_state decides it: the alpha switch where the car offers
  one, else the car's own parameters."""
  from opendbc.car.structs import car

  raw = params.get("CarParamsPersistent")
  if raw is None:
    return False
  with car.CarParams.from_bytes(raw) as cp:
    if cp.alphaLongitudinalAvailable:
      return bool(params.get_bool("AlphaLongitudinalEnabled"))
    return bool(cp.openpilotLongitudinalControl)


def read_settings(params):
  """The comma's onroad display settings, from its params; each falls back to its default when it can't be read."""
  settings = dict(DEFAULT_SETTINGS)
  readers = {
    "metric": lambda: bool(params.get_bool("IsMetric")),
    "speedLimitMode": lambda: SPEED_LIMIT_MODES[int(params.get("SpeedLimitMode", return_default=True))],
    "standstillTimer": lambda: bool(params.get_bool("StandstillTimer")),
    "parkSensors": lambda: bool(params.get_bool("BPParkSensors")),
    "devUi": lambda: DEV_UI[int(params.get("DevUIInfo", return_default=True) or 0)],
    "longitudinal": lambda: openpilot_longitudinal(params),
    "batteryTemp": lambda: bool(params.get_bool("BPShowBatteryTemp")),
    # whether the comma has somewhere to go, never where
    "navigation": lambda: bool(params.get_bool("NavigationEnabled")) and params.get("NavDestination") is not None,
    "wheelHand": lambda: bool(params.get_bool("BPShowWheelHand")),  # the hand on the wheel while the driver steers
    "moveOver": lambda: bool(params.get_bool("BPLaneNudge")),  # Move Over for Trucks
    "laneShift": lambda: bool(params.get("BPShowLaneShift", return_default=True)),  # its move shown on the screen
  }
  for key, read in readers.items():
    try:
      settings[key] = read()
    except Exception:
      pass
  return settings


def _speed_limit(plan_sp, map_data):
  """The comma's speed limit sign (sunnypilot onroad/speed_limit.py): the last limit it heard, grayed while not current,
  the offset and the target with it, and the "ahead" card for a map limit coming up."""
  if plan_sp is None:
    return None
  resolver, assist = plan_sp.speedLimit.resolver, plan_sp.speedLimit.assist
  has_limit = resolver.speedLimitValid or resolver.speedLimitLastValid
  source = str(resolver.source)
  ahead = None
  if (map_data is not None and source == "map" and map_data.speedLimitAheadValid and map_data.speedLimitAhead > 0
      and abs(map_data.speedLimitAhead - resolver.speedLimit) > .05):
    ahead = {"valueMps": _num(map_data.speedLimitAhead), "distanceM": _num(map_data.speedLimitAheadDistance, 1)}
  return {
    "valueMps": _num(resolver.speedLimitLast) if has_limit else None,
    "valid": bool(resolver.speedLimitValid),
    "offsetMps": _num(resolver.speedLimitOffset),
    "finalMps": _num(resolver.speedLimitFinalLast) if has_limit else None,
    "source": source if source in ("car", "map") else "none",
    "assist": str(assist.state),
    "ahead": ahead,
  }


def _smart_cruise(plan_sp, car_control):
  """The comma's SCC-V and SCC-M badges (sunnypilot onroad/smart_cruise_control.py): each while enabled, pulsing while
  active, in the override color while the driver presses the accelerator."""
  if plan_sp is None:
    return None
  scc = plan_sp.smartCruiseControl

  def badge(part):
    return {"active": bool(part.active), "state": str(part.state)} if part.enabled else None

  return {"vision": badge(scc.vision), "map": badge(scc.map),
          "override": bool(car_control.cruiseControl.override) if car_control is not None else False,
          "planSource": str(plan_sp.longitudinalPlanSource)}


def _park_aid(car_bp):
  """Ford's park sensor zones as the comma's overlay reads them (bp/onroad/park_sensors_bp.py zones_from_park_aid): four
  steps across each bumper, left to right from the driver's seat, 15 clear, lower closer, 0 off."""
  if car_bp is None or not car_bp.parkAid.dataAvailable:
    return None
  aid = car_bp.parkAid
  front, rear = [int(zone) for zone in aid.frontZones], [int(zone) for zone in aid.rearZones]
  if len(front) != 4 or len(rear) != 4:
    return None
  return {"front": front, "rear": rear, "frontOn": aid.frontStatus == 1, "rearOn": aid.rearStatus == 1}


def _dev(car, controls, car_control):
  """The comma's developer readouts (sunnypilot onroad/developer_ui) that the frame doesn't already carry; the lead's
  distance, closing speed and speed come from leads and the car's speed. Lateral acceleration is without road roll."""
  lateral = controls.lateralControlState.which() if controls is not None else None
  desired_deg = None
  if lateral == "angleState":
    desired_deg = controls.lateralControlState.angleState.steeringAngleDesiredDeg
  elif lateral == "pidState":
    desired_deg = controls.lateralControlState.pidState.steeringAngleDesiredDeg
  return {
    "latActive": bool(car_control.latActive) if car_control is not None else None,
    "steeringPressed": bool(car.steeringPressed),
    "lateralControl": lateral.removesuffix("State") if lateral else None,
    "steerDesiredDeg": _num(desired_deg, 1) if desired_deg is not None else None,
    "desiredLatAccelMps2": _num(controls.desiredCurvature * car.vEgo ** 2, 2) if controls is not None else None,
    "steeringTorqueEps": _num(car.steeringTorqueEps, 2),
  }


def planned_stop(model):
  """Where the model plans to stop, in meters ahead of the camera: the first point of its plan slower than STOP_SPEED,
  or None. The comma four's StopPoint._get_planned_stop."""
  vx, px = list(model.velocity.x), list(model.position.x)
  if not vx or len(vx) != len(px):
    return None
  for i, v in enumerate(vx):
    if v < STOP_SPEED:
      if i == 0:
        return 0.
      v0, v1 = vx[i - 1], v
      return px[i - 1] + (px[i] - px[i - 1]) * (v0 - STOP_SPEED) / (v0 - v1) if v0 != v1 else px[i]
  return None


def _model_leads(model):
  """The model's own two leads, which the comma four draws in place of the radar's on an end-to-end plan; distances
  from the radar like the radar's leads."""
  leads = []
  for lead in list(model.leadsV3)[:2]:
    if lead.prob > MODEL_LEAD_PROB and len(lead.x) and len(lead.y):
      leads.append({"distanceM": _num(lead.x[0] - RADAR_TO_CAMERA), "offsetM": _num(lead.y[0])})
  return leads


def _longitudinal(msgs, settings, plan, car_control):
  """The comma four's following-distance column and stop bar, and the dashboard's acceleration target: only with
  openpilot controlling the speed."""
  if not (settings or {}).get("longitudinal"):
    return None
  model, events = msgs["modelV2"], msgs.get("onroadEvents") or []
  e2e = plan is not None and str(plan.longitudinalPlanSource) == "e2e"
  long_active = car_control is not None and bool(car_control.longActive)
  stop = planned_stop(model)
  return {
    "hasLead": bool(plan.hasLead) if plan is not None else False,
    "gasOverride": any(str(event.name) == "gasPressedOverride" for event in events),
    "accelTargetMps2": _num(car_control.actuators.accel, 2) if long_active else None,
    "stopM": _num(stop + RADAR_TO_CAMERA, 1) if stop is not None else None,
    "modelLeads": _model_leads(model) if e2e else None,
  }


def _battery_thermal(car_bp):
  """The HV pack's temperature and its coolant's (BPShowBatteryTemp), where the car reports them."""
  if car_bp is None or not car_bp.hybridBattery.thermalDataAvailable:
    return None
  battery = car_bp.hybridBattery
  return {"packC": _num(battery.packTempC, 1), "coolantC": _num(battery.coolantTempC, 1)}


def _navigation(instruction):
  """The comma's own route (upstream navigation), as its comma four panel shows it: the next maneuver and what is
  left. Display only; no position, and the destination stays on the comma."""
  if instruction is None:
    return None
  return {"modifier": str(instruction.maneuverModifier)[:24], "type": str(instruction.maneuverType)[:24],
          "distanceM": _num(max(instruction.maneuverDistance, 0.), 0),
          "secondsLeft": _num(max(instruction.timeRemaining, 0.), 0),
          "metersLeft": _num(max(instruction.distanceRemaining, 0.), 0)}


def build_frame(msgs, settings=None, held=None):
  """The phone's frame from the latest message of each service (a dict of service name to that service's struct).
  None until the model, the car and openpilot's state have all been heard. settings: the comma's display settings
  (read_settings); held: what the comma's UI keeps over time (Held)."""
  model, car, selfdrive = msgs.get("modelV2"), msgs.get("carState"), msgs.get("selfdriveState")
  if model is None or car is None or selfdrive is None:
    return None
  radar, controls = msgs.get("radarState"), msgs.get("controlsState")
  plan, plan_sp, car_bp = msgs.get("longitudinalPlan"), msgs.get("longitudinalPlanSP"), msgs.get("carStateBP")
  output, map_data = msgs.get("carOutput"), msgs.get("liveMapDataSP")

  meta = model.meta
  brake = list(meta.disengagePredictions.brakeDisengageProbs)
  steer = list(meta.disengagePredictions.steerOverrideProbs)
  lane_change = None
  if str(meta.laneChangeState) != "off" and str(meta.laneChangeDirection) in ("left", "right"):
    lane_change = str(meta.laneChangeDirection)

  # This openpilot has no experimental mode switch; the planner following the model (e2e) is the closest thing.
  experimental = plan is not None and str(plan.longitudinalPlanSource) == "e2e"
  personality = str(selfdrive.personality)
  cruise = car.vCruiseCluster
  speed_limit = None
  if plan_sp is not None and plan_sp.speedLimit.resolver.speedLimitValid:
    speed_limit = _num(plan_sp.speedLimit.resolver.speedLimit)
  brake_lights = bool(car.brakePressed)
  if car_bp is not None and car_bp.brakeLightStatus.dataAvailable:
    brake_lights = bool(car_bp.brakeLightStatus.brakeLightsOn)
  torque = -float(output.actuatorsOutput.torque) if output is not None else 0.
  curvature = controls.curvature if controls is not None else 0.
  road_name = map_data.roadName if map_data is not None and map_data.roadName else None
  ui_status = _ui_status(selfdrive, msgs.get("selfdriveStateSP"), msgs.get("onroadEvents"))

  tracks = []
  if held is not None and held.scan_current():
    tracks = extra_tracks(msgs.get("radarTracks"), radar, hide_close_second=True)

  return {
    **({"radarTracks": tracks} if tracks else {}),
    "frameId": int(model.frameId),
    "path": _xyz(model.position),
    "pathAccel": _nums(model.acceleration.x),
    "lanes": [{"line": _xyz(line), "prob": _num(prob)} for line, prob in zip(model.laneLines, model.laneLineProbs, strict=False)],
    "edges": [{"line": _xyz(line), "std": _num(std)} for line, std in zip(model.roadEdges, model.roadEdgeStds, strict=False)],
    "leads": _leads(radar) if radar is not None else [],
    "car": {
      "speedMps": _num(car.vEgoCluster if car.vEgoCluster > 0 else car.vEgo), "steeringDeg": _num(car.steeringAngleDeg),
      "steeringTorque": _num(min(max(torque, -1.), 1.)), "accelMps2": _num(car.aEgo),
      "latAccelMps2": _num(curvature * car.vEgo ** 2), "leftBlinker": bool(car.leftBlinker),
      "rightBlinker": bool(car.rightBlinker), "leftBlindspot": bool(car.leftBlindspot),
      "rightBlindspot": bool(car.rightBlindspot), "brakeLights": brake_lights,
    },
    "assist": {
      "status": _status(selfdrive), "experimental": bool(experimental),
      "setSpeedKph": _num(cruise) if 0 < cruise < 255 else None,
      # all five: YOLO and Texas were sent as Standard
      "personality": personality if personality in PERSONALITIES else "standard",
      "lateralMode": _lateral_mode(msgs.get("controllerStateBP")),
      "confidence": _num((1 - max(brake, default=0.)) * (1 - max(steer, default=0.))),
      # Added for MADS; status above stays as older apps read it.
      "uiStatus": ui_status,
      "mads": _mads(msgs.get("selfdriveStateSP")),
      "lateralOnly": ui_status == "lat_only",
    },
    "driver": _driver(msgs.get("driverStateV2"), msgs.get("driverMonitoringState")),
    "hybrid": _hybrid(car_bp),
    "speedLimitMps": speed_limit,
    "alert": _alert(selfdrive),
    "laneChange": lane_change,
    "roadName": road_name,
    # Added for BP view's parity with the comma's screen; older apps ignore them.
    "laneChangeState": str(meta.laneChangeState) if str(meta.laneChangeState) != "off" else None,
    "speedLimit": _speed_limit(plan_sp, map_data),
    "smartCruise": _smart_cruise(plan_sp, msgs.get("carControl")),
    "e2eAlert": held.e2e_alert if held is not None and str(selfdrive.alertSize) == "none" else None,
    "standstill": {"seconds": _num(held.standstill_seconds if held is not None else 0., 1)} if car.standstill else None,
    "reverse": str(car.gearShifter) == "reverse",
    "parkAid": _park_aid(car_bp),
    "laneShift": _lane_shift(msgs.get("laneNudgeBP")),
    "dev": _dev(car, controls, msgs.get("carControl")),
    "settings": dict(settings) if settings is not None else dict(DEFAULT_SETTINGS),
    # Added for the comma four's looks in BP view; older apps ignore them.
    "longitudinal": _longitudinal(msgs, settings, plan, msgs.get("carControl")),
    "batteryThermal": _battery_thermal(car_bp),
    "navigation": _navigation(held.navigation if held is not None else None),
    "egpu": held.egpu if held is not None else None,
    # the style the comma draws it in (BPEgpuBadgeStyle), and the eGPU icon's view in the icon style
    "egpuStyle": held.egpu_style if held is not None else "badge",
    "egpuIcon": held.egpu_icon if held is not None else None,
  }


class Trip:
  """Distance and time since the stream started, and the distance driven engaged."""

  def __init__(self):
    self.distance = 0.
    self.engaged = 0.
    self.seconds = 0.
    self._last = None

  def update(self, mono_ns, speed, engaged):
    if self._last is not None:
      dt = (mono_ns - self._last) / 1e9
      if 0 < dt < 1:
        self.distance += speed * dt
        self.seconds += dt
        if engaged:
          self.engaged += speed * dt
    self._last = mono_ns

  def as_dict(self):
    return {"metres": _num(self.distance), "engagedMetres": _num(self.engaged), "seconds": _num(self.seconds)}


class Held:
  """What the comma's onroad UI keeps over time rather than reads from one message (sunnypilot onroad/circular_alerts.py):
  how long the car has stood still, and a green-light or lead-departing alert, up for E2E_ALERT_SECONDS after the planner
  raises it, so one missed message doesn't lose it."""

  def __init__(self):
    self._scan_ns = self._model_ns = None
    self.standstill_seconds = 0.
    self._stopped_at = None
    self._alert = None
    self._alert_until = 0
    self._now = 0
    self.navigation = None  # the latest navInstruction while it keeps coming
    self.egpu = None  # the external GPU badge (egpu_badge_bp), or None
    self.egpu_style = "badge"  # how the comma draws it: "badge", or "icon" (egpu_watts_icon)
    self.egpu_icon = None  # the eGPU icon's view in the icon style (egpu_share.read_icon), or None

  def remember(self, latest, event):
    """Compare the scan and model in the same clock, including across replay segment boundaries."""
    name = event.which()
    if name == "radarTracks":
      self._scan_ns = event.logMonoTime if event.valid else None
    elif name == "modelV2":
      self._model_ns = event.logMonoTime if event.valid else None
    latest[name] = getattr(event, name)

  def scan_current(self):
    return self._scan_ns is not None and self._model_ns is not None and abs(self._model_ns - self._scan_ns) <= MAX_AGE_NS

  def car(self, mono_ns, standstill):
    self._now = max(self._now, mono_ns)
    if not standstill:
      self._stopped_at, self.standstill_seconds = None, 0.
    elif self._stopped_at is None:
      self._stopped_at = mono_ns
    else:
      self.standstill_seconds = (mono_ns - self._stopped_at) / 1e9

  def plan(self, mono_ns, green_light, lead_depart):
    self._now = max(self._now, mono_ns)
    if green_light or lead_depart:
      self._alert = "greenLight" if green_light else "leadDepart"
      self._alert_until = mono_ns + int(E2E_ALERT_SECONDS * 1e9)

  @property
  def e2e_alert(self):
    return self._alert if self._now < self._alert_until else None


def message(msgs, trip, rtp=None, settings=None, held=None, video=None, *, radar_debug=False):
  """The whole message for one model frame, or None. video: the camera of the video frame at rtp, "road" or "wide",
  where the video can be either; the message then carries the wide camera's focal length and its calibration too."""
  frame = build_frame(msgs, settings, held)
  if frame is None:
    return None
  if radar_debug and held is not None and held.scan_current():
    scan = diagnostic_scan(msgs.get("radarTracks"))
    if scan is not None:
      frame["radarScan"] = scan
  calibration = msgs.get("extrinsicsCalibration")
  rpy = _nums(calibration.rpyCalib) if calibration is not None and len(calibration.rpyCalib) == 3 else [0., 0., 0.]
  height = calibration.height[0] if calibration is not None and len(calibration.height) else FALLBACK_HEIGHT_M
  device = msgs.get("deviceState")
  sensor = msgs.get("narrowRoadCameraState")
  device_type = str(device.deviceType) if device is not None else "tici"
  sensor_name = str(sensor.sensor) if sensor is not None else "ox03c10"
  result = {"v": 1, "rtp": rtp, "camera": road_camera(device_type, sensor_name),
            "calibration": {"rpy": rpy, "heightM": _num(height)}, "trip": trip.as_dict(), "frame": frame}
  if video is not None:
    # Added for the wide road camera; older apps never ask for it. "camera" and "rpy" stay the road camera's. The wide
    # camera's rotation from it is the comma's view_from_wide_calib: view · wide_from_device · device_from_calib.
    wide = calibration.wideFromDeviceEuler if calibration is not None else []
    result["video"] = video
    result["wideCamera"] = {**road_camera(device_type, sensor_name, wide=True), "zoom": WIDE_ZOOM.get(device_type, WIDE_ZOOM_3X)}
    result["calibration"]["wideFromDevice"] = _nums(wide) if len(wide) == 3 else [0., 0., 0.]
  return result


def link_state(ping_ns, now_ns):
  if not ping_ns:
    return "offline"
  return "online" if 0 <= now_ns - ping_ns < 80_000_000_000 else "error"


def sunnylink_state(params, now_ns):
  if params is None:
    return None
  try:
    if not params.get_bool("SunnylinkEnabled"):
      return "disabled"
    ping_ns = int(params.get("LastSunnylinkPingTime") or 0)
    if not ping_ns and not params.get("SunnylinkDongleId"):
      return "registering"
    return link_state(ping_ns, now_ns)
  except (OSError, TypeError, ValueError, KeyError, RuntimeError):
    return None


def sidebar_sample(device, pandas, params, now_ns):
  """A small display-only sample. Never include a network name or a device identifier."""
  cpu = list(device.cpuUsagePercent)
  gpu = list(device.gpuTempC)
  return {"cpu": round(sum(cpu) / len(cpu)) if cpu else None, "gpu": device.gpuUsagePercent,
          "maxTemp": _num(device.maxTempC, 1), "gpuTemp": _num(gpu[0], 1) if gpu else None,
          "memory": device.memoryUsagePercent, "fan": device.fanSpeedPercentDesired,
          "vehicle": None if pandas is None else "online" if pandas and str(pandas[0].pandaType) != "unknown" else "offline",
          "connect": link_state(device.lastAthenaPingTime, now_ns), "sunnylink": sunnylink_state(params, now_ns),
          "network": str(device.networkType), "strength": device.networkStrength.raw}


class OnroadSource:
  """The latest message of each service, read without ever creating a queue (see SERVICES)."""

  def __init__(self, services=SERVICES):
    from openpilot.cereal import messaging

    self._messaging = messaging
    self._socks = dict.fromkeys(services)
    self.latest = {}
    self.trip = Trip()
    self.held = Held()
    self.settings = dict(DEFAULT_SETTINGS)
    self._params = None
    self._settings_at = -SETTINGS_SECONDS
    self._model_frame = None
    self._next_metrics = 0.
    self._scan_at = None
    self._device_at = None
    self._panda_at = None
    self._navigation_at = None
    self._next_egpu = 0.
    self._next_poll = 0.

  def _refresh_settings(self, now):
    if now - self._settings_at < SETTINGS_SECONDS:
      return
    self._settings_at = now
    try:
      if self._params is None:
        from openpilot.common.params import Params
        self._params = Params()
      self.settings = read_settings(self._params)
    except Exception:
      self.settings = dict(DEFAULT_SETTINGS)

  def poll(self):
    """Reads what is new. The new model frame's camera time (timestampEof) when one came in, else None."""
    now = time.monotonic()
    if now < self._next_poll:
      return None
    self._next_poll = now + POLL_SECONDS
    self._refresh_settings(now)
    fresh_model = None
    for service, sock in self._socks.items():
      if sock is None:
        if not os.path.exists(queue_path(service)):
          continue
        sock = self._socks[service] = self._messaging.sub_sock(service, conflate=True)
      msg = self._messaging.recv_one_or_none(sock)
      if msg is None:
        continue
      self.held.remember(self.latest, msg)
      if service == "radarTracks":
        self._scan_at = now
      elif service == "deviceState":
        self._device_at = now
      elif service == "pandaStates":
        self._panda_at = now
      elif service == "carState":
        selfdrive = self.latest.get("selfdriveState")
        self.trip.update(msg.logMonoTime, msg.carState.vEgo, selfdrive is not None and selfdrive.enabled)
        self.held.car(msg.logMonoTime, msg.carState.standstill)
      elif service == "navInstruction":
        self._navigation_at = now
      elif service == "longitudinalPlanSP":
        alerts = msg.longitudinalPlanSP.e2eAlerts
        self.held.plan(msg.logMonoTime, alerts.greenLightAlert, alerts.leadDepartAlert)
      elif service == "modelV2" and msg.modelV2.frameId != self._model_frame:
        self._model_frame = msg.modelV2.frameId
        fresh_model = msg.modelV2.timestampEof
    # the comma four shows its route only while navInstruction keeps coming and the comma has a destination
    routing = self._navigation_at is not None and now - self._navigation_at < NAV_STALE_SECONDS and self.settings.get("navigation")
    self.held.navigation = self.latest.get("navInstruction") if routing else None
    if now >= self._next_egpu:
      self._next_egpu = now + EGPU_SECONDS
      self.held.egpu = egpu_share.read()
      self.held.egpu_style = egpu_share.read_style()
      self.held.egpu_icon = egpu_share.read_icon()
    return fresh_model

  def wide_road(self, wide):
    """Whether the comma's onroad view would show the wide road camera now (wide_road), given whether it does."""
    car = self.latest.get("carState")
    return car is not None and wide_road(wide, car.vEgo, bool(self.settings.get("longitudinal")))

  def message(self, rtp=None, video=None, *, radar_debug=False):
    if self._scan_at is not None and time.monotonic() - self._scan_at > MAX_AGE_NS / 1e9:
      self.latest.pop("radarTracks", None)
      self._scan_at = None
    result = message(self.latest, self.trip, rtp, self.settings, self.held, video, radar_debug=radar_debug)
    # Piggyback on one model frame per second at most. A stopped deviceState publisher must expire on the phone.
    if result is not None and self._device_at is not None:
      now = time.monotonic()
      if now >= self._next_metrics:
        self._next_metrics = now + 1.
        if now - self._device_at < 2.:
          try:
            pandas = self.latest.get("pandaStates")
            if self._panda_at is not None and now - self._panda_at >= 2.:
              pandas = []
            result["device"] = sidebar_sample(self.latest["deviceState"], pandas, self._params, time.monotonic_ns())
          except (AttributeError, TypeError, ValueError, OverflowError):
            pass  # optional instruments cannot interrupt the road stream
        self._device_at = None
    return result
