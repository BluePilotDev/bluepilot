"""BP view's onroad data: one JSON message per model frame, sent to the phone beside the road camera's video.

The phone draws the road, the lead and the instruments itself from these. Lane lines, road edges and the path are sent as
modelV2 gives them (camera-relative, z down); the phone lowers lines to the road by the calibration height. Nothing here
carries a location, GPS, VIN or device identifier.
"""
import math
import os
import time

from bluepilot.system.bluetooth.camera import queue_path

# Read only. Each is subscribed once its publisher has made the queue: the Companion service runs as root, and a root
# subscriber that made the queue first would leave the comma-user publisher unable to publish.
SERVICES = ("modelV2", "carState", "selfdriveState", "radarState", "controlsState", "extrinsicsCalibration",
            "narrowRoadCameraState", "deviceState", "driverStateV2", "driverMonitoringState", "longitudinalPlan",
            "carOutput", "controllerStateBP", "carStateBP", "longitudinalPlanSP", "liveMapDataSP")
POLL_SECONDS = .05
FALLBACK_HEIGHT_M = 1.22


def _num(value, places=3):
  value = float(value)
  return round(value, places) if math.isfinite(value) else 0.


def _nums(values):
  return [_num(v) for v in values]


def _xyz(line):
  return {"x": _nums(line.x), "y": _nums(line.y), "z": _nums(line.z)}


def road_camera(device_type, sensor):
  """The road camera's focal length as fractions of its frame's width and height."""
  from openpilot.common.transformations.camera import DEVICE_CAMERAS

  config = DEVICE_CAMERAS.get((device_type, sensor)) or DEVICE_CAMERAS[("tici", "ox03c10")]
  road = config.narrow_road
  return {"fx": _num(road.focal_length / road.width, 5), "fy": _num(road.focal_length / road.height, 5)}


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
  return {"title": selfdrive.alertText1, "detail": selfdrive.alertText2, "status": status, "size": size}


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
  return {"faceDetected": bool(side.faceProb > .5), "distracted": bool(policy.isDistracted),
          "awareness": _num(min(max(policy.awarenessPercent / 100, 0.), 1.)),
          "yawDeg": _num(math.degrees(orientation[1] if len(orientation) > 1 else 0.)),
          "pitchDeg": _num(math.degrees(orientation[0]))}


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
  return [{"distanceM": _num(lead.dRel), "offsetM": _num(-lead.yRel), "relSpeedMps": _num(lead.vRel)} for lead in leads]


def build_frame(msgs):
  """The phone's frame from the latest message of each service (a dict of service name to that service's struct).
  None until the model, the car and openpilot's state have all been heard."""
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

  return {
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
      "personality": personality if personality in ("relaxed", "standard", "aggressive") else "standard",
      "lateralMode": _lateral_mode(msgs.get("controllerStateBP")),
      "confidence": _num((1 - max(brake, default=0.)) * (1 - max(steer, default=0.))),
    },
    "driver": _driver(msgs.get("driverStateV2"), msgs.get("driverMonitoringState")),
    "hybrid": _hybrid(car_bp),
    "speedLimitMps": speed_limit,
    "alert": _alert(selfdrive),
    "laneChange": lane_change,
    "roadName": road_name,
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


def message(msgs, trip, rtp=None):
  """The whole message for one model frame, or None."""
  frame = build_frame(msgs)
  if frame is None:
    return None
  calibration = msgs.get("extrinsicsCalibration")
  rpy = _nums(calibration.rpyCalib) if calibration is not None and len(calibration.rpyCalib) == 3 else [0., 0., 0.]
  height = calibration.height[0] if calibration is not None and len(calibration.height) else FALLBACK_HEIGHT_M
  device = msgs.get("deviceState")
  sensor = msgs.get("narrowRoadCameraState")
  camera = road_camera(str(device.deviceType) if device is not None else "tici",
                       str(sensor.sensor) if sensor is not None else "ox03c10")
  return {"v": 1, "rtp": rtp, "camera": camera, "calibration": {"rpy": rpy, "heightM": _num(height)},
          "trip": trip.as_dict(), "frame": frame}


class OnroadSource:
  """The latest message of each service, read without ever creating a queue (see SERVICES)."""

  def __init__(self, services=SERVICES):
    from openpilot.cereal import messaging

    self._messaging = messaging
    self._socks = dict.fromkeys(services)
    self.latest = {}
    self.trip = Trip()
    self._model_frame = None
    self._next_poll = 0.

  def poll(self):
    """Reads what is new. The new model frame's camera time (timestampEof) when one came in, else None."""
    now = time.monotonic()
    if now < self._next_poll:
      return None
    self._next_poll = now + POLL_SECONDS
    fresh_model = None
    for service, sock in self._socks.items():
      if sock is None:
        if not os.path.exists(queue_path(service)):
          continue
        sock = self._socks[service] = self._messaging.sub_sock(service, conflate=True)
      msg = self._messaging.recv_one_or_none(sock)
      if msg is None:
        continue
      self.latest[service] = getattr(msg, service)
      if service == "carState":
        selfdrive = self.latest.get("selfdriveState")
        self.trip.update(msg.logMonoTime, msg.carState.vEgo, selfdrive is not None and selfdrive.enabled)
      elif service == "modelV2" and msg.modelV2.frameId != self._model_frame:
        self._model_frame = msg.modelV2.frameId
        fresh_model = msg.modelV2.timestampEof
    return fresh_model

  def message(self, rtp=None):
    return message(self.latest, self.trip, rtp)
