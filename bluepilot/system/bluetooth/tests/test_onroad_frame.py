import json
import math
import unittest
from unittest.mock import Mock, patch

from openpilot.cereal import messaging
from bluepilot.system.bluetooth import camera, onroad_frame
from bluepilot.system.bluetooth.onroad_frame import Held, Trip, build_frame, message, read_settings

XS = [0., 10.5, 20.12345]


def struct(service, **fill):
  msg = messaging.new_message(service)
  data = getattr(msg, service)
  for key, value in fill.items():
    setattr(data, key, value)
  return msg, data


def drive():
  """The latest message of each service on an engaged highway drive."""
  model_msg, model = struct("modelV2", frameId=1234)
  for name in ("position", "acceleration"):
    line = getattr(model, name)
    line.x, line.y, line.z = XS, [0., .1, .2], [0., 0., 0.]
  lanes = model.init("laneLines", 4)
  for i, lane in enumerate(lanes):
    lane.x, lane.y, lane.z = XS, [i - 1.5] * 3, [1.31234] * 3
  model.laneLineProbs = [.1, .9, .95, .2]
  edges = model.init("roadEdges", 2)
  for i, edge in enumerate(edges):
    edge.x, edge.y, edge.z = XS, [i * 6. - 3] * 3, [1.3] * 3
  model.roadEdgeStds = [.4, .5]
  model.meta.disengagePredictions.brakeDisengageProbs = [.1, .2]
  model.meta.disengagePredictions.steerOverrideProbs = [.5]

  car_msg, _ = struct("carState", vEgo=29., vEgoCluster=29.5, steeringAngleDeg=-4.2, aEgo=.25, leftBlinker=True,
                        rightBlindspot=True, vCruiseCluster=113.)
  selfdrive_msg, _ = struct("selfdriveState", enabled=True, active=True, personality="aggressive")
  radar_msg, radar = struct("radarState")
  radar.leadOne.present, radar.leadOne.dRel, radar.leadOne.yRel, radar.leadOne.vRel = True, 40., .5, -1.5
  radar.leadOne.radar = True
  radar.leadTwo.present, radar.leadTwo.dRel = True, 41.
  controls_msg, _ = struct("controlsState", curvature=.001)
  calibration_msg, _ = struct("extrinsicsCalibration", rpyCalib=[0., .02, -.01], height=[1.25])
  device_msg, _ = struct("deviceState", deviceType="tizi")
  sensor_msg, _ = struct("narrowRoadCameraState", sensor="ox03c10")
  output_msg, output = struct("carOutput")
  output.actuatorsOutput.torque = .4
  plan_msg, _ = struct("longitudinalPlan", longitudinalPlanSource="e2e")
  plan_sp_msg, plan_sp = struct("longitudinalPlanSP")
  plan_sp.speedLimit.resolver.speedLimitValid = True
  plan_sp.speedLimit.resolver.speedLimit = 29.0576
  controller_msg, controller = struct("controllerStateBP", activeLateralMode="curvature")
  controller.lateral.pathAngleEnabled = True
  car_bp_msg, car_bp = struct("carStateBP")
  car_bp.hybridDrive.dataAvailable = True
  car_bp.hybridDrive.throttleDemandPercent = 31.
  car_bp.hybridDrive.powerFlowMode = "EV"
  car_bp.hybridBattery.socActual = 62.5
  state_msg, state = struct("driverStateV2")
  state.rightDriverData.faceProb = .9
  state.rightDriverData.faceOrientation = [math.radians(-5), math.radians(12), math.radians(-3)]
  monitoring_msg, monitoring = struct("driverMonitoringState", isRHD=True, activePolicy="vision")
  monitoring.visionPolicyState.pose.yaw = math.radians(9)
  monitoring.visionPolicyState.pose.pitch = math.radians(-4)
  monitoring.visionPolicyState.isDistracted = False
  monitoring.visionPolicyState.awarenessPercent = 87.
  map_msg, _ = struct("liveMapDataSP", roadName="Main Street")
  msgs = (model_msg, car_msg, selfdrive_msg, radar_msg, controls_msg, calibration_msg, device_msg, sensor_msg, output_msg,
          plan_msg, plan_sp_msg, controller_msg, car_bp_msg, state_msg, monitoring_msg, map_msg)
  return {msg.which(): getattr(msg.as_reader(), msg.which()) for msg in msgs}


def with_change(msgs, service, change):
  msg = messaging.new_message(service)
  setattr(msg, service, msgs[service].as_builder())
  change(getattr(msg, service))
  return {**msgs, service: getattr(msg.as_reader(), service)}


class TestOnroadFrame(unittest.TestCase):
  def test_frame_carries_the_model_and_car_as_the_phone_reads_them(self):
    frame = build_frame(drive())
    self.assertEqual(set(frame), {"frameId", "path", "pathAccel", "lanes", "edges", "leads", "car", "assist", "driver", "hybrid",
                                  "speedLimitMps", "alert", "laneChange", "roadName", "laneChangeState", "speedLimit",
                                  "smartCruise", "e2eAlert", "standstill", "reverse", "parkAid", "laneShift", "dev", "settings",
                                  "longitudinal", "batteryThermal", "navigation", "egpu", "egpuStyle", "egpuIcon"})
    self.assertEqual(frame["frameId"], 1234)
    self.assertEqual(frame["path"]["x"], [0., 10.5, 20.123])
    # Lines stay camera-relative (z down from the camera); the phone lowers them by the calibration height.
    self.assertEqual(frame["lanes"][1], {"line": {"x": [0., 10.5, 20.123], "y": [-.5] * 3, "z": [1.312] * 3}, "prob": .9})
    self.assertEqual([edge["std"] for edge in frame["edges"]], [.4, .5])
    self.assertEqual(frame["leads"], [{"distanceM": 40., "offsetM": -.5, "relSpeedMps": -1.5, "radar": True}])
    self.assertEqual(frame["car"], {"speedMps": 29.5, "steeringDeg": -4.2, "steeringTorque": -.4, "accelMps2": .25,
                                    "latAccelMps2": .841, "leftBlinker": True, "rightBlinker": False, "leftBlindspot": False,
                                    "rightBlindspot": True, "brakeLights": False})
    self.assertEqual(frame["assist"], {"status": "engaged", "experimental": True, "setSpeedKph": 113., "personality": "aggressive",
                                       "lateralMode": "curvature+angle", "confidence": .4, "uiStatus": "engaged", "mads": None,
                                       "lateralOnly": False})
    self.assertEqual(frame["driver"], {"faceDetected": True, "distracted": False, "awareness": .87, "yawDeg": 12., "pitchDeg": -5.,
                                       "rollDeg": -3., "visionActive": True, "poseYawDeg": 9., "posePitchDeg": -4.})
    self.assertEqual(frame["hybrid"], {"socPct": 62.5, "demandPct": 31., "evThresholdPct": None, "mode": "EV"})
    self.assertEqual(frame["speedLimitMps"], 29.058)
    self.assertEqual((frame["alert"], frame["laneChange"], frame["roadName"]), (None, None, "Main Street"))

  def test_all_five_personalities_reach_the_phone(self):
    # BluePilot's YOLO and Texas (personality_bp.py) were sent as Standard
    for name in ("relaxed", "standard", "aggressive", "yolo", "texas"):
      msgs = with_change(drive(), "selfdriveState", lambda s, name=name: setattr(s, "personality", name))
      self.assertEqual(build_frame(msgs)["assist"]["personality"], name)

  def test_frame_waits_for_the_model_the_car_and_openpilot(self):
    msgs = drive()
    for service in ("modelV2", "carState", "selfdriveState"):
      self.assertIsNone(build_frame({k: v for k, v in msgs.items() if k != service}))
    only = build_frame({k: msgs[k] for k in ("modelV2", "carState", "selfdriveState")})
    self.assertEqual((only["leads"], only["driver"], only["hybrid"], only["speedLimitMps"], only["roadName"]), ([], None, None, None, None))
    self.assertEqual((only["assist"]["experimental"], only["assist"]["lateralMode"], only["car"]["steeringTorque"]), (False, None, 0.))
    self.assertEqual((only["speedLimit"], only["smartCruise"], only["parkAid"], only["e2eAlert"], only["laneChangeState"],
                      only["laneShift"]), (None, None, None, None, None, None))
    self.assertEqual(only["dev"], {"latActive": None, "steeringPressed": False, "lateralControl": None, "steerDesiredDeg": None,
                                   "desiredLatAccelMps2": None, "steeringTorqueEps": 0.})
    self.assertEqual(only["settings"], onroad_frame.DEFAULT_SETTINGS)

  def test_alerts_and_status(self):
    msgs = drive()

    def alert(**fields):
      return build_frame(with_change(msgs, "selfdriveState", lambda s: [setattr(s, k, v) for k, v in fields.items()]))

    self.assertIsNone(alert(alertSize="mid", alertText1="", alertText2="")["alert"])
    self.assertIsNone(alert(alertSize="none", alertText1="Hidden")["alert"])
    frame = alert(alertSize="full", alertText1="TAKE CONTROL IMMEDIATELY", alertText2="Stock AEB", alertStatus="critical")
    self.assertEqual(frame["alert"], {"title": "TAKE CONTROL IMMEDIATELY", "detail": "Stock AEB", "status": "critical", "size": "full",
                                      "event": None, "steerRequired": False})
    self.assertEqual(frame["assist"]["status"], "critical")
    frame = alert(alertSize="small", alertText1="Pay Attention", alertStatus="userPrompt")
    self.assertEqual((frame["alert"]["status"], frame["assist"]["status"]), ("prompt", "warning"))
    self.assertEqual(alert(alertSize="small", alertText1="Steer", alertStatus="normal")["alert"]["status"], "normal")
    self.assertEqual(alert(state="overriding")["assist"]["status"], "override")
    self.assertEqual(alert(enabled=False, alertSize="mid", alertText1="x", alertStatus="critical")["assist"]["status"], "disengaged")

  def test_driver_pose_uses_the_comma_display_yaw_convention(self):
    msgs = with_change(drive(), "driverMonitoringState", lambda dm: (setattr(dm, "isRHD", False), setattr(dm, "activePolicy", "wheeltouch")))
    driver = build_frame(msgs)["driver"]
    self.assertFalse(driver["visionActive"])
    self.assertEqual(driver["poseYawDeg"], -9.)
    self.assertEqual(driver["rollDeg"], 0.)

  def test_optional_inputs(self):
    msgs = drive()
    self.assertIsNone(build_frame(with_change(msgs, "carStateBP", lambda c: setattr(c.hybridDrive, "dataAvailable", False)))["hybrid"])
    self.assertIsNone(build_frame(with_change(msgs, "longitudinalPlanSP",
                                              lambda p: setattr(p.speedLimit.resolver, "speedLimitValid", False)))["speedLimitMps"])
    self.assertEqual(build_frame(with_change(msgs, "controllerStateBP",
                                             lambda c: setattr(c, "activeLateralMode", "angle")))["assist"]["lateralMode"], "angle")
    self.assertEqual(build_frame(with_change(msgs, "controllerStateBP",
                                             lambda c: setattr(c.lateral, "pathAngleEnabled", False)))["assist"]["lateralMode"], "curvature")
    far = build_frame(with_change(msgs, "radarState", lambda r: setattr(r.leadTwo, "dRel", 70.)))
    self.assertEqual([lead["radar"] for lead in far["leads"]], [True, False])
    self.assertEqual([lead["distanceM"] for lead in far["leads"]], [40., 70.])
    self.assertFalse(build_frame(with_change(msgs, "longitudinalPlan",
                                             lambda p: setattr(p, "longitudinalPlanSource", "lead0")))["assist"]["experimental"])
    changing = with_change(msgs, "modelV2", lambda m: (setattr(m.meta, "laneChangeState", "laneChangeStarting"),
                                                       setattr(m.meta, "laneChangeDirection", "right")))
    self.assertEqual(build_frame(changing)["laneChange"], "right")
    output = with_change(msgs, "carOutput", lambda c: setattr(c.actuatorsOutput, "torque", -3.))
    self.assertEqual(build_frame(output)["car"]["steeringTorque"], 1.)

  def test_mads_lateral_only_and_the_comma_status(self):
    def status(enabled=False, state="enabled", mads=None, long_override=False):
      msgs = with_change(drive(), "selfdriveState", lambda s: (setattr(s, "enabled", enabled), setattr(s, "state", state)))
      if mads is not None:
        sp = messaging.new_message("selfdriveStateSP")
        for key, value in mads.items():
          setattr(sp.selfdriveStateSP.mads, key, value)
        msgs["selfdriveStateSP"] = sp.as_reader().selfdriveStateSP
      events = messaging.new_message("onroadEvents", 1)
      events.onroadEvents[0].overrideLongitudinal = long_override
      msgs["onroadEvents"] = events.as_reader().onroadEvents
      assist = build_frame(msgs)["assist"]
      return assist["status"], assist["uiStatus"], assist["mads"], assist["lateralOnly"]

    steering = {"available": True, "enabled": True, "active": True, "state": "enabled"}
    # MADS steering with openpilot's longitudinal off: the comma's lat_only (cyan); status stays as older apps read it.
    self.assertEqual(status(mads=steering), ("disengaged", "lat_only", {"enabled": True, "active": True, "state": "enabled"}, True))
    self.assertEqual(status(True, mads=steering)[1:], ("engaged", {"enabled": True, "active": True, "state": "enabled"}, False))
    self.assertEqual(status(True, mads={**steering, "enabled": False, "active": False, "state": "disabled"})[1], "long_only")
    self.assertEqual(status(mads={**steering, "state": "paused", "active": False})[1::2], ("override", False))
    self.assertEqual(status(mads={**steering, "state": "overriding"})[1], "override")
    # openpilot overriding: with MADS only a longitudinal override is one; without MADS any override is.
    self.assertEqual(status(True, "overriding", mads=steering)[1], "engaged")
    self.assertEqual(status(True, "overriding", mads=steering, long_override=True)[1], "override")
    self.assertEqual(status(True, "overriding")[1], "override")
    self.assertEqual(status(True, "preEnabled", mads=steering)[1], "override")
    # MADS not available on this car, or no selfdriveStateSP: as upstream.
    self.assertEqual(status(mads={**steering, "available": False})[1:], ("disengaged", None, False))
    self.assertEqual(status(True)[1:], ("engaged", None, False))

  def test_speed_limit_sign_mirrors_the_comma(self):
    def sign(change=lambda r: None, map_change=lambda m: None):
      msgs = with_change(drive(), "longitudinalPlanSP", lambda p: change(p.speedLimit))
      return build_frame(with_change(msgs, "liveMapDataSP", map_change))["speedLimit"]

    def limit(r):
      r.resolver.speedLimit, r.resolver.speedLimitLast, r.resolver.speedLimitFinalLast = 20.1168, 20.1168, 22.352
      r.resolver.speedLimitOffset, r.resolver.source, r.assist.state = 2.2352, "map", "preActive"
    ahead = lambda m: (setattr(m, "speedLimitAheadValid", True), setattr(m, "speedLimitAhead", 29.0576),  # noqa: E731
                       setattr(m, "speedLimitAheadDistance", 412.37))
    self.assertEqual(sign(limit, ahead), {"valueMps": 20.117, "valid": True, "offsetMps": 2.235, "finalMps": 22.352, "source": "map",
                                          "assist": "preActive", "ahead": {"valueMps": 29.058, "distanceM": 412.4}})
    # The comma keeps showing the last limit, grayed, once it isn't current; with neither there is no value.
    stale = sign(lambda r: (limit(r), setattr(r.resolver, "speedLimitValid", False), setattr(r.resolver, "speedLimitLastValid", True)))
    self.assertEqual((stale["valueMps"], stale["valid"]), (20.117, False))
    none = sign(lambda r: (limit(r), setattr(r.resolver, "speedLimitValid", False)))
    self.assertEqual((none["valueMps"], none["finalMps"]), (None, None))
    # The ahead card: a map limit only, and only when it differs from the current one.
    self.assertIsNone(sign(lambda r: (limit(r), setattr(r.resolver, "source", "car")), ahead)["ahead"])
    self.assertIsNone(sign(limit, lambda m: (ahead(m), setattr(m, "speedLimitAhead", 20.1168)))["ahead"])
    self.assertIsNone(sign(limit)["ahead"])
    self.assertIsNone(build_frame({k: v for k, v in drive().items() if k != "liveMapDataSP"})["speedLimit"]["ahead"])

  def test_smart_cruise_badges_and_lane_change_state(self):
    def scc(change):
      return build_frame(with_change(drive(), "longitudinalPlanSP", change))["smartCruise"]

    self.assertEqual(scc(lambda p: None), {"vision": None, "map": None, "override": False, "planSource": "cruise"})
    both = scc(lambda p: (setattr(p.smartCruiseControl.vision, "enabled", True), setattr(p.smartCruiseControl.vision, "active", True),
                          setattr(p.smartCruiseControl.vision, "state", "turning"), setattr(p.smartCruiseControl.map, "enabled", True),
                          setattr(p, "longitudinalPlanSource", "sccVision")))
    self.assertEqual(both, {"vision": {"active": True, "state": "turning"}, "map": {"active": False, "state": "disabled"},
                            "override": False, "planSource": "sccVision"})
    control = messaging.new_message("carControl")
    control.carControl.cruiseControl.override = True
    control.carControl.latActive = True
    msgs = {**drive(), "carControl": control.as_reader().carControl}
    self.assertTrue(build_frame(msgs)["smartCruise"]["override"])
    self.assertTrue(build_frame(msgs)["dev"]["latActive"])

    for state in ("preLaneChange", "laneChangeStarting", "laneChangeFinishing"):
      changing = with_change(drive(), "modelV2", lambda m, state=state: (setattr(m.meta, "laneChangeState", state),
                                                                           setattr(m.meta, "laneChangeDirection", "left")))
      self.assertEqual((build_frame(changing)["laneChangeState"], build_frame(changing)["laneChange"]), (state, "left"))

  def test_park_sensors_and_reverse(self):
    def aid(change):
      return build_frame(with_change(drive(), "carStateBP", lambda c: change(c.parkAid)))["parkAid"]

    def zones(p):
      p.dataAvailable, p.frontStatus, p.rearStatus = True, 1, 3
      p.frontZones, p.rearZones = [15, 9, 15, 15], [15, 15, 2, 0]
    self.assertEqual(aid(zones), {"front": [15, 9, 15, 15], "rear": [15, 15, 2, 0], "frontOn": True, "rearOn": False})
    self.assertIsNone(aid(lambda p: (zones(p), setattr(p, "dataAvailable", False))))
    self.assertIsNone(aid(lambda p: (zones(p), setattr(p, "rearZones", [15, 15]))))
    self.assertFalse(build_frame(drive())["reverse"])
    self.assertTrue(build_frame(with_change(drive(), "carState", lambda c: setattr(c, "gearShifter", "reverse")))["reverse"])

  def test_move_over_for_trucks_shift(self):
    def shift(**fill):
      nudge_msg, _ = struct("laneNudgeBP", **fill)
      return build_frame({**drive(), "laneNudgeBP": nudge_msg.as_reader().laneNudgeBP})["laneShift"]

    # moving left (left-positive) away from a truck on the right; no vehicle near on the left
    self.assertEqual(shift(enabled=True, offset=.31234, target=.4, threatSide=2, state=1, gate=0, gapLeft=99., gapRight=1.1,
                           largeRight=True, room=.47),
                     {"offsetM": .312, "targetM": .4, "side": "right", "state": "nudge", "gate": "ok", "largeLeft": False,
                      "largeRight": True, "gapLeftM": None, "gapRightM": 1.1, "roomM": .47})
    boxed = shift(enabled=True, state=3, gate=0, gapLeft=1.5, gapRight=.2, largeLeft=True)
    self.assertEqual((boxed["side"], boxed["state"], boxed["offsetM"], boxed["largeLeft"]), (None, "blocked", 0., True))
    self.assertEqual((shift(enabled=True, state=2, threatSide=1)["state"], shift(enabled=True, gate=1)["gate"]), ("hold", "speed"))
    self.assertEqual((shift(enabled=True, state=7)["state"], shift(enabled=True, gate=42)["gate"]), ("7", "42"))  # a newer comma's
    # Move Over for Trucks off, or Blendful off: a shadow computation, nothing moves, nothing shown
    self.assertIsNone(shift(enabled=False, offset=.3, threatSide=2, state=1))
    self.assertIsNone(build_frame(drive())["laneShift"])

  def test_developer_readouts(self):
    msgs = with_change(drive(), "controlsState", lambda c: (setattr(c, "desiredCurvature", .002), c.lateralControlState.init("angleState"),
                                                             setattr(c.lateralControlState.angleState, "steeringAngleDesiredDeg", -12.34)))
    msgs = with_change(msgs, "carState", lambda c: (setattr(c, "steeringPressed", True), setattr(c, "steeringTorqueEps", 1.234)))
    self.assertEqual(build_frame(msgs)["dev"], {"latActive": None, "steeringPressed": True, "lateralControl": "angle",
                                                "steerDesiredDeg": -12.3, "desiredLatAccelMps2": 1.68, "steeringTorqueEps": 1.23})
    torque = with_change(drive(), "controlsState", lambda c: c.lateralControlState.init("torqueState"))
    self.assertEqual((build_frame(torque)["dev"]["lateralControl"], build_frame(torque)["dev"]["steerDesiredDeg"]), ("torque", None))

  def test_standstill_timer_and_e2e_alerts_are_held(self):
    held = Held()
    held.car(1_000_000_000, True)
    held.car(4_500_000_000, True)
    self.assertEqual(held.standstill_seconds, 3.5)
    stopped = with_change(drive(), "carState", lambda c: setattr(c, "standstill", True))
    self.assertEqual(build_frame(stopped, held=held)["standstill"], {"seconds": 3.5})
    self.assertEqual(build_frame(stopped)["standstill"], {"seconds": 0.})
    self.assertIsNone(build_frame(drive(), held=held)["standstill"])
    held.car(5_000_000_000, False)
    self.assertEqual(held.standstill_seconds, 0.)

    held.plan(6_000_000_000, True, False)
    held.plan(6_050_000_000, False, False)
    self.assertEqual(build_frame(drive(), held=held)["e2eAlert"], "greenLight")
    # Hidden while the comma shows another alert, as its screen hides it.
    covered = with_change(drive(), "selfdriveState", lambda s: (setattr(s, "alertSize", "small"), setattr(s, "alertText1", "Steer")))
    self.assertIsNone(build_frame(covered, held=held)["e2eAlert"])
    held.car(8_900_000_000, False)
    self.assertEqual(held.e2e_alert, "greenLight")
    held.car(9_000_000_001, False)
    self.assertIsNone(held.e2e_alert)
    held.plan(9_100_000_000, False, True)
    self.assertEqual(held.e2e_alert, "leadDepart")
    self.assertIsNone(build_frame(drive())["e2eAlert"])

  def test_settings_read_from_params_and_fall_back(self):
    class Params:
      def __init__(self, values):
        self.values = values

      def get(self, key, return_default=False):
        value = self.values[key]
        if isinstance(value, Exception):
          raise value
        return value

      def get_bool(self, key):
        return self.get(key)

    unread = {"longitudinal": False, "batteryTemp": False, "navigation": False}  # keys this fake lacks keep their defaults
    self.assertEqual(read_settings(Params({"SpeedLimitMode": 2, "StandstillTimer": True, "BPParkSensors": True, "DevUIInfo": 3,
                                           "BPShowWheelHand": True, "BPLaneNudge": True, "BPShowLaneShift": False})),
                     {"speedLimitMode": "warning", "standstillTimer": True, "parkSensors": True, "devUi": "both", "wheelHand": True,
                      "moveOver": True, "laneShift": False, **unread})
    broken = read_settings(Params({"SpeedLimitMode": 9, "StandstillTimer": KeyError("x"), "BPParkSensors": False, "DevUIInfo": None,
                                   "BPShowWheelHand": KeyError("x"), "BPLaneNudge": KeyError("x"), "BPShowLaneShift": KeyError("x")}))
    self.assertEqual(broken, {"speedLimitMode": "information", "standstillTimer": False, "parkSensors": False, "devUi": "off",
                              "wheelHand": False, "moveOver": False, "laneShift": True, **unread})
    settings = {**onroad_frame.DEFAULT_SETTINGS, "speedLimitMode": "off"}
    self.assertEqual(build_frame(drive(), settings)["settings"]["speedLimitMode"], "off")
    self.assertEqual(message(drive(), Trip(), settings=settings)["frame"]["settings"], settings)

  def test_message_has_the_camera_calibration_and_trip_and_nothing_identifying(self):
    trip = Trip()
    msg = message(drive(), trip, rtp=123)
    self.assertEqual(set(msg), {"v", "rtp", "camera", "calibration", "trip", "frame"})
    self.assertEqual((msg["v"], msg["rtp"]), (1, 123))
    self.assertEqual(msg["camera"], {"fx": 1.37344, "fy": 2.19205})
    self.assertEqual(msg["calibration"], {"rpy": [0., .02, -.01], "heightM": 1.25})
    self.assertEqual(onroad_frame.road_camera("mici", "os04c10"), {"fx": .84933, "fy": 1.50197})
    self.assertEqual(onroad_frame.road_camera("unknown", "unknown"), {"fx": 1.37344, "fy": 2.19205})
    text = json.dumps(msg).lower()
    for word in ("latitude", "longitude", "gps", "vin", "dongle", "serial"):
      self.assertNotIn(word, text)
    bare = message({k: v for k, v in drive().items() if k != "extrinsicsCalibration"}, trip)
    self.assertEqual(bare["calibration"], {"rpy": [0., 0., 0.], "heightM": 1.22})

  def test_message_names_its_video_frames_camera_and_carries_the_wide_one(self):
    msgs = with_change(drive(), "extrinsicsCalibration", lambda calib: setattr(calib, "wideFromDeviceEuler", [.001, -.0125, .02]))
    msg = message(msgs, Trip(), rtp=9, video="wide")
    self.assertEqual(set(msg), {"v", "rtp", "camera", "calibration", "trip", "frame", "video", "wideCamera"})
    self.assertEqual((msg["rtp"], msg["video"]), (9, "wide"))
    # "camera" and "rpy" stay the road camera's, as older apps read them; the wide camera rotates from it.
    self.assertEqual(msg["camera"], {"fx": 1.37344, "fy": 2.19205})
    # with how much closer the comma's own view frames it than the road camera: the 3X's here, the comma four's below
    self.assertEqual(msg["wideCamera"], {"fx": .29409, "fy": .46937, "zoom": round(1928 / 1080, 4)})
    self.assertEqual(msg["calibration"], {"rpy": [0., .02, -.01], "heightM": 1.25, "wideFromDevice": [.001, -.013, .02]})
    self.assertEqual(onroad_frame.road_camera("mici", "os04c10", wide=True), {"fx": .31641, "fy": .55954})
    self.assertEqual(message(drive(), Trip(), video="road")["calibration"]["wideFromDevice"], [0., 0., 0.])
    four = with_change(drive(), "deviceState", lambda state: setattr(state, "deviceType", "mici"))
    self.assertEqual(message(four, Trip(), video="wide")["wideCamera"]["zoom"], round(1.05 / 0.8, 4))

  def test_wide_road_camera_by_the_comma_views_speed_rule(self):
    wide_road = onroad_frame.wide_road
    for speed in (0., 4.99, 5., 7.5, 10., 10.01, 30.):
      self.assertFalse(wide_road(True, speed, False))  # only with openpilot's longitudinal
    self.assertTrue(wide_road(False, 4.99, True))
    self.assertFalse(wide_road(True, 10.01, True))
    for speed in (5., 7.5, 10.):  # between the two, whichever it is
      self.assertTrue(wide_road(True, speed, True))
      self.assertFalse(wide_road(False, speed, True))
    source = onroad_frame.OnroadSource()
    self.assertFalse(source.wide_road(True))  # no car yet
    source.latest = drive()
    source.settings = {**onroad_frame.DEFAULT_SETTINGS, "longitudinal": True}
    self.assertFalse(source.wide_road(True))  # 29 m/s
    source.latest = with_change(source.latest, "carState", lambda car: setattr(car, "vEgo", 3.))
    self.assertTrue(source.wide_road(False))
    source.settings = dict(onroad_frame.DEFAULT_SETTINGS)
    self.assertFalse(source.wide_road(True))

  def test_trip_integrates_speed_and_skips_gaps(self):
    trip = Trip()
    trip.update(0, 20., True)
    trip.update(500_000_000, 20., True)
    trip.update(1_000_000_000, 10., False)
    trip.update(9_000_000_000, 10., True)  # a gap is not driven
    trip.update(9_100_000_000, 10., True)
    self.assertEqual(trip.as_dict(), {"metres": 16., "engagedMetres": 11., "seconds": 1.1})


class FakeChannel:
  def __init__(self, accept=True):
    self.open = True
    self.accept = accept
    self.sent = []
    self.incoming = []

  def receive(self):
    return self.incoming.pop(0) if self.incoming else None

  def is_open(self):
    return self.open

  def send(self, text):
    self.sent.append(json.loads(text))
    return self.accept


class FakeSource:
  def __init__(self):
    self.camera_time = None
    self.wide = False

  def poll(self):
    return self.camera_time

  def message(self, rtp, video=None):
    return {"v": 1, "rtp": rtp} if video is None else {"v": 1, "rtp": rtp, "video": video}

  def wide_road(self, wide):
    return self.wide


def video(first=None, start=0, cameras=False):
  """The video's clock as the stream has it: its first frame's camera time (None before it), and its RTP start."""
  frames = camera.VideoFrames(start, 90_000, cameras)
  frames.first = first
  return frames


class TestOnroadSender(unittest.TestCase):
  def test_stream_health_is_independent_of_phone_presentation(self):
    channel, source = FakeChannel(), FakeSource()
    sender = camera.OnroadSender(channel, source)
    with patch.object(camera.time, "monotonic", return_value=42.):
      sender.tick(video())
      self.assertFalse(sender.fresh(42.))
      source.camera_time = 1
      sender.tick(video())
      self.assertTrue(sender.fresh(42.99))
      self.assertFalse(sender.presenting(42.99))  # an older app, or a hidden one
      self.assertFalse(sender.fresh(43.))
      channel.accept = False
      sender.tick(video())
      self.assertFalse(sender.fresh(42.))
      channel.accept = True
      sender.tick(video())
      channel.open = False
      sender.tick(video())
      self.assertFalse(sender.fresh(42.))

  def test_only_recent_displayed_frames_renew_presentation_and_hiding_invalidates_in_flight_replies(self):
    channel, source = FakeChannel(), FakeSource()
    sender = camera.OnroadSender(channel, source)
    source.camera_time = 1
    with patch.object(camera.time, "monotonic", return_value=42.) as now:
      def send():
        sender.tick(video(0))
        return f"shown:{channel.sent[-1]['displaySeq']}"

      first, second = send(), send()
      channel.incoming.extend([b"shown:1", "shown:999", "shown:01", "other"])
      self.assertFalse(sender.presenting(42.))
      channel.incoming.append(first)
      self.assertTrue(sender.presenting(42.1))
      channel.incoming.extend(["hidden", second])
      self.assertFalse(sender.presenting(42.2))
      self.assertTrue(sender.fresh(42.2))
      now.return_value = 43.
      shown = send()
      channel.incoming.append(shown)
      self.assertTrue(sender.presenting(43.1))
      now.return_value = 44.6
      send()  # new outgoing frames but no new display acknowledgement
      channel.incoming.append(shown)
      self.assertFalse(sender.presenting(44.6))
      self.assertTrue(sender.fresh(44.6))

  def test_failed_presentation_poll_does_not_stop_the_camera_or_overlay(self):
    channel, source = FakeChannel(), FakeSource()
    sender = camera.OnroadSender(channel, source)
    source.camera_time = 1
    sender.tick(video(0))
    channel.receive = Mock(side_effect=RuntimeError("closing"))
    self.assertFalse(sender.presenting(camera.time.monotonic()))
    sender.tick(video(0))
    self.assertEqual(len(channel.sent), 2)
    self.assertFalse(sender.stopped)

  def test_sidebar_status_only_reports_states_and_expires_pings(self):
    now = 100_000_000_000
    _, device = struct("deviceState", lastAthenaPingTime=now - 1)
    panda = messaging.new_message("pandaStates", 1)
    panda.pandaStates[0].pandaType = "blackPanda"
    params = {"SunnylinkDongleId": "private", "LastSunnylinkPingTime": str(now - 80_000_000_000)}

    class Params:
      get_bool = staticmethod(lambda key: True)
      get = staticmethod(params.get)

    sample = onroad_frame.sidebar_sample(device, panda.pandaStates, Params(), now)
    self.assertEqual((sample["vehicle"], sample["connect"], sample["sunnylink"]), ("online", "online", "error"))
    self.assertNotIn("private", json.dumps(sample))
    params.clear()
    self.assertEqual(onroad_frame.sunnylink_state(Params(), now), "registering")
    self.assertEqual(onroad_frame.sidebar_sample(device, [], None, now)["vehicle"], "offline")

  def test_device_sample_requires_new_data_and_is_rate_limited(self):
    source = onroad_frame.OnroadSource()
    source.latest = drive()
    _, device = struct("deviceState", cpuUsagePercent=[10, 42], gpuUsagePercent=15, memoryUsagePercent=54,
                       networkType="wifi", networkStrength="good", gpuTempC=[48.5], maxTempC=52., fanSpeedPercentDesired=35)
    source.latest["deviceState"] = device
    with patch.object(camera.time, "monotonic", return_value=10.) as now:
      source._device_at = 10.
      self.assertEqual(source.message()["device"], {"cpu": 26, "gpu": 15, "memory": 54, "network": "wifi", "strength": 3,
                                                    "gpuTemp": 48.5, "maxTemp": 52., "fan": 35,
                                                    "vehicle": None, "connect": "offline", "sunnylink": None})
      source._device_at = 10.4
      now.return_value = 10.4
      self.assertNotIn("device", source.message())
      now.return_value = 11.
      self.assertIn("device", source.message())
      now.return_value = 12.
      self.assertNotIn("device", source.message())
      source._device_at = 8.
      self.assertNotIn("device", source.message())

  def test_sends_each_new_model_frame_with_its_video_frames_rtp_time(self):
    channel, source = FakeChannel(), FakeSource()
    sender = camera.OnroadSender(channel, source)
    sender.tick(video(start=7))
    self.assertEqual(channel.sent, [])
    source.camera_time = 2_000_000_000
    sender.tick(video(start=7))
    sender.tick(video(1_000_000_000, 0xFFFFFFFF))
    self.assertEqual(channel.sent, [{"v": 1, "rtp": None, "displaySeq": 1}, {"v": 1, "rtp": 89_999, "displaySeq": 2}])
    channel.open = False
    sender.tick(video(1_000_000_000, 7))
    self.assertEqual(len(channel.sent), 2)

  def test_with_cameras_a_message_waits_for_its_video_frame_and_names_its_camera(self):
    channel, source = FakeChannel(), FakeSource()
    sender = camera.OnroadSender(channel, source)
    frames = video(cameras=True)
    second = 1_000_000_000
    with patch.object(camera.time, "monotonic", return_value=50.) as now:
      source.camera_time = 2 * second
      sender.tick(frames)
      self.assertEqual(channel.sent, [])  # the model is ahead of the video
      wide = frames.send(2 * second + 300_000, "wide")  # the wide camera's frame of that moment
      sender.tick(frames)
      self.assertEqual(channel.sent, [{"v": 1, "rtp": wide, "video": "wide", "displaySeq": 1}])
      self.assertEqual(wide & 1, 1)
      # A model frame whose video frame never goes out waits HOLD_SECONDS at most, then goes on the video's clock.
      source.camera_time = 2 * second + 50_000_000
      sender.tick(frames)
      now.return_value = 50. + camera.HOLD_SECONDS
      sender.tick(frames)
      self.assertEqual(channel.sent[-1], {"v": 1, "rtp": frames.rtp(source.camera_time, "wide"), "video": "wide", "displaySeq": 2})
      # The video gone on past a moment without a frame of it: no waiting.
      road = frames.send(2 * second + 150_000_000, "road")
      source.camera_time = 2 * second + 100_000_000
      sender.tick(frames)
      self.assertEqual(channel.sent[-1], {"v": 1, "rtp": frames.rtp(source.camera_time, "road"), "video": "road", "displaySeq": 3})
      source.camera_time = 2 * second + 150_000_000
      sender.tick(frames)
      self.assertEqual(channel.sent[-1], {"v": 1, "rtp": road, "video": "road", "displaySeq": 4})
      self.assertEqual(len(channel.sent), 4)

  def test_the_wide_camera_is_chosen_from_the_data_and_never_without_it(self):
    channel, source = FakeChannel(), FakeSource()
    sender = camera.OnroadSender(channel)
    self.assertFalse(sender.wide_road(True))  # no data yet
    sender.source = source
    source.wide = True
    self.assertTrue(sender.wide_road(False))
    source.wide_road = Mock(side_effect=AttributeError("carState"))
    with patch("sys.stderr"):
      self.assertFalse(sender.wide_road(True))
    self.assertTrue(sender.stopped)
    source.wide_road = lambda wide: True
    self.assertFalse(sender.wide_road(True))  # stopped: the phone could no longer tell the cameras apart

  def test_backs_off_while_the_phone_is_not_keeping_up(self):
    channel, source = FakeChannel(accept=False), FakeSource()
    source.camera_time = 1
    sender = camera.OnroadSender(channel, source)
    for _ in range(10):
      sender.tick(video(0))
    self.assertEqual(len(channel.sent), camera.MAX_OVERLAY_QUEUED)
    with patch.object(source, "poll", side_effect=AssertionError("backoff")) as poll:
      sender.tick(video(0))
      poll.assert_not_called()
    channel.accept = True
    with patch.object(camera.time, "monotonic", return_value=camera.time.monotonic() + camera.OVERLAY_RETRY_SECONDS):
      sender.tick(video(0))
      sender.tick(video(0))
    self.assertEqual((len(channel.sent), sender.queued), (camera.MAX_OVERLAY_QUEUED + 2, 0))

  def test_a_data_fault_stops_the_data_and_never_raises(self):
    channel, source = FakeChannel(), FakeSource()
    source.camera_time = 1
    channel.send = Mock(side_effect=RuntimeError("DataChannel is closed"))
    sender = camera.OnroadSender(channel, source)
    with patch("sys.stderr"):
      sender.tick(video(0))
    self.assertTrue(sender.stopped)
    source.poll = lambda: self.fail("polled after stopping")
    sender.tick(video(0))

  def test_source_subscribes_only_to_queues_that_exist_and_reads_new_model_frames(self):
    msgs = drive()
    model = messaging.new_message("modelV2")
    model.modelV2 = msgs["modelV2"].as_builder()
    model.modelV2.timestampEof = 5_000
    car = messaging.new_message("carState")
    car.carState = msgs["carState"].as_builder()
    replies = {"modelV2": [model.as_reader(), model.as_reader()], "carState": [car.as_reader(), None]}
    with (patch.object(messaging, "sub_sock", side_effect=lambda service, conflate: service) as subscribe,
          patch.object(messaging, "recv_one_or_none", side_effect=lambda sock: replies[sock].pop(0)),
          patch.object(onroad_frame.os.path, "exists", side_effect=lambda path: path in map(camera.queue_path, ("modelV2", "carState")))):
      source = onroad_frame.OnroadSource()
      self.assertEqual(source.poll(), 5_000)
      self.assertEqual({call.args[0] for call in subscribe.call_args_list}, {"modelV2", "carState"})
      source._next_poll = 0.
      self.assertIsNone(source.poll())  # the same model frame again
    self.assertEqual(set(source.latest), {"modelV2", "carState"})
    self.assertIsNone(source.message())  # no selfdriveState yet

  def test_source_holds_e2e_alerts_and_standstill_and_reads_settings_now_and_then(self):
    plan = messaging.new_message("longitudinalPlanSP")
    plan.longitudinalPlanSP.e2eAlerts.leadDepartAlert = True
    car = messaging.new_message("carState")
    car.carState.standstill = True
    replies = {"longitudinalPlanSP": [plan.as_reader()], "carState": [car.as_reader()]}

    class Params:
      reads = 0

      def get(self, key, return_default=False):
        Params.reads += 1
        return 0

      def get_bool(self, key):
        return True

    with (patch.object(messaging, "sub_sock", side_effect=lambda service, conflate: service),
          patch.object(messaging, "recv_one_or_none", side_effect=lambda sock: replies.get(sock, [None]).pop(0) if replies.get(sock) else None),
          patch.object(onroad_frame.os.path, "exists", side_effect=lambda path: path in map(camera.queue_path, replies))):
      source = onroad_frame.OnroadSource()
      source._params = Mock(wraps=Params())
      source.poll()
      reads = Params.reads
      source._next_poll = 0.
      source.poll()  # settings are read again only after SETTINGS_SECONDS
    self.assertEqual(Params.reads, reads)
    # this fake's CarParamsPersistent (0) is not a CarParams, so openpilot longitudinal reads as off
    self.assertEqual(source.settings, {"metric": True, "speedLimitMode": "off", "standstillTimer": True, "parkSensors": True, "devUi": "off",
                                       "longitudinal": False, "batteryTemp": True, "navigation": True, "wheelHand": True,
                                       "moveOver": True, "laneShift": False})
    self.assertEqual(source.held.e2e_alert, "leadDepart")
    self.assertEqual(source.held.standstill_seconds, 0.)


def long_on(msgs, **settings):
  return build_frame(msgs, {**onroad_frame.DEFAULT_SETTINGS, "longitudinal": True, **settings})


class TestCommaFourParts(unittest.TestCase):
  """What BP view needs for the comma four's looks: the following-distance column, the stop bar, lead bars, alert
  events, the wheel's critical state, the battery's temperature, the route and the external GPU badge."""

  def test_alert_event_and_steer_required(self):
    msgs = with_change(drive(), "selfdriveState", lambda s: (setattr(s, "alertSize", "small"), setattr(s, "alertText1", "Steer"),
                                                             setattr(s, "alertType", "preLaneChangeLeft/warning"),
                                                             setattr(s, "alertHudVisual", "steerRequired")))
    alert = build_frame(msgs)["alert"]
    self.assertEqual((alert["event"], alert["steerRequired"]), ("preLaneChangeLeft", True))

  def test_longitudinal_parts_only_with_openpilot_longitudinal(self):
    msgs = drive()
    self.assertIsNone(build_frame(msgs)["longitudinal"])
    self.assertIsNone(build_frame(msgs, onroad_frame.DEFAULT_SETTINGS)["longitudinal"])
    parts = long_on(msgs)["longitudinal"]
    self.assertEqual((parts["hasLead"], parts["gasOverride"], parts["accelTargetMps2"], parts["stopM"]), (False, False, None, None))
    self.assertEqual(parts["modelLeads"], [])  # the drive's plan is e2e; the model saw no lead

  def test_lead_gas_override_and_acceleration_target(self):
    msgs = with_change(drive(), "longitudinalPlan", lambda p: setattr(p, "hasLead", True))
    events = messaging.new_message("onroadEvents", 1)
    events.onroadEvents[0].name = "gasPressedOverride"
    control = messaging.new_message("carControl")
    control.carControl.longActive = True
    control.carControl.actuators.accel = -1.234
    msgs = {**msgs, "onroadEvents": events.as_reader().onroadEvents, "carControl": control.as_reader().carControl}
    parts = long_on(msgs)["longitudinal"]
    self.assertEqual((parts["hasLead"], parts["gasOverride"], parts["accelTargetMps2"]), (True, True, -1.23))

  def test_stop_bar_where_the_plan_slows_below_one_meter_a_second(self):
    def plan(velocities):
      def change(m):
        m.position.x = [0., 10., 20., 30.]
        m.velocity.x = velocities
      return long_on(with_change(drive(), "modelV2", change))["longitudinal"]["stopM"]

    self.assertIsNone(plan([10., 8., 5., 3.]))
    # 1 m/s is 4/5 of the way from 5 to 0; sent to a tenth of a meter
    self.assertEqual(plan([10., 5., 0., 0.]), round(18. + onroad_frame.RADAR_TO_CAMERA, 1))
    self.assertEqual(plan([0., 0., 0., 0.]), round(onroad_frame.RADAR_TO_CAMERA, 1))
    self.assertIsNone(plan([10., 5.]))  # a plan whose lengths differ is not read

  def test_model_leads_on_an_end_to_end_plan_only(self):
    def change(m):
      leads = m.init("leadsV3", 2)
      leads[0].prob, leads[0].x, leads[0].y = .9, [31.52], [-.4]
      leads[1].prob, leads[1].x, leads[1].y = .3, [60.], [0.]
    msgs = with_change(drive(), "modelV2", change)
    self.assertEqual(long_on(msgs)["longitudinal"]["modelLeads"], [{"distanceM": 30., "offsetM": -.4}])
    radar = with_change(msgs, "longitudinalPlan", lambda p: setattr(p, "longitudinalPlanSource", "lead0"))
    self.assertIsNone(long_on(radar)["longitudinal"]["modelLeads"])

  def test_battery_temperature_where_the_car_reports_it(self):
    msgs = drive()
    self.assertIsNone(build_frame(msgs)["batteryThermal"])
    warm = with_change(msgs, "carStateBP", lambda c: (setattr(c.hybridBattery, "thermalDataAvailable", True),
                                                      setattr(c.hybridBattery, "packTempC", 21.04),
                                                      setattr(c.hybridBattery, "coolantTempC", 27.5)))
    self.assertEqual(build_frame(warm)["batteryThermal"], {"packC": 21., "coolantC": 27.5})

  def test_route_and_gpu_badge_come_from_what_the_source_holds(self):
    instruction = messaging.new_message("navInstruction")
    nav = instruction.navInstruction
    nav.maneuverModifier, nav.maneuverType, nav.maneuverDistance = "slight left", "turn", 412.6
    nav.timeRemaining, nav.distanceRemaining = 754., -3.
    held = Held()
    self.assertIsNone(build_frame(drive(), held=held)["navigation"])
    held.navigation = instruction.as_reader().navInstruction
    held.egpu = {"level": "good", "text": "61W", "label": "", "fill": .4, "outline": False}
    frame = build_frame(drive(), held=held)
    self.assertEqual(frame["navigation"], {"modifier": "slight left", "type": "turn", "distanceM": 413., "secondsLeft": 754.,
                                           "metersLeft": 0.})
    self.assertEqual(frame["egpu"], held.egpu)
    self.assertEqual((frame["egpuStyle"], frame["egpuIcon"]), ("badge", None))
    held.egpu_style, held.egpu_icon = "icon", {"mode": "loading", "caption": "LOADING"}
    frame = build_frame(drive(), held=held)
    self.assertEqual((frame["egpuStyle"], frame["egpuIcon"]), ("icon", held.egpu_icon))

  def test_openpilot_longitudinal_as_the_comma_ui_decides_it(self):
    from opendbc.car.structs import car

    class Params:
      def __init__(self, cp, alpha=False):
        self.cp, self.alpha = cp, alpha

      def get(self, key):
        return self.cp

      def get_bool(self, key):
        return self.alpha

    def cp(**fields):
      msg = car.CarParams.new_message(**fields)
      return msg.to_bytes()

    self.assertFalse(onroad_frame.openpilot_longitudinal(Params(None)))
    self.assertTrue(onroad_frame.openpilot_longitudinal(Params(cp(openpilotLongitudinalControl=True))))
    self.assertFalse(onroad_frame.openpilot_longitudinal(Params(cp(openpilotLongitudinalControl=False))))
    self.assertTrue(onroad_frame.openpilot_longitudinal(Params(cp(alphaLongitudinalAvailable=True), alpha=True)))
    self.assertFalse(onroad_frame.openpilot_longitudinal(Params(cp(alphaLongitudinalAvailable=True, openpilotLongitudinalControl=True))))

  def test_source_shows_the_route_only_while_it_keeps_coming_and_reads_the_badge(self):
    instruction = messaging.new_message("navInstruction")
    replies = {"navInstruction": [instruction.as_reader(), None]}
    with (patch.object(messaging, "sub_sock", side_effect=lambda service, conflate: service),
          patch.object(messaging, "recv_one_or_none", side_effect=lambda sock: replies.get(sock, [None]).pop(0) if replies.get(sock) else None),
          patch.object(onroad_frame.os.path, "exists", side_effect=lambda path: path == camera.queue_path("navInstruction")),
          patch.object(onroad_frame.egpu_share, "read", return_value={"level": "warn"}) as badge,
          patch.object(onroad_frame.egpu_share, "read_style", return_value="icon"),
          patch.object(onroad_frame.egpu_share, "read_icon", return_value={"mode": "failed"}),
          patch.object(onroad_frame.time, "monotonic", side_effect=[100., 100.5, 104.])):
      source = onroad_frame.OnroadSource()
      source._settings_at = 1e9  # settings already read
      source.settings = {**onroad_frame.DEFAULT_SETTINGS, "navigation": True}
      source.poll()
      self.assertIsNotNone(source.held.navigation)
      self.assertEqual(source.held.egpu, {"level": "warn"})
      self.assertEqual((source.held.egpu_style, source.held.egpu_icon), ("icon", {"mode": "failed"}))
      source.poll()  # the next poll comes too soon
      source.poll()  # four seconds without a navInstruction: no route
      self.assertIsNone(source.held.navigation)
    self.assertEqual(badge.call_count, 2)  # once a second


if __name__ == "__main__":
  unittest.main()
