import json
import math
import unittest
from unittest.mock import patch

from openpilot.cereal import messaging
from bluepilot.system.bluetooth import camera, onroad_frame
from bluepilot.system.bluetooth.onroad_frame import Trip, build_frame, message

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
  state.rightDriverData.faceOrientation = [math.radians(-5), math.radians(12), 0.]
  monitoring_msg, monitoring = struct("driverMonitoringState", isRHD=True)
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
                                  "speedLimitMps", "alert", "laneChange", "roadName"})
    self.assertEqual(frame["frameId"], 1234)
    self.assertEqual(frame["path"]["x"], [0., 10.5, 20.123])
    # Lines stay camera-relative (z down from the camera); the phone lowers them by the calibration height.
    self.assertEqual(frame["lanes"][1], {"line": {"x": [0., 10.5, 20.123], "y": [-.5] * 3, "z": [1.312] * 3}, "prob": .9})
    self.assertEqual([edge["std"] for edge in frame["edges"]], [.4, .5])
    self.assertEqual(frame["leads"], [{"distanceM": 40., "offsetM": -.5, "relSpeedMps": -1.5}])
    self.assertEqual(frame["car"], {"speedMps": 29.5, "steeringDeg": -4.2, "steeringTorque": -.4, "accelMps2": .25,
                                    "latAccelMps2": .841, "leftBlinker": True, "rightBlinker": False, "leftBlindspot": False,
                                    "rightBlindspot": True, "brakeLights": False})
    self.assertEqual(frame["assist"], {"status": "engaged", "experimental": True, "setSpeedKph": 113., "personality": "aggressive",
                                       "lateralMode": "curvature+angle", "confidence": .4})
    self.assertEqual(frame["driver"], {"faceDetected": True, "distracted": False, "awareness": .87, "yawDeg": 12., "pitchDeg": -5.})
    self.assertEqual(frame["hybrid"], {"socPct": 62.5, "demandPct": 31., "evThresholdPct": None, "mode": "EV"})
    self.assertEqual(frame["speedLimitMps"], 29.058)
    self.assertEqual((frame["alert"], frame["laneChange"], frame["roadName"]), (None, None, "Main Street"))

  def test_frame_waits_for_the_model_the_car_and_openpilot(self):
    msgs = drive()
    for service in ("modelV2", "carState", "selfdriveState"):
      self.assertIsNone(build_frame({k: v for k, v in msgs.items() if k != service}))
    only = build_frame({k: msgs[k] for k in ("modelV2", "carState", "selfdriveState")})
    self.assertEqual((only["leads"], only["driver"], only["hybrid"], only["speedLimitMps"], only["roadName"]), ([], None, None, None, None))
    self.assertEqual((only["assist"]["experimental"], only["assist"]["lateralMode"], only["car"]["steeringTorque"]), (False, None, 0.))

  def test_alerts_and_status(self):
    msgs = drive()

    def alert(**fields):
      return build_frame(with_change(msgs, "selfdriveState", lambda s: [setattr(s, k, v) for k, v in fields.items()]))

    self.assertIsNone(alert(alertSize="mid", alertText1="", alertText2="")["alert"])
    self.assertIsNone(alert(alertSize="none", alertText1="Hidden")["alert"])
    frame = alert(alertSize="full", alertText1="TAKE CONTROL IMMEDIATELY", alertText2="Stock AEB", alertStatus="critical")
    self.assertEqual(frame["alert"], {"title": "TAKE CONTROL IMMEDIATELY", "detail": "Stock AEB", "status": "critical", "size": "full"})
    self.assertEqual(frame["assist"]["status"], "critical")
    frame = alert(alertSize="small", alertText1="Pay Attention", alertStatus="userPrompt")
    self.assertEqual((frame["alert"]["status"], frame["assist"]["status"]), ("prompt", "warning"))
    self.assertEqual(alert(alertSize="small", alertText1="Steer", alertStatus="normal")["alert"]["status"], "normal")
    self.assertEqual(alert(state="overriding")["assist"]["status"], "override")
    self.assertEqual(alert(enabled=False, alertSize="mid", alertText1="x", alertStatus="critical")["assist"]["status"], "disengaged")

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
    self.assertEqual([lead["distanceM"] for lead in far["leads"]], [40., 70.])
    self.assertFalse(build_frame(with_change(msgs, "longitudinalPlan",
                                             lambda p: setattr(p, "longitudinalPlanSource", "lead0")))["assist"]["experimental"])
    changing = with_change(msgs, "modelV2", lambda m: (setattr(m.meta, "laneChangeState", "laneChangeStarting"),
                                                       setattr(m.meta, "laneChangeDirection", "right")))
    self.assertEqual(build_frame(changing)["laneChange"], "right")
    output = with_change(msgs, "carOutput", lambda c: setattr(c.actuatorsOutput, "torque", -3.))
    self.assertEqual(build_frame(output)["car"]["steeringTorque"], 1.)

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

  def is_open(self):
    return self.open

  def send(self, text):
    self.sent.append(json.loads(text))
    return self.accept


class FakeSource:
  def __init__(self):
    self.camera_time = None

  def poll(self):
    return self.camera_time

  def message(self, rtp):
    return {"v": 1, "rtp": rtp}


class TestOnroadSender(unittest.TestCase):
  def test_sends_each_new_model_frame_with_its_video_frames_rtp_time(self):
    channel, source = FakeChannel(), FakeSource()
    sender = camera.OnroadSender(channel, source)
    sender.tick(None, 7, 90_000)
    self.assertEqual(channel.sent, [])
    source.camera_time = 2_000_000_000
    sender.tick(None, 7, 90_000)
    sender.tick(1_000_000_000, 0xFFFFFFFF, 90_000)
    self.assertEqual(channel.sent, [{"v": 1, "rtp": None}, {"v": 1, "rtp": 89_999}])
    channel.open = False
    sender.tick(1_000_000_000, 7, 90_000)
    self.assertEqual(len(channel.sent), 2)

  def test_backs_off_while_the_phone_is_not_keeping_up(self):
    channel, source = FakeChannel(accept=False), FakeSource()
    source.camera_time = 1
    sender = camera.OnroadSender(channel, source)
    for _ in range(10):
      sender.tick(0, 0, 90_000)
    self.assertEqual(len(channel.sent), camera.MAX_OVERLAY_QUEUED)
    channel.accept = True
    with patch.object(camera.time, "monotonic", return_value=camera.time.monotonic() + camera.OVERLAY_RETRY_SECONDS):
      sender.tick(0, 0, 90_000)
      sender.tick(0, 0, 90_000)
    self.assertEqual((len(channel.sent), sender.queued), (camera.MAX_OVERLAY_QUEUED + 2, 0))

  def test_a_data_fault_stops_the_data_and_never_raises(self):
    channel, source = FakeChannel(), FakeSource()
    source.camera_time = 1
    channel.send = lambda _text: (_ for _ in ()).throw(RuntimeError("DataChannel is closed"))
    sender = camera.OnroadSender(channel, source)
    with patch("sys.stderr"):
      sender.tick(0, 0, 90_000)
    self.assertTrue(sender.stopped)
    source.poll = lambda: self.fail("polled after stopping")
    sender.tick(0, 0, 90_000)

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


if __name__ == "__main__":
  unittest.main()
