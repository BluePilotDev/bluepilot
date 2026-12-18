from pathlib import Path
import tempfile
import unittest

from zstandard import ZstdCompressor

from bluepilot.backend import companion
from openpilot.cereal import log


def message(kind, offset_ms, valid=True):
    event = log.Event.new_message(logMonoTime=offset_ms * 1_000_000, valid=valid)
    return event, event.init(kind)


class TestRecordedRouteScene(unittest.TestCase):
    def telemetry(self, messages):
        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)
            (clip / "qlog.zst").write_bytes(ZstdCompressor().compress(b"".join(event.to_bytes() for event in messages)))
            return companion.clip_telemetry(clip, "lq")

    def test_playback_road_follows_the_model_path_and_radar_lead(self):
        begin, sentinel = message("sentinel", 1000)
        sentinel.type = "startOfSegment"
        model, data = message("drivingModelData", 1500)
        # 20 m/s straight ahead, drifting right 0.2 m per second; lane lines 1.8 m either side at the car.
        data.path.xCoefficients = [0.0, 20.0]
        data.path.yCoefficients = [0.0, 0.2]
        data.path.zCoefficients = [0.0, -0.2]  # climbing 0.2 m per second (z points down)
        data.laneLineMeta.leftY, data.laneLineMeta.leftProb = -1.8, .9
        data.laneLineMeta.rightY, data.laneLineMeta.rightProb = 1.8, .2  # too unsure to draw
        lead, radar = message("radarState", 1600)
        radar.leadOne.present, radar.leadOne.dRel, radar.leadOne.yRel = True, 32.5, 0.4
        gone, _ = message("radarState", 1850)
        still_gone, _ = message("radarState", 2100)
        end, sentinel = message("sentinel", 3000)
        sentinel.type = "endOfSegment"

        telemetry = self.telemetry([begin, model, lead, gone, still_gone, end])
        self.assertEqual(len(telemetry["scene"]), 1)
        time, path, left, right, heights = telemetry["scene"][0]
        self.assertEqual(time, 0.5)
        self.assertEqual(path[:2], [5, 10])  # 0.2 m/s * 0.25 s at 5 m, * 0.5 s at 10 m, in cm
        self.assertEqual(heights[:2], [-5, -10])  # -0.2 m/s * 0.25 s at 5 m, * 0.5 s at 10 m, in cm
        self.assertEqual(left[:2], [-175, -170])
        self.assertIsNone(right)
        # The lead, its loss, and no repeat of the empty road.
        self.assertEqual(telemetry["leads"], [[0.6, [32.5, -0.4]], [0.85, None]])

    def test_the_hud_samples_the_wheel_set_speed_limit_and_driver_monitoring_at_4hz(self):
        begin, sentinel = message("sentinel", 1000)
        sentinel.type = "startOfSegment"
        plan, data = message("longitudinalPlanSP", 1050)
        resolver = data.speedLimit.resolver
        resolver.speedLimit, resolver.speedLimitValid = 24.587, True
        dm, state = message("driverMonitoringState", 1060)
        state.activePolicy = "vision"
        state.visionPolicyState.faceDetected, state.visionPolicyState.awarenessPercent = True, 87
        state.visionPolicyState.pose.yaw, state.visionPolicyState.pose.pitch = -0.2, 0.05
        cars = []
        for offset in range(1100, 1700, 100):  # carState at 10 Hz in a qlog
            car, data = message("carState", offset)
            data.steeringAngleDeg, data.vCruiseCluster = offset / 100, 105 if offset < 1500 else 255
            cars.append(car)
        end, sentinel = message("sentinel", 2000)
        sentinel.type = "endOfSegment"

        hud = self.telemetry([begin, plan, dm, *cars, end])["hud"]
        self.assertEqual([row[0] for row in hud], [0.1, 0.4])  # 0.25 s apart at most, at the next carState
        self.assertEqual(hud[0], [0.1, 11.0, 105, 24.59, [1, 1, 0, 87, 11, 9]])

    def test_a_path_without_heights_sends_none_for_them(self):
        begin, sentinel = message("sentinel", 1000)
        sentinel.type = "startOfSegment"
        model, data = message("drivingModelData", 1200)
        data.path.xCoefficients, data.path.yCoefficients = [0.0, 20.0], [0.0, 0.0]
        end, sentinel = message("sentinel", 2000)
        sentinel.type = "endOfSegment"
        self.assertIsNone(self.telemetry([begin, model, end])["scene"][0][4])

    def road_projection(self, calibrated=True):
        begin, sentinel = message("sentinel", 1000)
        sentinel.type = "startOfSegment"
        init, data = message("initData", 900)
        data.deviceType = "tizi"
        camera, state = message("narrowRoadCameraState", 1100)
        state.sensor = "ox03c10"
        calibration, value = message("extrinsicsCalibration", 1200)
        value.calStatus = "calibrated" if calibrated else "uncalibrated"
        value.rpyCalib, value.height = [0.0, 0.0, 0.0], [1.2]
        end, sentinel = message("sentinel", 2000)
        sentinel.type = "endOfSegment"
        return self.telemetry([init, begin, camera, calibration, end])["roadProjection"]

    def test_the_road_cameras_shape_comes_with_the_telemetry(self):
        from bluepilot.backend import companion
        self.assertEqual(companion._road_aspect("tizi", "ox03c10"), round(1928 / 1208, 4))
        self.assertEqual(companion._road_aspect("mici", "os04c10"), round(1344 / 760, 4))  # the comma four
        self.assertEqual(companion._road_aspect("tici", None), round(1928 / 1208, 4))
        self.assertIsNone(companion._road_aspect("mici", "unknown"))

    def test_the_road_projection_puts_the_road_ahead_below_the_frame_centre(self):
        matrix = self.road_projection()

        def image(x, y, z):
            u, v, w = (sum(row[k] * value for k, value in enumerate((x, y, z, 1))) for row in matrix)
            return u / w, v / w

        # Level calibration, camera 1.2 m up, 2648 px focal length on a 1928 x 1208 frame: 10 m ahead on the road
        # sits mid-frame across and 2648 * 0.12 px below the centre; 1 m right of it moves 2648 * 0.1 px right.
        u, v = image(10, 0, 0)
        self.assertAlmostEqual(u, .5, places=4)
        self.assertAlmostEqual(v, .5 + 2648 * .12 / 1208, places=4)
        self.assertAlmostEqual(image(10, 1, 0)[0], .5 + 2648 * .1 / 1928, places=4)

    def test_no_road_projection_before_calibration(self):
        self.assertIsNone(self.road_projection(calibrated=False))

    def test_a_model_without_a_path_draws_nothing(self):
        begin, sentinel = message("sentinel", 1000)
        sentinel.type = "startOfSegment"
        model, _ = message("drivingModelData", 1200)
        end, sentinel = message("sentinel", 2000)
        sentinel.type = "endOfSegment"
        self.assertEqual(self.telemetry([begin, model, end])["scene"], [])


if __name__ == "__main__":
    unittest.main()


class TestRecordedSteering(unittest.TestCase):
    def test_points_carry_driver_torque_and_actual_and_desired_curvature(self):
        begin, sentinel = message("sentinel", 1000)
        sentinel.type = "startOfSegment"
        car, state = message("carState", 1100)
        state.vEgo = 20.0
        state.steeringTorque = 1.234
        controls, values = message("controlsState", 1150)
        values.curvature = 0.0012345
        values.desiredCurvature = -0.002
        bad, broken = message("controlsState", 2100, valid=False)
        broken.curvature = 0.01
        wild, outlier = message("controlsState", 3100)
        outlier.curvature = 2.0
        outlier.desiredCurvature = float("nan")
        end, sentinel = message("sentinel", 4000)
        sentinel.type = "endOfSegment"
        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)
            (clip / "qlog.zst").write_bytes(ZstdCompressor().compress(
                b"".join(event.to_bytes() for event in [begin, car, controls, bad, wild, end])))
            points = companion.clip_telemetry(clip, "lq")["points"]
        first = points[0]
        self.assertEqual(first["torque"], 1.23)
        self.assertEqual(first["curvature"], 0.00123)
        self.assertEqual(first["desiredCurvature"], -0.002)
        self.assertFalse(any("curvature" in point or "desiredCurvature" in point for point in points[1:]), points)
