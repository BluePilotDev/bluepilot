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
        time, path, left, right = telemetry["scene"][0]
        self.assertEqual(time, 0.5)
        self.assertEqual(path[:2], [5, 10])  # 0.2 m/s * 0.25 s at 5 m, * 0.5 s at 10 m, in cm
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

    def test_a_model_without_a_path_draws_nothing(self):
        begin, sentinel = message("sentinel", 1000)
        sentinel.type = "startOfSegment"
        model, _ = message("drivingModelData", 1200)
        end, sentinel = message("sentinel", 2000)
        sentinel.type = "endOfSegment"
        self.assertEqual(self.telemetry([begin, model, end])["scene"], [])


if __name__ == "__main__":
    unittest.main()
