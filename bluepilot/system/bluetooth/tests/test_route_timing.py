from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from zstandard import ZstdCompressor

from bluepilot.backend import companion
from openpilot.cereal import log


class TestRecordedRouteClock(unittest.TestCase):
    def test_camera_clock_excludes_copied_route_init_and_keeps_bookmarks(self):
        def message(kind, offset_ms):
            event = log.Event.new_message(logMonoTime=offset_ms * 1_000_000, valid=True)
            return event, event.init(kind)

        init, _ = message("initData", 1000)
        begin, sentinel = message("sentinel", 182_000)
        sentinel.type = "startOfSegment"
        camera = []
        for offset in (182_200, 182_250, 187_650):
            frame, meta = message("qNarrowRoadEncodeIdx", offset + 15)
            meta.timestampSof = offset * 1_000_000
            meta.segmentId = (offset - 182_200) // 50
            camera.append(frame)
        other, meta = message("cabinEncodeIdx", 182_240)
        meta.timestampSof = 182_232_000_000
        pin, _ = message("userBookmark", 184_500)
        car, state = message("carState", 184_430)
        state.vEgo = 15.0
        end, sentinel = message("sentinel", 187_844)
        sentinel.type = "endOfRoute"

        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)
            path = clip / "qlog.zst"
            messages = [init, begin, *camera, other, car, pin, end]
            path.write_bytes(ZstdCompressor().compress(b"".join(event.to_bytes() for event in messages)))
            with patch.object(companion, "_read_clip", wraps=companion._read_clip) as reader:
                timing = companion.clip_timing(clip, ["lq", "driver"])
                telemetry = companion.clip_telemetry(clip, "lq")
                cabin = companion.clip_telemetry(clip, "driver")
            args = [call.args for call in reader.call_args_list]
            self.assertEqual(args, [args[0]] * 3)
            self.assertEqual(timing["startMs"], 182_200)
            self.assertEqual(timing["endMs"], 187_700)
            self.assertEqual(timing["roadFrames"], 110)
            self.assertEqual(timing["cameras"]["driver"], [182_232, 187_844])
            self.assertEqual(telemetry["startMs"], 182_200)
            self.assertEqual(telemetry["duration"], 5.5)
            self.assertEqual(telemetry["points"][0]["time"], 2.23)
            self.assertEqual(timing["events"], [{"time": 2.3, "name": "Driver bookmark", "kind": "tag"}])
            self.assertEqual(cabin["events"][0]["time"], 2.268)

    def test_missing_or_corrupt_qlog_does_not_supply_a_false_timestamp(self):
        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)
            self.assertEqual(companion.clip_timing(clip, ["lq"]), {})
            (clip / "qlog.zst").write_bytes(b"invalid")
            self.assertEqual(companion.clip_timing(clip, ["lq"]), {})

    def test_activity_preserves_subsecond_inputs_and_stops_during_missing_samples(self):
        def message(kind, ms, valid=True):
            event = log.Event.new_message(logMonoTime=ms * 1_000_000, valid=valid)
            return event, event.init(kind)

        def car(ms, brake=False, blinker=False, valid=True):
            event, state = message("carState", ms, valid)
            state.brakePressed = brake
            state.leftBlinker = blinker
            return event

        road, camera = message("qNarrowRoadEncodeIdx", 2100)
        camera.timestampSof = 2_100_000_000
        assist, drive = message("selfdriveState", 2175)
        drive.active = True
        end, marker = message("sentinel", 4000)
        marker.type = "endOfSegment"
        events = [car(2075), road, assist, car(2200, brake=True), car(2300, blinker=True),
                  car(2400, blinker=True), car(2700, valid=False), car(3200), end]
        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)
            (clip / "qlog.zst").write_bytes(ZstdCompressor().compress(b"".join(event.to_bytes() for event in events)))
            telemetry = companion.clip_telemetry(clip, "lq")
        self.assertEqual([point["time"] for point in telemetry["points"]], [1.1])
        self.assertEqual(telemetry["activity"], {
            "driver": [[0, 0], [0.1, 1], [0.2, 8], [0.9, None], [1.1, 0], [1.7, None]],
            "assist": [[0, None], [0.075, 1], [0.675, None]],
        })

    def test_activity_bounds_transition_history_and_expires_the_last_value(self):
        track = companion.RecordedActivity()
        step = 100_000_000
        for index in range(companion.MAX_ACTIVITY_CHANGES * 2):
            track.observe(index * step, index % 2)
        end = companion.MAX_ACTIVITY_CHANGES * 2 * step
        changes = track.clip(0, end)
        self.assertEqual(len(changes), companion.MAX_ACTIVITY_CHANGES + 1)
        self.assertEqual(changes[-1], [(track.last + companion.ACTIVITY_GAP_NS) / companion.NANOSECONDS, None])

    def test_log_statistics_use_only_observed_intervals_inside_the_recording(self):
        def sample(kind, ms, field, value, valid=True):
            event = log.Event.new_message(logMonoTime=ms * 1_000_000, valid=valid)
            data = event.init(kind)
            setattr(data.meta if kind == "drivingModelData" else data, field, value)
            return event

        start = sample("sentinel", 975, "type", "startOfSegment")
        end = sample("sentinel", 3800, "type", "endOfSegment")
        speeds = [sample("carState", ms, "vEgo", speed, valid=ms != 1200) for ms, speed in
                  ((900, 150), (1000, 10), (1100, 20), (1200, 120), (1300, 40), (1500, 30),
                   (3500, 20), (3600, 30), (3900, 110))]
        assist = [sample("selfdriveState", ms, "active", active, valid=ms != 1250) for ms, active in
                  ((1000, True), (1200, False), (1250, False), (1300, True), (1350, True), (2100, False), (2200, False))]
        lane = [sample("drivingModelData", ms, "laneChangeState", "laneChange" + state) for ms, state in
                ((1500, "Starting"), (1900, "Finishing"), (1950, "Finishing"), (2400, "Starting"), (3500, "Finishing"))]
        warnings = []
        for ms in (1810, 1900, 2100):
            event = log.Event.new_message(logMonoTime=ms * 1_000_000, valid=ms != 1810)
            message = event.init("onroadEvents", 1)
            message[0].name = "steerUnavailable"
            message[0].warning = True
            warnings.append(event)
        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)
            (clip / "qlog.zst").write_bytes(ZstdCompressor().compress(
                b"".join(event.to_bytes() for event in [start, end, *speeds, *assist, *lane, *warnings])))
            metrics = companion.clip_timing(clip, [])["metrics"]
        self.assertEqual(metrics, {
            "speed": {"seconds": 0.4, "meters": 11, "topMps": 40},
            "assist": {"seconds": 0.35, "engaged": 0.25, "disengagements": 1},
            "laneChanges": 1, "alerts": 1, "stops": 0,
        })

    def test_lane_changes_and_stops_are_their_own_events_and_not_alerts(self):
        def event_at(kind, ms):
            event = log.Event.new_message(logMonoTime=ms * 1_000_000, valid=True)
            return event, event.init(kind)

        messages = []
        for ms, state, direction in ((1000, "preLaneChange", "left"),     # starts in a wait: the previous clip's
                                     (2000, "off", "none"),
                                     (3000, "preLaneChange", "right"),    # blind spot, then the change goes ahead
                                     (5000, "laneChangeStarting", "right"), (8000, "laneChangeFinishing", "right"),
                                     (9000, "off", "none"),
                                     (10000, "preLaneChange", "left"), (11000, "laneChangeStarting", "left"),
                                     (12000, "off", "none")):              # given up before reaching the lane
            event, model = event_at("drivingModelData", ms)
            model.meta.laneChangeState = state
            model.meta.laneChangeDirection = direction
            messages.append(event)
        for ms, names in ((3500, ["preLaneChangeRight", "laneChangeBlocked"]), (3600, ["preLaneChangeRight"]),
                          (3700, ["preLaneChangeRight", "laneChangeBlocked"]), (5000, ["laneChange", "steerSaturated"])):
            event = log.Event.new_message(logMonoTime=ms * 1_000_000, valid=True)
            warnings = event.init("onroadEvents", len(names))
            for warning, name in zip(warnings, names, strict=True):
                warning.name = name
                warning.warning = True
            messages.append(event)
        # stopped at the start (the previous clip's stop), moving, a 1 s pause (too short), a 12 s stop, a stop at the end
        for ms, speed in ((500, 0), (1500, 0), (2000, 5), (4000, .1), (5000, 3), (13000, 0), (25000, 4), (28000, 0),
                          (31500, 0)):
            event, car = event_at("carState", ms)
            car.vEgo = speed
            messages.append(event)
        with tempfile.TemporaryDirectory() as directory:
            clip = Path(directory)
            (clip / "qlog.zst").write_bytes(ZstdCompressor().compress(b"".join(event.to_bytes() for event in messages)))
            timing = companion.clip_timing(clip, [])
        self.assertEqual([event for event in timing["events"] if event["kind"] != "stop"], [
            {"time": 3.0, "name": "Lane change right blocked", "kind": "laneChange", "detail": "Vehicle in the blind spot"},
            {"time": 4.5, "name": "Lane change right", "kind": "laneChange", "detail": "Completed"},
            {"time": 4.5, "name": "steerSaturated", "kind": "alert"},
            {"time": 10.5, "name": "Lane change left", "kind": "laneChange", "detail": "Canceled before reaching the lane"},
        ])
        self.assertEqual([event for event in timing["events"] if event["kind"] == "stop"], [
            {"time": 12.5, "name": "Stopped", "kind": "stop", "detail": "for 12 s"},
            {"time": 27.5, "name": "Stopped", "kind": "stop", "detail": "4 s, still stopped when the clip ends"},
        ])
        self.assertEqual((timing["metrics"]["alerts"], timing["metrics"]["stops"]), (1, 2))  # the lane-change warnings aren't alerts
