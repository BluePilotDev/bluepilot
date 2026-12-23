from io import BytesIO
from pathlib import Path
import subprocess
import tempfile
import unittest

import numpy as np
from zstandard import ZstdCompressor

from bluepilot.backend import companion_overlay as overlay
from bluepilot.backend.config import FFMPEG_BINARY, FFPROBE_BINARY
from openpilot.cereal import log


class TestRecordedDrivingOverlay(unittest.TestCase):
  def test_one_encoded_video_preserves_both_sides_of_a_segment_cut(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      first, second = root / "first.ts", root / "second.ts"
      pixels = overlay.WIDTH * overlay.HEIGHT
      for luma, target in ((38, first), (200, second)):
        frame = bytes([luma]) * pixels + bytes([128]) * (pixels // 2)
        subprocess.run([FFMPEG_BINARY, "-v", "error", "-f", "rawvideo", "-pix_fmt", "yuv420p", "-s",
                        f"{overlay.WIDTH}x{overlay.HEIGHT}", "-r", "20", "-i", "pipe:0",
                        "-c:v", "libx264", "-preset", "ultrafast", "-threads", "1", str(target)],
                       input=frame * 10, timeout=5, check=True)
      output = root / "joined.mp4"
      overlay.render_parts(FFMPEG_BINARY, [(first, 4, 10), (second, 0, 6)], output, None, 2 * 1024 * 1024)
      frames = subprocess.check_output([FFMPEG_BINARY, "-v", "error", "-i", str(output), "-pix_fmt", "yuv420p",
                                        "-f", "rawvideo", "-threads", "1", "pipe:1"], timeout=5)
    frame_bytes = pixels * 3 // 2
    self.assertEqual(len(frames), frame_bytes * 12)
    self.assertLess(frames[5 * frame_bytes], 50)
    self.assertGreater(frames[6 * frame_bytes], 190)

  def test_a_comma_fours_clip_plays_at_its_cameras_shape(self):
    from bluepilot.backend.companion import display_aspect
    self.assertEqual(display_aspect(round(1928 / 1208, 4)), [])  # a 3X's clip is already its camera's shape
    self.assertEqual(display_aspect(None), [])
    self.assertEqual(display_aspect(1344 / 760), ["-aspect", "1.7684"])
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      source = root / "four.ts"
      pixels = overlay.WIDTH * overlay.HEIGHT
      subprocess.run([FFMPEG_BINARY, "-v", "error", "-f", "rawvideo", "-pix_fmt", "yuv420p", "-s",
                      f"{overlay.WIDTH}x{overlay.HEIGHT}", "-r", "20", "-i", "pipe:0",
                      "-c:v", "libx264", "-preset", "ultrafast", "-threads", "1", str(source)],
                     input=(bytes([90]) * pixels + bytes([128]) * (pixels // 2)) * 4, timeout=5, check=True)
      output = root / "four.mp4"
      overlay.render_parts(FFMPEG_BINARY, [(source, 0, 4)], output, None, 2 * 1024 * 1024, 1344 / 760)
      shape = subprocess.check_output([FFPROBE_BINARY, "-v", "error", "-select_streams", "v:0", "-show_entries",
                                       "stream=width,height,display_aspect_ratio", "-of", "csv=p=0", str(output)], timeout=5)
    width, height, aspect = shape.decode().strip().split(",")
    self.assertEqual((int(width), int(height)), (overlay.WIDTH, overlay.HEIGHT))  # the same pixels, drawn wider
    numerator, denominator = map(int, aspect.split(":"))
    self.assertAlmostEqual(numerator / denominator, 1344 / 760, places=2)

  def test_geometry_uses_the_matching_camera_frame_and_stale_data_disappears(self):
    start = 1_000_000_000

    def event(kind, timestamp=start):
      value = log.Event.new_message(valid=True, logMonoTime=timestamp)
      value.init(kind)
      return value

    device = event("initData")
    device.initData.deviceType = "tizi"
    calibration = event("extrinsicsCalibration")
    calibration.extrinsicsCalibration.calStatus = "calibrated"
    calibration.extrinsicsCalibration.rpyCalib = [0., 0., 0.]
    calibration.extrinsicsCalibration.height = [1.22]
    first = event("qNarrowRoadEncodeIdx")
    first.qNarrowRoadEncodeIdx.frameId = 10
    first.qNarrowRoadEncodeIdx.segmentId = 0
    first.qNarrowRoadEncodeIdx.timestampSof = start
    second = event("qNarrowRoadEncodeIdx", start + 800_000_000)
    second.qNarrowRoadEncodeIdx.frameId = 11
    second.qNarrowRoadEncodeIdx.segmentId = 1
    second.qNarrowRoadEncodeIdx.timestampSof = start + 800_000_000
    model = event("modelV2", start + 20_000_000)
    model.modelV2.frameId = 10
    model.modelV2.timestampEof = start + 10_000_000
    model.modelV2.position.x = [5., 10., 25., 45.]
    model.modelV2.position.y = [0.] * 4
    model.modelV2.position.z = [0.] * 4
    car = event("carState")
    car.carState.vEgo = 21.5
    state = event("selfdriveState")
    state.selfdriveState.active = True
    state.selfdriveState.alertSize = "small"
    state.selfdriveState.alertStatus = "critical"
    state.selfdriveState.alertText1 = "Recorded test alert"

    with tempfile.TemporaryDirectory() as directory:
      path = Path(directory) / "rlog.zst"
      path.write_bytes(ZstdCompressor().compress(b"".join(msg.to_bytes() for msg in (device, first, calibration, car, state, model, second))))
      camera, times, signals, models = overlay._read_recording(path)

    raw = bytes(overlay.FRAME_BYTES)
    output = BytesIO()
    overlay._render_frames(BytesIO(raw * 2), output, 0, 2, camera, times, signals, models, True)
    rendered = output.getvalue()
    first_frame = np.frombuffer(rendered[:overlay.FRAME_BYTES], dtype=np.uint8).reshape((overlay.HEIGHT, overlay.WIDTH, 3))
    self.assertGreater(int(first_frame[217, overlay.WIDTH // 2, 1]), 60)
    self.assertGreater(int(first_frame[304, 25, 0]), 80)
    self.assertEqual(rendered[overlay.FRAME_BYTES:], raw)

    with self.assertRaisesRegex(ValueError, "No matched road geometry"):
      overlay._render_frames(BytesIO(raw * 2), BytesIO(), 1, 2, camera, times, signals, models, True)
