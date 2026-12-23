"""Render recorded BluePilot driving data on low-bandwidth road video."""
from bisect import bisect_right
from bz2 import BZ2File
from contextlib import contextmanager
from dataclasses import dataclass
from io import BufferedReader
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from zstandard import ZstdDecompressor

from bluepilot.backend.companion import MAX_FULL_LOG_BYTES, display_aspect, full_log
from bluepilot.backend.config import FFPROBE_BINARY
from openpilot.common.transformations.camera import DEVICE_CAMERAS, get_view_frame_from_calib_frame

WIDTH, HEIGHT, FPS = 526, 330, 20  # qcamera encoder output
FRAME_BYTES = WIDTH * HEIGHT * 3
ROAD_SIGNALS = ("extrinsicsCalibration", "modelV2", "carState", "selfdriveState", "radarState")


def _log_data(path):
  with path.open("rb") as source:
    if path.suffix == ".zst":
      reader = BufferedReader(ZstdDecompressor().stream_reader(source))
    elif path.suffix == ".bz2":
      reader = BZ2File(source)
    else:
      reader = source
    with reader:
      data = reader.read(MAX_FULL_LOG_BYTES + 1)
  if len(data) > MAX_FULL_LOG_BYTES:
    raise ValueError("Recording log exceeds the clip export limit")
  return data


@dataclass
class Signal:
  times: list
  values: list

  def at(self, time, max_age):
    index = bisect_right(self.times, time) - 1
    return self.values[index] if index >= 0 and time - self.times[index] <= max_age else None


def _read_recording(path):
  from openpilot.cereal import log

  camera_times = {}
  frame_models = {}
  samples = {kind: [] for kind in ROAD_SIGNALS}
  device, sensor = None, None
  for event in log.Event.read_multiple_bytes(_log_data(path)):
    kind = event.which()
    if kind == "qNarrowRoadEncodeIdx":
      frame = event.qNarrowRoadEncodeIdx
      if frame.timestampSof:
        camera_times[frame.segmentId] = frame.frameId, frame.timestampSof
    elif kind == "initData":
      device = str(event.initData.deviceType)
    elif kind == "narrowRoadCameraState":
      sensor = str(event.narrowRoadCameraState.sensor)
    elif kind in samples and event.valid:
      value = getattr(event, kind)
      timestamp = value.timestampEof if kind == "modelV2" and value.timestampEof else event.logMonoTime
      samples[kind].append((timestamp, value))
      if kind == "modelV2":
        frame_models[value.frameId] = value
  signals = {}
  for kind, rows in samples.items():
    rows.sort(key=lambda sample: sample[0])
    signals[kind] = Signal([time for time, _ in rows], [value for _, value in rows])
  camera = DEVICE_CAMERAS.get((device, sensor))
  if camera is None and sensor in (None, "unknown") and device in ("tici", "tizi"):
    camera = DEVICE_CAMERAS[("tici", "unknown")]
  if camera is None or not camera_times or not signals["modelV2"].times or not signals["extrinsicsCalibration"].times:
    raise ValueError("The recording has no matching camera, model, or calibration data")
  return camera.narrow_road, camera_times, signals, frame_models


def _font(size):
  path = Path(__file__).resolve().parents[2] / "openpilot/selfdrive/assets/fonts/Inter-SemiBold.ttf"
  try:
    return ImageFont.truetype(path, size)
  except OSError:
    return ImageFont.load_default(size=size)


def _project(points, matrix):
  view = points @ matrix[:, :3].T + matrix[:, 3]
  view = view[np.isfinite(view).all(axis=1) & (view[:, 2] > 0.1)]
  return [tuple(point) for point in np.clip(view[:, :2] / view[:, 2:], -2000, 2000)]


def _xyz(line):
  return np.column_stack((line.x, line.y, line.z))


def _calibrated_transform(camera, calibration):
  if calibration is None or str(calibration.calStatus) != "calibrated" or len(calibration.rpyCalib) != 3:
    return None
  height = calibration.height[0] if calibration.height else 1.22
  if not all(map(math.isfinite, [*calibration.rpyCalib, height])):
    return None
  k = np.diag([WIDTH / camera.width, HEIGHT / camera.height, 1]) @ camera.intrinsics
  return k @ get_view_frame_from_calib_frame(*calibration.rpyCalib, height)


def _draw_road(draw, matrix, model, radar, active):
  path = _xyz(model.position)
  path = path[np.isfinite(path).all(axis=1) & (path[:, 0] >= 3) & (path[:, 0] <= 100)]
  if len(path) < 2:
    return False

  lead = radar.leadOne if radar is not None else None
  lead_present = lead is not None and lead.present and 3 <= lead.dRel <= 120 and math.isfinite(lead.yRel)
  drawn = False
  if lead_present:
    visible_path = path[path[:, 0] <= lead.dRel]
  else:
    visible_path = path

  for lane, probability in zip(model.laneLines, model.laneLineProbs, strict=False):
    if probability >= 0.2:
      points = _xyz(lane)
      points = _project(points[(points[:, 0] >= 3) & (points[:, 0] <= 90)], matrix)
      if len(points) > 1:
        draw.line(points, fill=(226, 240, 255, int(200 * min(probability, 1))), width=2)
        drawn = True

  if len(visible_path) >= 2:
    left = _project(visible_path + [0, -0.65, 0], matrix)
    right = _project(visible_path + [0, 0.65, 0], matrix)
    if len(left) > 1 and len(right) > 1:
      outline = (62, 234, 177) if active else (209, 227, 251)
      draw.polygon(left + right[::-1], fill=(*outline, 102))
      draw.line(left, fill=(*outline, 195), width=2)
      draw.line(right, fill=(*outline, 195), width=2)
      drawn = True

  if lead_present:
    z = np.interp(lead.dRel, path[:, 0], path[:, 2])
    marker = _project(np.array([[lead.dRel, -lead.yRel, z]]), matrix)
    if marker:
      x, y = marker[0]
      size = max(5, 14 - lead.dRel / 10)
      draw.polygon([(x, y - size), (x + size, y + size), (x - size, y + size)],
                   fill=(248, 113, 96, 225), outline=(255, 221, 153, 245), width=2)
      drawn = True
  return drawn


def _draw_hud(draw, car, state, metric, fonts):
  large, regular, small = fonts
  if car is not None and math.isfinite(car.vEgo):
    multiplier = 3.6 if metric else 2.236936
    unit = "km/h" if metric else "mph"
    draw.rounded_rectangle((10, 10, 96, 85), 10, fill=(9, 17, 29, 219))
    draw.text((53, 36), str(round(max(0, car.vEgo) * multiplier)), anchor="mm", font=large, fill="white")
    draw.text((53, 64), unit, anchor="mm", font=small, fill=(187, 209, 233))
    if 0 < car.vCruise < 255:
      set_speed = round(car.vCruise * multiplier / 3.6)
      draw.text((106, 24), f"SET {set_speed}", font=small, fill="white", stroke_width=2, stroke_fill="#101726")
  if state is None:
    return
  label = "Assist active" if state.active else "Assist standby" if state.enabled else "Assist off"
  draw.rounded_rectangle((WIDTH - 121, 10, WIDTH - 10, 38), 9, fill=(9, 17, 29, 219))
  draw.text((WIDTH - 65, 24), label, anchor="mm", font=small, fill="#7af1c3" if state.active else "#c0cde0")
  if str(state.alertSize) != "none" and (state.alertText1 or state.alertText2):
    first, second = (" ".join(line.split())[:60] for line in (state.alertText1, state.alertText2))
    color = (137, 32, 36, 232) if str(state.alertStatus) == "critical" else (65, 47, 25, 229)
    draw.rounded_rectangle((12, HEIGHT - 62, WIDTH - 12, HEIGHT - 10), 9, fill=color)
    draw.text((WIDTH / 2, HEIGHT - 44), first or second, anchor="mm", font=regular, fill="white")
    if first and second:
      draw.text((WIDTH / 2, HEIGHT - 24), second, anchor="mm", font=small, fill="white")


def _render_frames(source, destination, start, end, camera, times, signals, frame_models, metric):
  layer = Image.new("RGBA", (WIDTH, HEIGHT))
  draw = ImageDraw.Draw(layer)
  fonts = tuple(_font(size) for size in (37, 16, 13))
  previous_calibration = matrix = None
  written = matched = 0
  for index in range(end):
    raw = source.read(FRAME_BYTES)
    if not raw:
      break
    if len(raw) != FRAME_BYTES:
      raise ValueError("Incomplete recorded frame")
    if index < start:
      continue
    frame = Image.frombytes("RGB", (WIDTH, HEIGHT), raw)
    if (timing := times.get(index)) is not None:
      frame_id, time = timing
      layer.paste(0, (0, 0, WIDTH, HEIGHT))
      state = signals["selfdriveState"].at(time, 350_000_000)
      car = signals["carState"].at(time, 350_000_000)
      calibration = signals["extrinsicsCalibration"].at(time, 2_000_000_000)
      if calibration is not previous_calibration:
        previous_calibration = calibration
        matrix = _calibrated_transform(camera, calibration)
      model = frame_models.get(frame_id)
      if model is None:
        model = signals["modelV2"].at(time, 300_000_000)
      if matrix is not None and model is not None:
        radar = signals["radarState"].at(time, 300_000_000)
        matched += _draw_road(draw, matrix, model, radar, state is not None and state.active)
      _draw_hud(draw, car, state, metric, fonts)
      frame.paste(layer, mask=layer)
    destination.write(frame.tobytes())
    written += 1
  if written != end - start:
    raise ValueError("The camera recording ended before the selected clip range")
  if matched == 0:
    raise ValueError("No matched road geometry in the selected clip range")


@contextmanager
def _video_process(command, **streams):
  with subprocess.Popen(command, **streams) as process:
    try:
      yield process
    finally:
      if process.poll() is None:
        process.kill()


def render_parts(ffmpeg, parts, output, metric, max_bytes, aspect=None):
  if FFPROBE_BINARY is None:
    raise RuntimeError("Clip verification is unavailable")
  common = [ffmpeg, "-nostdin", "-v", "error"]
  pixel_format, frame_bytes = ("rgb24", FRAME_BYTES) if metric is not None else ("yuv420p", WIDTH * HEIGHT * 3 // 2)
  encode = [*common, "-f", "rawvideo", "-pix_fmt", pixel_format, "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "pipe:0",
            "-c:v", "libx264", "-preset", "ultrafast", "-crf", "23", "-pix_fmt", "yuv420p", "-threads", "2",
            *display_aspect(aspect), "-movflags", "+faststart", "-fs", str(max_bytes), str(output)]
  with _video_process(encode, stdin=subprocess.PIPE) as encoder:
    for video, start, end in parts:
      if metric is not None:
        path = full_log(video.parent)
        if path is None:
          raise FileNotFoundError("This recording has no full route log")
        camera, times, signals, frame_models = _read_recording(path)
      decode = [*common, "-threads", "2", "-i", str(video), "-map", "0:v:0", "-frames:v", str(end),
                "-vf", f"scale={WIDTH}:{HEIGHT}", "-fps_mode", "passthrough", "-pix_fmt", pixel_format, "-threads", "1", "-f", "rawvideo", "pipe:1"]
      with _video_process(decode, stdout=subprocess.PIPE) as decoder:
        if metric is None:
          for index in range(end):
            frame = decoder.stdout.read(frame_bytes)
            if len(frame) != frame_bytes:
              raise ValueError("The camera recording ended before the selected clip range")
            if index >= start:
              encoder.stdin.write(frame)
        else:
          _render_frames(decoder.stdout, encoder.stdin, start, end, camera, times, signals, frame_models, metric)
        if (status := decoder.wait()) != 0:
          raise subprocess.CalledProcessError(status, decode)
    encoder.stdin.close()
    if (status := encoder.wait()) != 0:
      raise subprocess.CalledProcessError(status, encode)
  frames = subprocess.check_output([FFPROBE_BINARY, "-v", "error", "-select_streams", "v:0",
                                   "-show_entries", "stream=nb_frames", "-of", "csv=p=0", str(output)], timeout=4)
  if int(frames) != sum(end - start for _, start, end in parts):
    raise ValueError("The exported clip is incomplete")


def render(ffmpeg, video: Path, output: Path, start_tick, end_tick, metric, max_bytes, aspect=None):
  start = (start_tick * FPS + 7) // 8
  end = (end_tick * FPS + 7) // 8
  render_parts(ffmpeg, [(video, start, end)], output, metric, max_bytes, aspect)


def _aspect_argument(value):
  return None if value == "-" else float(value)


if __name__ == "__main__":
  # aspect: the road camera's frame, width over height, or "-" (companion_download.package_clip)
  if sys.argv[1] == "parts":
    _, binary, output, units, limit, aspect, *sources = sys.argv[1:]
    parts = [(Path(path), int(start), int(end)) for path, start, end in zip(sources[::3], sources[1::3], sources[2::3], strict=True)]
    render_parts(binary, parts, Path(output), None if units == "camera" else units == "metric", int(limit), _aspect_argument(aspect))
  else:
    binary, source, target, start, end, units, limit, aspect = sys.argv[1:]
    render(binary, Path(source), Path(target), int(start), int(end), units == "metric", int(limit), _aspect_argument(aspect))
