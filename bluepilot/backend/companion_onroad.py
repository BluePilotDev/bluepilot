"""Render the comma's own onroad screen over a recorded drive, for the Companion app's log playback.

Runs as its own process while parked: `python -m bluepilot.backend.companion_onroad FFMPEG OUTPUT CAMERA SEGMENT:START:END...`,
with each segment's directory and its start and end frame at 20 Hz. The drive's log is replayed into the UI state
frame by frame and its road camera into a private camera stream, and the comma's own BluePilot road view is drawn
offscreen: the comma 3X's at half size, the comma four's at its screen's own size (the phone scales it up). Everything
runs under a private openpilot prefix, with a copy of the comma's settings so units and display choices match the car.
"""
from contextlib import contextmanager
import importlib
import os
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

# The UI state's device loop sets the screen as the replayed drive would have it; offscreen, those calls would reach the
# parked comma's own screen and leave it at the drive's brightness after the export
SCREEN_CALLS = ("set_screen_brightness", "set_display_power")

FRAME_RATE = 20
BITRATE = "1800k"  # a full minute stays under the 16 MiB download limit
CAMERAS = {"front": "fcamera.hevc", "lq": "qcamera.ts"}


@dataclass(frozen=True)
class Screen:
  """The road view a comma draws, and how: its module and class, the size it is encoded at (its screen, scaled by the
  environment's SCALE) and the UI's environment."""
  module: str
  view: str
  width: int
  height: int
  environment: dict[str, str]


SCREENS = {
  "tizi": Screen("openpilot.selfdrive.ui.bp.onroad.augmented_road_view_bp", "AugmentedRoadViewBP", 1080, 540,
                 {"BIG": "1", "SCALE": "0.5"}),
  "mici": Screen("openpilot.selfdrive.ui.bp.mici.onroad.augmented_road_view_bp", "MiciAugmentedRoadViewBP", 536, 240,
                 {"SCALE": "1"}),
}


def screen_for(device_type: str) -> Screen:
  """The drive is drawn as the comma that recorded it shows it, which is this comma: a comma four's road view on a comma
  four, the 3X's on anything else."""
  return SCREENS.get(device_type, SCREENS["tizi"])


def parse_parts(arguments):
  parts = []
  for argument in arguments:
    path, start, end = argument.rsplit(":", 2)
    first, last = int(start), int(end)
    if not 0 <= first < last <= 60 * FRAME_RATE:
      raise ValueError("Invalid segment range")
    parts.append((Path(path), first, last))
  if not parts:
    raise ValueError("No segments to render")
  return parts


def _copy_settings(source: Path):
  from openpilot.common.params import Params

  target = Path(Params().get_param_path())
  for item in source.iterdir():
    if item.is_file() and item.stat().st_size <= 64 * 1024:
      shutil.copy2(item, target / item.name)


def _size(ffprobe, video):
  output = subprocess.check_output([ffprobe, "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=width,height",
                                    "-of", "csv=p=0", str(video)], text=True)
  # the first line: ffprobe lists a qcamera.ts stream once for each MPEG-TS program it is in
  width, height = (int(value) for value in output.strip().splitlines()[0].split(",")[:2])
  return width, height


def _frames(ffmpeg, parts, camera):
  """Each part's frames in order, decoded one at a time from an ffmpeg pipe so no group of pictures is held whole."""
  ffprobe = str(Path(ffmpeg).with_name("ffprobe"))
  for path, start, end in parts:
    video = path / CAMERAS[camera]
    width, height = _size(ffprobe, video)
    size = width * height * 3 // 2
    decoder = subprocess.Popen([ffmpeg, "-nostdin", "-v", "error", "-i", str(video), "-f", "rawvideo", "-pix_fmt", "nv12", "-"],
                               stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    assert decoder.stdout is not None
    try:
      for index in range(end):
        frame = decoder.stdout.read(size)
        if len(frame) != size:
          break
        if index >= start:
          yield width, height, frame
    finally:
      decoder.kill()
      decoder.wait()


def _messages(parts):
  from openpilot.tools.clip.run import _parse_and_chunk_segment

  for path, start, end in parts:
    log = next((path / name for name in ("rlog.zst", "rlog", "rlog.bz2") if (path / name).is_file()), None)
    if log is None:
      raise FileNotFoundError("This drive part has no full log")
    chunks = _parse_and_chunk_segment((log.read_bytes(), FRAME_RATE))[start:end]
    yield from chunks
    yield from [{}] * (end - start - len(chunks))


def render(ffmpeg: str, output: Path, camera: str, parts, device_type: str | None = None) -> None:
  if device_type is None:
    from openpilot.common.hardware import HARDWARE
    device_type = HARDWARE.get_device_type()
  screen = screen_for(device_type)
  # the UI reads its layout (BIG) and scale at import
  os.environ.pop("BIG", None)
  os.environ.update({"OFFSCREEN": "1", **screen.environment})
  os.environ.pop("RECORD", None)
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix

  settings = Path(Params().get_param_path())
  with OpenpilotPrefix(), _screen_untouched():
    _copy_settings(settings)
    _render(ffmpeg, output, camera, parts, screen)


@contextmanager
def _screen_untouched():
  """The comma's screen keeps its brightness and power while the drive is drawn offscreen."""
  from openpilot.common.hardware import HARDWARE

  saved = {name: getattr(HARDWARE, name) for name in SCREEN_CALLS if hasattr(HARDWARE, name)}
  for name in saved:
    setattr(HARDWARE, name, lambda *_args, **_kwargs: None)
  try:
    yield
  finally:
    for name, call in saved.items():
      setattr(HARDWARE, name, call)


def _render(ffmpeg, output, camera, parts, screen: Screen):
  import raylib_nb as rl
  from msgq.visionipc import VisionIpcServer
  from openpilot.cereal.visionipc import VisionStreamType
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app
  from openpilot.tools.clip.run import patch_submaster

  chunks = list(_messages(parts))
  frames = _frames(ffmpeg, parts, camera)
  width, height, first = next(frames)

  vipc = VisionIpcServer("camerad")
  vipc.create_buffers(VisionStreamType.VISION_STREAM_NARROW_ROAD, 4, width, height)
  vipc.start_listener()
  patch_submaster(chunks, ui_state)
  rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
  gui_app.init_window("Companion onroad", fps=FRAME_RATE)
  view = getattr(importlib.import_module(screen.module), screen.view)()
  view.set_rect(rl.Rectangle(0, 0, gui_app.width, gui_app.height))
  width_out, height_out = screen.width, screen.height

  encoder = subprocess.Popen([
    ffmpeg, "-nostdin", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{width_out}x{height_out}",
    "-r", str(FRAME_RATE), "-i", "pipe:0", "-vf", "vflip,format=yuv420p", "-c:v", "libx264", "-preset", "veryfast",
    "-b:v", BITRATE, "-maxrate", BITRATE, "-bufsize", BITRATE, "-movflags", "+faststart", "-y", "-f", "mp4", str(output),
  ], stdin=subprocess.PIPE)
  assert encoder.stdin is not None
  try:
    frame = first
    index = 0
    for should_render, _, _ in gui_app.render():
      if index >= len(chunks):
        break
      vipc.send(VisionStreamType.VISION_STREAM_NARROW_ROAD, frame, index, index * 50_000_000, index * 50_000_000)
      ui_state.update()
      if should_render:
        view.render()
        pixels = rl.cpu.screen()
        # The framebuffer's rows run bottom up, and the drawn screen fills its bottom-left corner.
        encoder.stdin.write(pixels[pixels.shape[0] - height_out:, :width_out].tobytes())
      index += 1
      frame = next(frames, (width, height, frame))[2]
  finally:
    encoder.stdin.close()
    status = encoder.wait()
    gui_app.close()
  if status:
    raise subprocess.CalledProcessError(status, ffmpeg)


def main(argv):
  ffmpeg, output, camera, *segments = argv
  if camera not in CAMERAS:
    raise ValueError("Unknown camera")
  render(ffmpeg, Path(output), camera, parse_parts(segments))


if __name__ == "__main__":
  main(sys.argv[1:])
