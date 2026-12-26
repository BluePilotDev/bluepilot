"""One-time, encrypted low-bandwidth clip downloads for a parked Companion."""
from contextlib import suppress
from dataclasses import dataclass
from hashlib import sha256
import hmac
import json
import mmap
import os
from pathlib import Path
import re
import secrets
import signal
import stat
import subprocess
import sys
import tempfile
from threading import BoundedSemaphore
import time

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.backend.companion import (QLOG_NAMES, RLOG_NAMES, ROUTE, display_aspect, external_recording_root, full_log, recorded_clip,
                                         recording_directory)
from bluepilot.backend.companion_preview import ROAD, VideoStream
from bluepilot.backend.companion_preview_cache import PREVIEWS, PreviewKey
from bluepilot.backend.config import CAMERA_FILES, FFMPEG_BINARY, FFPROBE_BINARY, ROUTES_DIR
from bluepilot.system.bluetooth import bond, pairing, route_power, setup

GRANT = setup.STATE / "download.json"
# Download grants pending at once: one per paired phone, and one more
MAX_GRANTS = 4
MAX_CLIP_BYTES = 16 * 1024 * 1024
DOWNLOAD_SLOT = BoundedSemaphore(1)
ENCODE_SLOT = BoundedSemaphore(1)
DOWNLOAD_AAD = b"BluePilot Companion v1 clip"
LOG_AAD = b"BluePilot Companion v1 route log\0"
LOG_NAMES = {"qlog": QLOG_NAMES, "rlog": RLOG_NAMES}
# Fixed slots in the route archive protocol. The phone never supplies a path.
ORIGINAL_NAMES = ("qcamera.ts", "fcamera.hevc", "ecamera.hevc", "dcamera.hevc", *QLOG_NAMES, *RLOG_NAMES)
ORIGINAL_CHUNK = 4 * 1024 * 1024
OVERLAY_RENDER_TIMEOUT = 85
# A speculative minute normally takes 7 to 8 seconds on a 3X. Never let it
# monopolize the encoder for the much longer export timeout.
ROAD_PREPARE_TIMEOUT = 12
# The onroad screen: about 15 s to read each part's log, then 11 to 13 frames a second, for up to four parts.
ONROAD_RENDER_TIMEOUT = 300
# The live UI alone holds about 270 MB, so the render can't run under this service's 128 MB background limit, nor
# anywhere in system.slice (512 MB for every system service together). It runs in its own scope in app.slice, where
# openpilot runs, with its own limit and below everything else in priority.
ONROAD_SCOPE = ("systemd-run", "--scope", "--quiet", "--collect", "--slice=app.slice", "--nice=15", "-p", "MemoryMax=1200M", "--")
MAX_SPAN_FILES = 4
MAX_SPAN_FRAMES = 1200
FULL_SEGMENT_FRAMES = 1200
MAX_SEGMENT_FRAME = 2047
MAX_JOIN_NS = 150_000_000
MAX_HEVC_BYTES = 128 * 1024 * 1024
PREVIEW_BITRATE = 1_200_000
ENCODERD = Path(__file__).resolve().parents[2] / "openpilot/system/loggerd/encoderd"


@dataclass(frozen=True)
class PreparedClip:
  path: Path


def _log_signature(info):
  if not stat.S_ISREG(info.st_mode) or not 0 < info.st_size <= MAX_CLIP_BYTES:
    return None
  return info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns


@dataclass(frozen=True)
class ClipLog:
  name: str
  signature: tuple[int, int, int, int]

  def __post_init__(self):
    if (self.name not in QLOG_NAMES + RLOG_NAMES or len(self.signature) != 4
        or not all(type(part) is int for part in self.signature) or not 0 < self.signature[2] <= MAX_CLIP_BYTES):
      raise ValueError("Invalid recording log")

  def metadata(self):
    return {"name": self.name, "bytes": self.signature[2]}

  def seal(self, clip, key):
    directory = recording_directory(ROUTES_DIR, clip, external=external_recording_root())
    if directory is None:
      raise FileNotFoundError("Recording log unavailable")
    try:
      source = os.open(directory / self.name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
      with os.fdopen(source, "rb") as file:
        if _log_signature(os.fstat(file.fileno())) != self.signature:
          raise FileNotFoundError("Recording log changed")
        data = file.read(self.signature[2] + 1)
        if len(data) != self.signature[2] or _log_signature(os.fstat(file.fileno())) != self.signature:
          raise FileNotFoundError("Recording log changed")
    except OSError as error:
      raise FileNotFoundError("Recording log unavailable") from error
    return _seal_bytes(data, key, LOG_AAD + self.name.encode())


def route_log(directory, kind):
  for name in LOG_NAMES[kind]:
    with suppress(OSError):
      if signature := _log_signature((directory / name).lstat()):
        return ClipLog(name, signature)
  return None


def _original_signature(info):
  if not stat.S_ISREG(info.st_mode) or not 0 < info.st_size <= 256 * ORIGINAL_CHUNK:
    raise ValueError("Invalid original recording file")
  return info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns


@dataclass(frozen=True)
class OriginalChunk:
  """One bounded read of a particular version of an original file, without transcoding."""
  name: str
  signature: tuple[int, int, int, int, int]
  part: int

  def __post_init__(self):
    if (self.name not in ORIGINAL_NAMES or len(self.signature) != 5 or not all(type(n) is int for n in self.signature)
        or type(self.part) is not int or not 0 <= self.part * ORIGINAL_CHUNK < self.signature[2] <= 256 * ORIGINAL_CHUNK):
      raise ValueError("Invalid recording chunk")

  @property
  def version(self):
    return sha256(str(self.signature).encode()).hexdigest()[:32]

  def metadata(self):
    return {"name": self.name, "bytes": self.signature[2], "version": self.version}

  def seal(self, clip, key):
    directory = recording_directory(ROUTES_DIR, clip, external=external_recording_root())
    if directory is None:
      raise FileNotFoundError("Recording unavailable")
    offset = self.part * ORIGINAL_CHUNK
    size = min(ORIGINAL_CHUNK, self.signature[2] - offset)
    try:
      parent = os.open(directory, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
      try:
        source = os.open(self.name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=parent)
      finally:
        os.close(parent)
      with os.fdopen(source, "rb") as file:
        if _original_signature(os.fstat(source)) != self.signature:
          raise FileNotFoundError("Recording changed")
        file.seek(offset)
        data = file.read(size)
        if len(data) != size or _original_signature(os.fstat(source)) != self.signature:
          raise FileNotFoundError("Recording changed")
    except (OSError, ValueError) as error:
      raise FileNotFoundError("Recording unavailable") from error
    aad = f"BluePilot Companion v1 original\0{clip}/{self.name}\0{self.version}\0{self.part}".encode()
    return _seal_bytes(data, key, aad)


def original_chunk(directory, name, part=0):
  if name not in ORIGINAL_NAMES:
    raise ValueError("Unknown recording file")
  return OriginalChunk(name, _original_signature((directory / name).lstat()), part)


def original_files(directory):
  files = []
  for name in ORIGINAL_NAMES:
    with suppress(FileNotFoundError):
      files.append(original_chunk(directory, name).metadata())
  return files


@dataclass(frozen=True)
class CameraPreview:
  camera: str

  def __post_init__(self):
    if self.camera == "lq" or self.camera not in CAMERA_FILES:
      raise ValueError("Invalid preview camera")


def full_resolution_available():
  model = setup.read(setup.MODEL).rstrip("\0").encode()
  return model in setup.SUPPORTED and bool(FFPROBE_BINARY) and os.access(ENCODERD, os.X_OK)


@dataclass(frozen=True)
class ClipSpan:
  parts: tuple[tuple[str, int, int], ...]
  camera: str = "lq"

  def __post_init__(self):
    if not 1 <= len(self.parts) <= MAX_SPAN_FILES:
      raise ValueError("Choose a range covering up to four neighboring clips")
    if self.camera not in CAMERA_FILES:
      raise ValueError("Invalid camera")
    route = previous = None
    frames = 0
    for i, (name, start, end) in enumerate(self.parts):
      match = ROUTE.fullmatch(name)
      if not match or type(start) is not int or type(end) is not int or not 0 <= start < end <= MAX_SEGMENT_FRAME:
        raise ValueError("Invalid clip frame range")
      number = int(match[2])
      if previous is not None and (match[1] != route or number != previous + 1 or start != 0):
        raise ValueError("The selected clips are not consecutive")
      if self.camera != "lq" and end > FULL_SEGMENT_FRAMES:
        raise ValueError("The full-resolution range exceeds the encoder segment limit")
      if self.camera != "lq" and i < len(self.parts) - 1 and end != FULL_SEGMENT_FRAMES:
        raise ValueError("A full-resolution segment ends early before the cut")
      route, previous = match[1], number
      frames += end - start
    if not 10 <= frames <= MAX_SPAN_FRAMES:
      raise ValueError("Choose half a second to one minute of road footage")

  def wire(self):
    return [[int(name.rsplit("--", 1)[1]), start, end] for name, start, end in self.parts]


def span_for_recording(clips, first, start, last, end, camera="lq"):
  if not 0 <= last - first < MAX_SPAN_FILES:
    raise ValueError("Choose a range covering up to four neighboring clips")
  parts = []
  prior_end = None
  for number in range(first, last + 1):
    if number not in clips or camera not in clips[number][1]:
      raise ValueError("Camera footage is missing in this range")
    path = clips[number][0]
    data = recorded_clip(path)
    frames = data.frame_counts.get(camera, 0) if data else 0
    if not 0 < frames <= MAX_SEGMENT_FRAME:
      raise ValueError("Recorded camera timing is unavailable")
    left, right = data.windows[camera]
    if prior_end is not None and abs(left - prior_end) > MAX_JOIN_NS:
      raise ValueError("There is a recording gap between the selected clips")
    if number == last and end > frames:
      raise ValueError("The selection goes past the end of the camera recording")
    parts.append((path.name, start if number == first else 0, end if number == last else frames))
    prior_end = right
  return ClipSpan(tuple(parts), camera)


def validate_range(start, end):
  if type(start) is not int or type(end) is not int or not 0 <= start < end <= 511 or end - start < 4:
    raise ValueError("Invalid recording range")
  return start, end


def onroad_sources(span):
  """Each part's recording directory, when every part kept its full log, for the onroad screen render."""
  if not isinstance(span, ClipSpan) or span.camera != "lq":
    raise ValueError("The comma screen needs a road clip range")
  external = external_recording_root()
  sources = [recording_directory(ROUTES_DIR, name, external=external) for name, _, _ in span.parts]
  if any(path is None or full_log(path) is None for path in sources):
    raise ValueError("The comma screen needs the drive's full log, which this range no longer has")
  return sources


def package_onroad(span, mp4, *, can_continue=None):
  if FFMPEG_BINARY is None:
    raise RuntimeError("Video packaging is unavailable")
  sources = onroad_sources(span)
  camera = "front" if all((path / CAMERA_FILES["front"]).is_file() for path in sources) else "lq"
  command = [*ONROAD_SCOPE, sys.executable, "-m", "bluepilot.backend.companion_onroad", FFMPEG_BINARY, str(mp4), camera]
  command += [f"{path}:{start}:{end}" for path, (_, start, end) in zip(sources, span.parts, strict=True)]
  options = {"worker": True, "timeout": ONROAD_RENDER_TIMEOUT}
  if can_continue is not None:
    options["can_continue"] = can_continue
  transcode_parked(command, **options)
  with mp4.open("rb") as file:
    if not 0 < os.fstat(file.fileno()).st_size <= MAX_CLIP_BYTES or file.read(8)[4:8] != b"ftyp":
      raise ValueError("Invalid packaged recording")


def validate_overlay(clip, bounds, overlay_units):
  if overlay_units is not None:
    external = external_recording_root()
    sources = [recording_directory(ROUTES_DIR, part[0], external=external) for part in bounds.parts] if isinstance(bounds, ClipSpan) else [clip]
    if (bounds is None or isinstance(bounds, (CameraPreview, ClipLog, OriginalChunk)) or overlay_units not in ("metric", "imperial") or
        (isinstance(bounds, ClipSpan) and bounds.camera != "lq") or any(path is None or full_log(path) is None for path in sources)):
      raise ValueError("Driving overlay is unavailable for this recording")


def grant_clip(clip: Path, identity: bond.Bond, bounds=None, overlay_units=None, *, export_id=None):
  token = secrets.token_urlsafe(32)
  key = secrets.token_bytes(32)
  with pairing.pairing_lock():
    if not pairing.parked() or not bond.trusted(identity):
      raise PermissionError("Park and pair before downloading recordings")
    issued = {
      "token": token, "key": key.hex(), "clip": clip.name,
      "expires": time.monotonic() + 90, "boot": setup.read(setup.BOOT_ID),
      "bond": bond.generation(identity, initialize=True),
    }
    if export_id is not None:
      from bluepilot.backend.companion_exports import ready_file

      ready_file(export_id, issued["bond"])
      issued["export"] = export_id
    elif isinstance(bounds, ClipSpan):
      if bounds.parts[0][0] != clip.name:
        raise ValueError("Clip authorization does not match the selected recording")
      issued["parts"] = bounds.parts
      issued["camera"] = bounds.camera
    elif isinstance(bounds, CameraPreview):
      issued["previewCamera"] = bounds.camera
    elif isinstance(bounds, ClipLog):
      issued["log"] = {"name": bounds.name, "signature": bounds.signature}
    elif isinstance(bounds, OriginalChunk):
      issued["original"] = {"name": bounds.name, "signature": bounds.signature, "part": bounds.part}
    elif bounds is not None:
      issued["range"] = validate_range(*bounds)
    if overlay_units is not None:
      validate_overlay(clip, bounds, overlay_units)
      issued["overlayUnits"] = overlay_units
    # Each paired phone may hold a grant at once: keep the newest few that can still be redeemed
    now = time.monotonic()
    pending = [grant for grant in _issued_grants() if grant.get("boot") == issued["boot"] and grant.get("expires", 0) > now]
    _write_grants([*pending[-(MAX_GRANTS - 1):], issued])
  result = {"token": token, "key": key.hex()}
  if overlay_units is not None or isinstance(bounds, ClipSpan):
    result["render"] = True
  if isinstance(bounds, ClipSpan):
    result["parts"] = bounds.wire()
    result["camera"] = bounds.camera
  elif isinstance(bounds, CameraPreview):
    result.update(render=True, camera=bounds.camera)
  elif isinstance(bounds, ClipLog):
    result["log"] = bounds.metadata()
  return result


def _write_grants(grants: list) -> None:
  # NamedTemporaryFile keeps the keys at mode 0600; the backend, which redeems them, owns the state folder.
  with tempfile.NamedTemporaryFile(mode="w", dir=setup.STATE, delete=False) as file:
    temporary = Path(file.name)
  try:
    temporary.write_text(json.dumps(grants))
    owner = setup.STATE.stat().st_uid
    if temporary.stat().st_uid != owner:
      os.chown(temporary, owner, -1)
    temporary.replace(GRANT)
  finally:
    temporary.unlink(missing_ok=True)


def _issued_grants() -> list:
  """The download grants not yet redeemed. Hold the pairing lock."""
  try:
    issued = json.loads(GRANT.read_text())
  except (OSError, ValueError):
    return []
  # A comma updated with a grant pending holds a single grant, not a list
  issued = [issued] if isinstance(issued, dict) else issued
  return [grant for grant in issued if isinstance(grant, dict)] if isinstance(issued, list) else []


def redeem_clip(header):
  if not isinstance(header, str) or not re.fullmatch(r"Bearer [A-Za-z0-9_-]{43}", header):
    raise PermissionError("Pair before downloading recordings")
  with pairing.pairing_lock():
    try:
      grants = _issued_grants()
      issued = None
      for grant in grants:
        if isinstance(grant.get("token"), str) and hmac.compare_digest(grant["token"], header[7:]):
          issued = grant
      if (issued is None or not pairing.parked() or issued["boot"] != setup.read(setup.BOOT_ID)
          or time.monotonic() >= issued["expires"] or issued["bond"] not in bond.generations()):
        raise PermissionError("Download authorization expired")
      remaining = [grant for grant in grants if grant is not issued]
      if remaining:
        _write_grants(remaining)
      else:
        GRANT.unlink()
      clip = issued["clip"]
      if not ROUTE.fullmatch(clip):
        raise ValueError("Invalid recording")
      bounds = issued.get("range")
      if "export" in issued:
        from bluepilot.backend.companion_exports import ready_file

        bounds = PreparedClip(ready_file(issued["export"], issued["bond"]))
      elif "parts" in issued:
        bounds = ClipSpan(tuple(tuple(part) for part in issued["parts"]), issued.get("camera", "lq"))
        if bounds.parts[0][0] != clip:
          raise ValueError("Invalid recording span")
      elif "previewCamera" in issued:
        bounds = CameraPreview(issued["previewCamera"])
      elif "log" in issued:
        log = issued["log"]
        bounds = ClipLog(log["name"], tuple(log["signature"]))
      elif "original" in issued:
        original = issued["original"]
        bounds = OriginalChunk(original["name"], tuple(original["signature"]), original["part"])
      elif bounds is not None:
        bounds = validate_range(*bounds)
      units = issued.get("overlayUnits")
      if (units is not None and (units not in ("metric", "imperial") or bounds is None or
                                isinstance(bounds, (CameraPreview, ClipLog, OriginalChunk)) or
                                (isinstance(bounds, ClipSpan) and bounds.camera != "lq"))):
        raise ValueError("Invalid recording overlay")
      return clip, bytes.fromhex(issued["key"]), bounds, units
    except (OSError, ValueError, TypeError, KeyError) as error:
      raise PermissionError("Download authorization unavailable") from error


def transcode_parked(command, *, worker=False, can_continue=None, timeout=None):
  can_continue = can_continue or pairing.parked
  timeout = timeout or (OVERLAY_RENDER_TIMEOUT if worker else 15)
  deadline = time.monotonic() + timeout
  if not can_continue():
    raise PermissionError("Park before creating a clip")
  # The transient Bluetooth unit runs from / and adds the checkout to its own sys.path.
  cwd = Path(__file__).resolve().parents[2] if worker else None
  if os.geteuid() == 0 and Path("/TICI").exists() and command[0] in (str(ENCODERD), FFMPEG_BINARY):
    # Keep the codec's working set out of the 128 MiB radio service. A scope runs
    # the command in the same process group, preserving parked cancellation.
    command = ["systemd-run", "--scope", "--quiet", "--collect", "--slice=app.slice", "-p", "MemoryMax=96M",
               "-p", f"BindsTo={setup.COMPANION_UNIT}", "-p", f"RuntimeMaxSec={timeout}s", "-p", "TimeoutStopSec=1s", "--", *command]
  with subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=worker, cwd=cwd) as process:
    try:
      while can_continue():
        # Exports can outlive the requesting session. Only a running, authorized encoder renews the hold.
        route_power.note()
        remaining = deadline - time.monotonic()
        if remaining <= 0:
          raise subprocess.TimeoutExpired(command, timeout)
        try:
          status = process.wait(timeout=min(0.25, remaining))
          if status:
            raise subprocess.CalledProcessError(status, command)
          return
        except subprocess.TimeoutExpired:
          pass
      raise PermissionError("Park before creating a clip")
    finally:
      if process.poll() is None:
        if worker:
          with suppress(ProcessLookupError):
            os.killpg(process.pid, signal.SIGKILL)
        else:
          process.kill()


def _camera_video(clip, camera="lq"):
  directory = recording_directory(ROUTES_DIR, clip, external=external_recording_root())
  if directory is None:
    raise FileNotFoundError("Camera recording is unavailable")
  source = directory / CAMERA_FILES[camera]
  if directory.is_symlink() or source.is_symlink() or not source.is_file():
    raise FileNotFoundError("Camera recording is unavailable")
  max_bytes = MAX_CLIP_BYTES if camera == "lq" else MAX_HEVC_BYTES
  if not 0 < source.stat().st_size <= max_bytes:
    raise ValueError("The recording exceeds the clip download limit")
  return source


def _hardware_clip(files, output, transcode, start, frames, bitrate):
  if not full_resolution_available():
    raise RuntimeError("Hardware video encoding is unavailable on this comma")
  # encoderd quantizes the start down and end up. Keep each value inside its
  # frame interval so floating-point rounding never adds a frame to the cut.
  start = (start + 0.1) / 20
  duration = (frames - 0.2) / 20
  for rate in (bitrate, bitrate // 2):
    command = [str(ENCODERD), "--clip", str(output), f"{start:.3f}", f"{duration:.3f}",
               "--bitrate", str(rate), "--", *map(str, files)]
    transcode(command, worker=True)
    if output.stat().st_size <= MAX_CLIP_BYTES:
      break
    output.unlink()
  else:
    raise ValueError("The full-resolution clip exceeds the download limit")
  output_frames = subprocess.check_output([FFPROBE_BINARY, "-v", "error", "-select_streams", "v:0",
                                          "-show_entries", "stream=nb_frames", "-of", "csv=p=0", str(output)], timeout=4)
  return int(output_frames)


def _full_resolution_clip(span, output, transcode):
  files = [_camera_video(name, span.camera) for name, _, _ in span.parts]
  frames = sum(end - start for _, start, end in span.parts)
  bitrate = min(6_000_000, int(MAX_CLIP_BYTES * 7 / (frames / 20)))
  if _hardware_clip(files, output, transcode, span.parts[0][1], frames, bitrate) != frames:
    raise ValueError("The exported clip is incomplete")


def _camera_preview(clip, preview, output, transcode):
  source = _camera_video(clip, preview.camera)
  frames = _hardware_clip([source], output, transcode, 0, FULL_SEGMENT_FRAMES, PREVIEW_BITRATE)
  if not 0 < frames <= FULL_SEGMENT_FRAMES:
    raise ValueError("The camera preview has invalid frame timing")


def _road_aspect(clip):
  """The road camera's frame shape from the clip's log (companion._road_aspect), or None when unknown."""
  directory = recording_directory(ROUTES_DIR, clip, external=external_recording_root())
  data = recorded_clip(directory) if directory is not None else None
  return data.road_aspect if data is not None else None


def package_clip(clip, mp4, bounds=None, overlay_units=None, *, can_continue=None):
  if FFMPEG_BINARY is None:
    raise RuntimeError("Video packaging is unavailable")

  def transcode(command, **options):
    if can_continue is not None:
      options["can_continue"] = can_continue
      if isinstance(bounds, CameraPreview):
        options["timeout"] = ROAD_PREPARE_TIMEOUT
    transcode_parked(command, **options)

  if isinstance(bounds, CameraPreview):
    _camera_preview(clip, bounds, mp4, transcode)
  elif isinstance(bounds, ClipSpan) and bounds.camera != "lq":
    _full_resolution_clip(bounds, mp4, transcode)
  elif isinstance(bounds, ClipSpan):
    units = overlay_units or "camera"
    aspect = _road_aspect(bounds.parts[0][0])
    command = [sys.executable, "-m", "bluepilot.backend.companion_overlay", "parts", FFMPEG_BINARY,
               str(mp4), units, str(MAX_CLIP_BYTES), "-" if aspect is None else str(aspect)]
    for name, start, end in bounds.parts:
      command.extend((str(_camera_video(name)), str(start), str(end)))
    transcode(command, worker=True)
  elif overlay_units is not None:
    source = _camera_video(clip)
    start, end = bounds
    aspect = _road_aspect(clip)
    command = [sys.executable, "-m", "bluepilot.backend.companion_overlay", FFMPEG_BINARY,
               str(source), str(mp4), str(start), str(end), overlay_units, str(MAX_CLIP_BYTES),
               "-" if aspect is None else str(aspect)]
    transcode(command, worker=True)
  elif bounds is not None:
    source = _camera_video(clip)
    start, end = bounds
    command = [FFMPEG_BINARY, "-nostdin", "-v", "error", "-abort_on", "empty_output", "-i", str(source),
               "-ss", str(start / 8), "-t", str((end - start) / 8), "-map", "0:v:0",
               "-c:v", "libx264", "-preset", "ultrafast", "-crf", "24", "-pix_fmt", "yuv420p", "-threads", "2",
               *display_aspect(_road_aspect(clip))]
  else:
    source = _camera_video(clip)
    command = [FFMPEG_BINARY, "-nostdin", "-v", "error", "-i", str(source), "-map", "0:v:0", "-c", "copy",
               *display_aspect(_road_aspect(clip))]
  if overlay_units is None and not isinstance(bounds, (ClipSpan, CameraPreview)):
    transcode([*command, "-movflags", "+faststart", "-fs", str(MAX_CLIP_BYTES), str(mp4)])
  with mp4.open("rb") as file:
    if not 0 < os.fstat(file.fileno()).st_size <= MAX_CLIP_BYTES or file.read(8)[4:8] != b"ftyp":
      raise ValueError("Invalid packaged recording")


def _clip_bytes(path):
  # The private temporary MP4 is unlinked on return from the packager. A read-only mapping
  # keeps its pages reclaimable under AGNOS's service cap, even while cached for another grant.
  with path.open("rb") as file:
    if not 0 < os.fstat(file.fileno()).st_size <= MAX_CLIP_BYTES or file.read(8)[4:8] != b"ftyp":
      raise ValueError("Invalid packaged recording")
    return mmap.mmap(file.fileno(), 0, access=mmap.ACCESS_READ)


def _seal_bytes(data, key, aad=DOWNLOAD_AAD):
  nonce = secrets.token_bytes(12)
  return nonce + AESGCM(key).encrypt(nonce, data, aad)


def _preview_key(clip, camera) -> PreviewKey:
  source = _camera_video(clip, camera)
  # Route data can be replaced with the same size and timestamps on AGNOS.
  # Larger reads reduce contention with qlog parsing on the service's other
  # threads. Hash all bytes even when name, length and timestamp match.
  digest = sha256()
  buffer = memoryview(bytearray(1024 * 1024))
  with source.open("rb") as file:
    while count := file.readinto(buffer):
      digest.update(buffer[:count])
  return clip, camera, digest.digest()


def _prepare_road(clip, cancelled):
  def active():
    return not cancelled.is_set() and pairing.parked()

  if not active() or not full_resolution_available() or not ENCODE_SLOT.acquire(blocking=False):
    return
  try:
    preview_key = _preview_key(clip, "front")
    if PREVIEWS.get(preview_key) is not None or not active():
      return
    with tempfile.TemporaryDirectory(dir=setup.STATE) as directory:
      mp4 = Path(directory) / "clip.mp4"
      package_clip(clip, mp4, CameraPreview("front"), None, can_continue=active)
      if active() and _preview_key(clip, "front") == preview_key and active():
        PREVIEWS.put(preview_key, _clip_bytes(mp4))
  finally:
    ENCODE_SLOT.release()


def encrypted_clip(clip, key, bounds=None, overlay_units=None, *, stream=False):
  def seal(data):
    return VideoStream(data, key, DOWNLOAD_AAD) if stream else _seal_bytes(data[:], key)

  if isinstance(bounds, PreparedClip):
    return seal(_clip_bytes(bounds.path))
  if isinstance(bounds, (ClipLog, OriginalChunk)):
    return bounds.seal(clip, key)
  if bounds is not None:
    ROAD.finish(clip if isinstance(bounds, CameraPreview) and bounds.camera == "front" else None)
  preview_key = _preview_key(clip, bounds.camera) if isinstance(bounds, CameraPreview) else None
  if preview_key is not None and (cached := PREVIEWS.get(preview_key)) is not None:
    return seal(cached)
  if bounds is not None and not ENCODE_SLOT.acquire(blocking=False):
    raise RuntimeError("A clip export is already encoding")
  try:
    with tempfile.TemporaryDirectory(dir=setup.STATE) as directory:
      mp4 = Path(directory) / "clip.mp4"
      package_clip(clip, mp4, bounds, overlay_units)
      data = _clip_bytes(mp4)
      if preview_key is not None:
        if _preview_key(*preview_key[:2]) != preview_key:
          raise ValueError("The camera recording changed during preview preparation")
        if pairing.parked():
          PREVIEWS.put(preview_key, data)
      return seal(data)
  finally:
    if bounds is not None:
      ENCODE_SLOT.release()


def send_companion_download(handler):
  if not DOWNLOAD_SLOT.acquire(blocking=False):
    handler.send_json_response({"error": "A recording is already downloading"}, 409)
    return
  try:
    clip, key, bounds, overlay_units = redeem_clip(handler.headers.get("Authorization"))
    route_power.note()
    payload = encrypted_clip(clip, key, bounds, overlay_units, stream=True)
    if not pairing.parked():
      raise PermissionError("Park before downloading recordings")
    route_power.note()
    handler.send_response(200)
    handler.send_header("Content-Type", "application/octet-stream")
    handler.send_header("Content-Length", str(len(payload)))
    handler.send_header("Cache-Control", "no-store")
    handler.end_headers()
    with suppress(BrokenPipeError, ConnectionResetError):
      if isinstance(payload, VideoStream):
        if bounds is None and overlay_units is None and handler.headers.get("X-BluePilot-Prepare-Road") == "1":
          with suppress(RuntimeError):
            ROAD.start(clip, lambda cancelled: _prepare_road(clip, cancelled))
        payload.send(handler.wfile, pairing.parked)
      else:
        handler.wfile.write(payload)
  except PermissionError:
    handler.send_json_response({"error": "Download authorization unavailable"}, 403)
  except FileNotFoundError:
    handler.send_json_response({"error": "Recording unavailable"}, 404)
  except (RuntimeError, subprocess.SubprocessError, ValueError):
    handler.send_json_response({"error": "Could not prepare the recording"}, 409)
  finally:
    DOWNLOAD_SLOT.release()
