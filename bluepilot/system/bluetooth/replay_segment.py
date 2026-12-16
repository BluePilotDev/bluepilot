"""Prepare one minute of BP View playback in an isolated reader. Nothing is published to the live bus."""
import json
from pathlib import Path
import struct
import sys

from bluepilot.backend.companion import full_log
from bluepilot.backend.companion_overlay import _log_data
from bluepilot.system.bluetooth.onroad_frame import Held, SERVICES, Trip, message
from bluepilot.tools.ui_sim.road_video import INDEX, frame_parts, ts_access_units
from openpilot.cereal import log


TOTALS = struct.Struct("!ddd")


def read_segment(folder: Path, seed: bytes):
  video = folder / "qcamera.ts"
  recording = full_log(folder)
  if recording is None or video.is_symlink() or not video.is_file() or not 0 < video.stat().st_size <= 32 << 20:
    raise ValueError("Missing road video or full log")
  units = ts_access_units(video.read_bytes())
  if not 0 < len(units) <= 1500:
    raise ValueError("Invalid video duration")
  # Log entries are interleaved. Match the encode index and the model by both frame number and camera time.
  stamps = {}
  overlays = {}
  latest, tail = {}, {}
  trip, held = Trip(), Held()
  # A model sample can land in the preceding rlog and the first car/assist samples can arrive late.
  # Retain only the last event per service, in the recording reader's private pipe.
  if seed:
    trip.distance, trip.engaged, trip.seconds = TOTALS.unpack_from(seed)
    for event in log.Event.read_multiple_bytes(seed[TOTALS.size:]):
      name = event.which()
      latest[name] = getattr(event, name)
    previous = latest.get("modelV2")
    if previous is not None and (data := message(latest, trip, held=held)) is not None:
      overlays[previous.timestampEof, previous.frameId] = json.dumps(data, allow_nan=False, separators=(",", ":")).encode()
  for event in log.Event.read_multiple_bytes(_log_data(recording)):
    name = event.which()
    if name == INDEX:
      index = event.qNarrowRoadEncodeIdx
      stamps[index.segmentId] = (index.timestampEof, index.frameId)
    if name not in SERVICES:
      continue
    tail[name] = event
    value = latest[name] = getattr(event, name)
    if name == "carState":
      trip.update(event.logMonoTime, value.vEgo, getattr(latest.get("selfdriveState"), "enabled", False))
      held.car(event.logMonoTime, value.standstill)
    elif name == "longitudinalPlanSP":
      held.plan(event.logMonoTime, value.e2eAlerts.greenLightAlert, value.e2eAlerts.leadDepartAlert)
    elif name == "modelV2":
      data = message(latest, trip, held=held)
      if data is not None:
        overlays[value.timestampEof, value.frameId] = json.dumps(data, allow_nan=False, separators=(",", ":")).encode()
  if not any(stamp in overlays for stamp in stamps.values()):
    raise ValueError("Recording has no synchronized driving data")
  carry = TOTALS.pack(trip.distance, trip.engaged, trip.seconds) + b"".join(event.as_builder().to_bytes() for event in tail.values())
  yield struct.pack("!I", len(carry)) + carry
  for i, unit in enumerate(units):
    header, picture, key = frame_parts(unit)
    payload = (header if key else b"") + picture
    overlay = overlays.get(stamps.get(i), b"")
    yield struct.pack("!II?", len(payload), len(overlay), key) + payload + overlay


if __name__ == "__main__":
  for packet in read_segment(Path(sys.argv[1]), sys.stdin.buffer.read()):
    sys.stdout.buffer.write(packet)
