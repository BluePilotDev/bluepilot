"""Prepare one minute of BP View playback in an isolated reader. Nothing is published to the live bus."""
import json
from pathlib import Path
import struct
import sys

from bluepilot.backend.companion import full_log
from bluepilot.backend.companion_overlay import _log_data
from bluepilot.system.bluetooth.onroad_frame import Held, SERVICES, Trip, message
from bluepilot.system.bluetooth.route_replay import COUNT, FPS, HEADER, MAX_SEGMENT_BYTES
from bluepilot.tools.ui_sim.road_video import INDEX, frame_parts, ts_access_units
from openpilot.cereal import log


TOTALS = struct.Struct("!ddd")


def frame_packet(unit, overlay):
  header, picture, key = frame_parts(unit)
  payload = (header if key else b"") + picture
  return HEADER.pack(len(payload), len(overlay), key) + payload + overlay


def overlay_bytes(data, budget):
  """Drop the optional scan first if a dense recording would crowd out the normal overlay."""
  encoded = json.dumps(data, allow_nan=False, separators=(",", ":")).encode()
  if len(encoded) > budget and "radarScan" in data.get("frame", {}):
    del data["frame"]["radarScan"]
    encoded = json.dumps(data, allow_nan=False, separators=(",", ":")).encode()
  return encoded


def read_segment(folder: Path, seed: bytes):
  video = folder / "qcamera.ts"
  recording = full_log(folder)
  if recording is None or video.is_symlink() or not video.is_file() or not 0 < video.stat().st_size <= 32 << 20:
    raise ValueError("Missing road video or full log")
  units = ts_access_units(video.read_bytes())
  if not 0 < len(units) <= 1500:
    raise ValueError("Invalid video duration")
  overlay_budget = (MAX_SEGMENT_BYTES - video.stat().st_size) // len(units)
  yield COUNT.pack(len(units))
  next_frame = 0
  matched = False
  # Log entries are interleaved. Match the encode index and the model by both frame number and camera time.
  stamps = {}
  indexed = set()
  overlays = {}
  latest, tail = {}, {}
  trip, held = Trip(), Held()
  # A model sample can land in the preceding rlog and the first car/assist samples can arrive late.
  # Retain only the last event per service, in the recording reader's private pipe.
  if seed:
    trip.distance, trip.engaged, trip.seconds = TOTALS.unpack_from(seed)
    for event in log.Event.read_multiple_bytes(seed[TOTALS.size:]):
      held.remember(latest, event)
    previous = latest.get("modelV2")
    if previous is not None and (data := message(latest, trip, held=held, radar_debug=True)) is not None:
      overlays[previous.timestampEof, previous.frameId] = overlay_bytes(data, overlay_budget)
  for event in log.Event.read_multiple_bytes(_log_data(recording)):
    name = event.which()
    if name == INDEX:
      index = event.qNarrowRoadEncodeIdx
      stamps[index.segmentId] = (index.timestampEof, index.frameId)
      indexed.add(stamps[index.segmentId])
      # Emit contiguous matches immediately. Give out-of-order models a second of camera
      # time to arrive, then leave an actual gap blank instead of substituting stale data.
      matched |= stamps[index.segmentId] in overlays
      while next_frame < len(units):
        overlay = overlays.get(stamps.get(next_frame))
        if not overlay and (not matched or index.segmentId - next_frame < FPS):
          break
        yield frame_packet(units[next_frame], overlay or b"")
        next_frame += 1
    if name not in SERVICES:
      continue
    tail[name] = event
    held.remember(latest, event)
    value = latest[name]
    if name == "carState":
      trip.update(event.logMonoTime, value.vEgo, getattr(latest.get("selfdriveState"), "enabled", False))
      held.car(event.logMonoTime, value.standstill)
    elif name == "longitudinalPlanSP":
      held.plan(event.logMonoTime, value.e2eAlerts.greenLightAlert, value.e2eAlerts.leadDepartAlert)
    elif name == "modelV2":
      data = message(latest, trip, held=held, radar_debug=True)
      if data is not None:
        stamp = value.timestampEof, value.frameId
        overlays[stamp] = overlay_bytes(data, overlay_budget)
        matched |= stamp in indexed
  if not matched:
    raise ValueError("Recording has no synchronized driving data")
  carry = TOTALS.pack(trip.distance, trip.engaged, trip.seconds) + b"".join(event.as_builder().to_bytes() for event in tail.values())
  for i in range(next_frame, len(units)):
    yield frame_packet(units[i], overlays.get(stamps.get(i), b""))
  yield COUNT.pack(len(carry)) + carry


if __name__ == "__main__":
  for packet in read_segment(Path(sys.argv[1]), sys.stdin.buffer.read()):
    sys.stdout.buffer.write(packet)
