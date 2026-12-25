"""A route's road video sent as the live road-camera encode, in step with the replay, for BP view on the phone.

The Companion's camera stream sends the newest qNarrowRoadEncodeData frame to the phone (bluepilot/system/bluetooth/
camera.py) and its data channel keys each modelV2 to a video frame by timestampEof. A drive records that same encode as
qcamera.ts (H.264 in MPEG-TS, one access unit per frame) and logs qNarrowRoadEncodeIdx for each frame, in order. So
the replay sends frame segmentId of qcamera.ts when it reaches that index entry, with the entry's flags and its
timestamps moved onto this boot's monotonic clock; modelV2's timestampEof moves by the same amount, which keeps the
picture and the road drawn on it on the same camera frame.

Pure Python: the device has neither ffmpeg nor PyAV.
"""
import os
import time

TS_PACKET = 188
H264_STREAM = 0x1B
SPS, PPS, AUD, IDR = 7, 8, 9, 5
START = b"\x00\x00\x00\x01"
ENCODE = "qNarrowRoadEncodeData"
INDEX = "qNarrowRoadEncodeIdx"
# qcamera's size (encoderd's qcamera encode); the phone takes the size from the stream itself
WIDTH, HEIGHT = 526, 330


def _section(payload: bytes, unit_start: bool) -> bytes:
  return payload[1 + payload[0]:] if unit_start else payload


def ts_access_units(data: bytes) -> list[bytes]:
  """The H.264 access units of an MPEG-TS stream, in order: one per PES packet of its first H.264 stream."""
  if len(data) % TS_PACKET:
    data = data[:len(data) - len(data) % TS_PACKET]
  pmt_pid = video_pid = None
  units: list[bytes] = []
  current: bytearray | None = None
  for offset in range(0, len(data), TS_PACKET):
    packet = data[offset:offset + TS_PACKET]
    if packet[0] != 0x47:
      raise ValueError("Not an MPEG-TS stream")
    unit_start = bool(packet[1] & 0x40)
    pid = (packet[1] & 0x1F) << 8 | packet[2]
    control = packet[3] >> 4 & 3
    start = 4 + (1 + packet[4] if control & 2 else 0)
    if not control & 1 or start >= TS_PACKET:
      continue
    payload = packet[start:]
    if pid == 0 and pmt_pid is None:
      table = _section(payload, unit_start)
      end = 3 + ((table[1] & 0x0F) << 8 | table[2]) - 4
      for i in range(8, end, 4):
        if table[i] << 8 | table[i + 1]:  # program 0 is the network PID
          pmt_pid = (table[i + 2] & 0x1F) << 8 | table[i + 3]
          break
    elif pid == pmt_pid and video_pid is None:
      table = _section(payload, unit_start)
      end = 3 + ((table[1] & 0x0F) << 8 | table[2]) - 4
      i = 12 + ((table[10] & 0x0F) << 8 | table[11])
      while i + 5 <= end:
        if table[i] == H264_STREAM:
          video_pid = (table[i + 1] & 0x1F) << 8 | table[i + 2]
          break
        i += 5 + ((table[i + 3] & 0x0F) << 8 | table[i + 4])
    elif pid == video_pid:
      if unit_start:
        if current is not None:
          units.append(bytes(current))
        if payload[:3] != b"\x00\x00\x01":
          raise ValueError("Broken PES packet")
        current = bytearray(payload[9 + payload[8]:])
      elif current is not None:
        current += payload
  if current is not None:
    units.append(bytes(current))
  return units


def nal_units(unit: bytes) -> list[bytes]:
  """The NAL units of an Annex B access unit, without start codes."""
  starts = []
  i = unit.find(b"\x00\x00\x01")
  while i != -1:
    starts.append(i + 3)
    i = unit.find(b"\x00\x00\x01", i + 3)
  nals = []
  for k, begin in enumerate(starts):
    # A four-byte start code leaves its first zero on the unit before; a NAL unit never ends in a zero byte.
    nal = unit[begin:starts[k + 1] - 3].rstrip(b"\x00") if k + 1 < len(starts) else unit[begin:]
    if nal:
      nals.append(nal)
  return nals


def frame_parts(unit: bytes) -> tuple[bytes, bytes, bool]:
  """An access unit as the encoder publishes it: (SPS and PPS, the frame's other NAL units, whether it is an IDR
  frame), with four-byte start codes as the camera stream's packetizer expects."""
  header, data, keyframe = [], [], False
  for nal in nal_units(unit):
    kind = nal[0] & 0x1F
    if kind in (SPS, PPS):
      header.append(START + nal)
    elif kind != AUD:
      data.append(START + nal)
      keyframe = keyframe or kind == IDR
  return b"".join(header), b"".join(data), keyframe


class RoadVideo:
  """One segment's qcamera.ts at a time, sent frame by frame as the replay reaches each qNarrowRoadEncodeIdx entry."""

  def __init__(self, send, new_message=None):
    if new_message is None:
      from openpilot.cereal import messaging
      new_message = messaging.new_message
    self._send = send
    self._new_message = new_message
    self._units: list[bytes] = []
    self.encode_id = 0
    self.sent = 0

  def load(self, folder: str) -> int:
    """The segment's video; the number of frames, 0 without one."""
    path = os.path.join(folder, "qcamera.ts")
    try:
      with open(path, "rb") as f:
        self._units = ts_access_units(f.read())
    except (OSError, ValueError, IndexError) as exc:
      print(f"no road video in {folder}: {exc!r}", flush=True)
      self._units = []
    return len(self._units)

  def message(self, index, shift_ns: int):
    """The encode message for the logged index entry, or None when the segment's video has no such frame."""
    if not 0 <= index.segmentId < len(self._units):
      self.encode_id += 2  # the gap makes the camera stream wait for the next keyframe
      return None
    header, data, keyframe = frame_parts(self._units[index.segmentId])
    # valid, as the encoder sends it: the comma's camera stream drops an invalid frame, and new_message makes one
    msg = self._new_message(ENCODE, valid=True)
    encode = getattr(msg, ENCODE)
    idx = encode.idx
    idx.frameId = index.frameId
    idx.type = "qcameraH264"
    idx.encodeId = self.encode_id & 0xFFFFFFFF
    idx.segmentNum = index.segmentNum
    idx.segmentId = index.segmentId
    idx.segmentIdEncode = index.segmentIdEncode
    idx.timestampSof = max(0, index.timestampSof + shift_ns)
    idx.timestampEof = max(0, index.timestampEof + shift_ns)
    idx.flags = index.flags
    idx.len = len(data)
    encode.header = header if keyframe else b""
    encode.data = data
    encode.unixTimestampNanos = time.time_ns()
    encode.width, encode.height = WIDTH, HEIGHT
    self.encode_id += 1
    return msg

  def send(self, index, shift_ns: int) -> None:
    msg = self.message(index, shift_ns)
    if msg is not None:
      self._send(ENCODE, msg.to_bytes())
      self.sent += 1
