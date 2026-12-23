"""BluePilot: the UI simulation's road video for BP view (road_video.py)."""
import unittest

from openpilot.cereal import messaging

from openpilot.bluepilot.tools.ui_sim.replay import wanted
from openpilot.bluepilot.tools.ui_sim.road_video import ENCODE, INDEX, RoadVideo, frame_parts, nal_units, ts_access_units

VIDEO_PID, PMT_PID = 0x100, 0x1000
SPS = b"\x67\x42\xc0\x1e\x95"
PPS = b"\x68\xce\x3c\x80"
AUD = b"\x09\xf0"
IDR = b"\x65\x88\x84" + bytes(range(1, 200))
P_FRAME = b"\x41\x9a\x02\x03"


def packet(pid: int, payload: bytes, unit_start: bool, counter: int) -> bytes:
  """One TS packet; short payloads are padded with an adaptation field, as muxers do."""
  head = bytes([0x47, (0x40 if unit_start else 0) | pid >> 8, pid & 0xFF])
  room = 184 - len(payload)
  if room == 0:
    return head + bytes([0x10 | counter & 0xF]) + payload
  adaptation = bytes([room - 1]) + (b"\x00" + b"\xff" * (room - 2) if room > 1 else b"")
  return head + bytes([0x30 | counter & 0xF]) + adaptation + payload


def section(table: bytes) -> bytes:
  return b"\x00" + table + b"\x00\x00\x00\x00"  # pointer field; a CRC the demuxer doesn't check


def stream(units: list[bytes]) -> bytes:
  pat_body = b"\x00\x01\xc1\x00\x00" + b"\x00\x01" + bytes([0xE0 | PMT_PID >> 8, PMT_PID & 0xFF])
  pat = bytes([0x00, 0xB0, len(pat_body) + 4]) + pat_body
  pmt_body = (b"\x00\x01\xc1\x00\x00" + bytes([0xE0 | VIDEO_PID >> 8, VIDEO_PID & 0xFF]) + b"\xf0\x00"
              + bytes([0x1B, 0xE0 | VIDEO_PID >> 8, VIDEO_PID & 0xFF]) + b"\xf0\x00")
  pmt = bytes([0x02, 0xB0, len(pmt_body) + 4]) + pmt_body
  out = [packet(0x11, section(b"\x42\xf0\x05\x00\x01\xc1\x00\x00"), True, 0),
         packet(0, section(pat), True, 0), packet(PMT_PID, section(pmt), True, 0)]
  counter = 0
  for unit in units:
    pes = b"\x00\x00\x01\xe0\x00\x00\x80\x80\x05\x21\x00\x01\x00\x01" + unit
    for offset in range(0, len(pes), 184):
      out.append(packet(VIDEO_PID, pes[offset:offset + 184], offset == 0, counter))
      counter += 1
  return b"".join(out)


def key_unit() -> bytes:
  # a four-byte start code before the first units, three-byte ones after, as encoders mix them
  return b"\x00\x00\x00\x01" + AUD + b"\x00\x00\x00\x01" + SPS + b"\x00\x00\x01" + PPS + b"\x00\x00\x01" + IDR


def p_unit() -> bytes:
  return b"\x00\x00\x00\x01" + AUD + b"\x00\x00\x00\x01" + P_FRAME


class Index:
  def __init__(self, segment_id: int, flags: int):
    self.frameId, self.segmentNum, self.segmentId, self.segmentIdEncode = 1000 + segment_id, 7, segment_id, 0
    self.timestampSof, self.timestampEof, self.flags = 4_000_000 + segment_id, 5_000_000 + segment_id * 50_000_000, flags


class TestTransportStream(unittest.TestCase):
  def test_access_units_come_back_whole_and_in_order(self):
    units = [key_unit(), p_unit(), p_unit() + b"\x00\x00\x01" + P_FRAME, key_unit()]
    self.assertEqual(ts_access_units(stream(units)), units)

  def test_rejects_what_is_not_a_transport_stream(self):
    with self.assertRaises(ValueError):
      ts_access_units(b"\x00" * 188)


class TestFrameParts(unittest.TestCase):
  def test_nal_units_drop_start_codes_of_either_length(self):
    self.assertEqual(nal_units(key_unit()), [AUD, SPS, PPS, IDR])

  def test_keyframe_splits_into_header_and_data(self):
    header, data, keyframe = frame_parts(key_unit())
    self.assertTrue(keyframe)
    self.assertEqual(header, b"\x00\x00\x00\x01" + SPS + b"\x00\x00\x00\x01" + PPS)
    self.assertEqual(data, b"\x00\x00\x00\x01" + IDR)

  def test_other_frames_have_no_header(self):
    self.assertEqual(frame_parts(p_unit()), (b"", b"\x00\x00\x00\x01" + P_FRAME, False))


class TestRoadVideo(unittest.TestCase):
  def setUp(self):
    self.sent = []
    self.video = RoadVideo(lambda name, data: self.sent.append((name, data)))
    self.video._units = [key_unit(), p_unit()]

  def test_frames_go_out_as_the_road_camera_encode(self):
    shift = 10_000_000_000
    self.video.send(Index(0, 0x80004008), shift)
    self.video.send(Index(1, 0x4010), shift)
    self.assertEqual([name for name, _ in self.sent], [ENCODE, ENCODE])
    first, second = (getattr(messaging.log_from_bytes(data), ENCODE) for _, data in self.sent)
    self.assertEqual(str(first.idx.type), "qcameraH264")
    self.assertEqual((first.idx.encodeId, second.idx.encodeId), (0, 1))
    self.assertEqual(first.idx.timestampEof, 5_000_000 + shift)
    self.assertEqual(second.idx.timestampEof, 5_000_000 + 50_000_000 + shift)
    self.assertEqual((first.idx.flags, second.idx.flags), (0x80004008, 0x4010))
    self.assertEqual(first.idx.frameId, 1000)
    self.assertTrue(first.header.startswith(b"\x00\x00\x00\x01" + SPS))
    self.assertEqual(second.header, b"")
    self.assertEqual(first.idx.len, len(first.data))

  def test_frames_are_valid_as_the_encoder_sends_them(self):
    # cereal's new_message makes an invalid message, and the comma's camera stream drops those: BP view got no picture
    self.video.send(Index(0, 0x80004008), 0)
    self.assertTrue(messaging.log_from_bytes(self.sent[0][1]).valid)

  def test_a_missing_frame_leaves_a_gap_the_stream_waits_out(self):
    self.video.send(Index(0, 0x80004008), 0)
    self.video.send(Index(5, 0x4010), 0)
    self.video.send(Index(1, 0x4010), 0)
    encode_ids = [getattr(messaging.log_from_bytes(data), ENCODE).idx.encodeId for _, data in self.sent]
    self.assertEqual(encode_ids, [0, 3])

  def test_replay_sends_the_index_only_through_the_video(self):
    self.assertFalse(wanted(INDEX))
    self.assertFalse(wanted(ENCODE))
    self.assertTrue(wanted("modelV2"))


if __name__ == "__main__":
  unittest.main()
