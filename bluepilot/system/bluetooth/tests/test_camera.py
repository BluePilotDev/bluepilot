from contextlib import closing
from http.client import HTTPConnection
import json
import time
import unittest
from unittest.mock import Mock, patch

from openpilot.cereal import messaging
from bluepilot.system.bluetooth import camera
from bluepilot.system.bluetooth.media import MediaServer

OFFER = "\r\n".join((
  "v=0",
  "m=video 9 UDP/TLS/RTP/SAVPF 96 97",
  "c=IN IP4 0.0.0.0",
  "a=recvonly",
  "a=rtpmap:96 VP8/90000",
  "a=rtpmap:97 H264/90000",
  "a=fmtp:97 level-asymmetry-allowed=1;packetization-mode=1;profile-level-id=42e01f",
  "a=candidate:1 1 udp 101 example.local 40000 typ host generation 0",
  "a=candidate:2 1 udp 100 203.0.113.5 50000 typ srflx raddr 0.0.0.0 rport 9",
  "",
))

# How Safari and Chrome write the data channel section; some offerers add a=sendrecv, which means nothing there.
DATA = "\r\n".join(("m=application 9 UDP/DTLS/SCTP webrtc-datachannel", "c=IN IP4 0.0.0.0", "a=mid:1", "a=sendrecv",
                      "a=sctp-port:5000", ""))


class TestCompanionCamera(unittest.TestCase):
  def test_offer_limits_media_and_uses_the_signaling_peers_address(self):
    offer, payload, _ = camera.prepare_offer(OFFER, "192.168.1.12")
    self.assertEqual(payload, 97)
    self.assertIn("c=IN IP4 192.168.1.12", offer)
    self.assertIn("a=candidate:1 1 udp 101 192.168.1.12 40000 typ host", offer)
    self.assertNotIn("203.0.113.5", offer)
    for bad in (OFFER + DATA + DATA,
                OFFER + OFFER[OFFER.index("m=video"):],
                OFFER + "m=audio 9 UDP/TLS/RTP/SAVPF 111\r\n",
                OFFER + "m=application 9 UDP/DTLS/SCTP webrtc-datachannel\r\na=recvonly\r\n",
                (OFFER + DATA).replace("a=recvonly", "a=sendrecv"),
                OFFER.replace("a=recvonly", "a=sendrecv"),
                OFFER.replace("packetization-mode=1", "packetization-mode=0")):
      with self.assertRaises(ValueError):
        camera.prepare_offer(bad, "192.168.1.12")

  def test_offer_may_carry_one_data_channel_for_bp_view(self):
    # A bundled offer repeats its candidates in each section; the answer lists each once.
    sdp = OFFER + DATA + "a=candidate:1 1 udp 101 example.local 40000 typ host generation 0\r\n"
    offer, payload, _ = camera.prepare_offer(sdp, "192.168.1.12")
    self.assertEqual(payload, 97)
    self.assertIn("m=application 9 UDP/DTLS/SCTP webrtc-datachannel", offer)
    self.assertEqual(offer.count("a=candidate:"), 1)
    self.assertEqual(camera.prepare_offer(OFFER, "192.168.1.12")[1], 97)

  def test_hd_is_only_for_bp_view_on_the_road_grant(self):
    from bluepilot.system.bluetooth import parked_cameras

    hd = OFFER.replace("m=video", camera.HD_ATTRIBUTE + "\r\nm=video")
    offer, _, _ = camera.prepare_offer(hd + DATA, "192.168.1.12")
    self.assertTrue(camera.wants_high_res(offer, camera.ROAD_TOPIC))
    self.assertFalse(camera.wants_high_res(hd, camera.ROAD_TOPIC))
    self.assertFalse(camera.wants_high_res(OFFER + DATA, camera.ROAD_TOPIC))
    for topic in parked_cameras.TOPICS.values():
      self.assertFalse(camera.wants_high_res(offer, topic))

  def test_hd_warms_up_on_standard_and_falls_back_on_stall(self):
    from bluepilot.system.bluetooth import parked_cameras

    with (patch.object(parked_cameras, "request") as lease, patch.object(camera.time, "monotonic", return_value=10.) as now,
          patch.object(camera, "RoadFrames", autospec=True) as frames):
      standard = frames.return_value
      hd, fallback = Mock(), Mock()
      frames.side_effect = [standard, hd, fallback]
      stream = camera.PreferredRoadFrames()
      self.assertEqual(frames.call_args.args, (parked_cameras.TOPICS["road"],))
      standard.latest.return_value = (100, b"sd")
      hd.latest.side_effect = [None, (100, b"late"), (105, b"hd"), None]
      self.assertEqual(stream.latest(), (100, b"sd"))
      self.assertIsNone(stream.latest())
      hd.require_keyframe.assert_called_once()
      now.return_value = 10.25
      self.assertEqual(stream.latest(), (105, b"hd"))
      self.assertIsNone(stream.latest())
      now.return_value = 11.6
      fallback.latest.return_value = (135, b"sd")
      self.assertEqual(stream.latest(), (135, b"sd"))
      lease.assert_called_once_with(limited=False)

  def test_missing_hd_stops_requesting_encoder(self):
    from bluepilot.system.bluetooth import parked_cameras

    with (patch.object(parked_cameras, "request", side_effect=OSError) as request,
          patch.object(camera.time, "monotonic", return_value=1.) as now, patch.object(camera, "RoadFrames") as frames):
      frames.return_value.latest.return_value = None
      stream = camera.PreferredRoadFrames()
      self.assertIsNone(stream.latest())
      now.return_value = 10.
      frames.return_value.latest.return_value = (42, b"sd")
      self.assertEqual(stream.latest(), (42, b"sd"))
      request.assert_called_once_with(limited=False)

  def test_camera_listener_requires_signed_offer_and_rejects_replay_and_downloads(self):
    grant = camera.CameraGrant(lambda: True)
    server = MediaServer(("127.0.0.1", 0), lambda: True, 10, camera=grant)
    self.addCleanup(server.close)
    port = int(server.server_address[1])
    nonce = "ab" * 16

    def offer(proof):
      with closing(HTTPConnection("127.0.0.1", port, timeout=2)) as client:
        client.request("POST", "/api/companion/camera", json.dumps({"nonce": nonce, "proof": proof, "sdp": OFFER}),
                       headers={"Content-Type": "application/json"})
        response = client.getresponse()
        return response.status, json.loads(response.read())

    async def negotiate(sdp, payload, profile, address, authorized, answer, *_stream):
      self.assertTrue(authorized())
      answer.set_result("signed-answer")

    with closing(HTTPConnection("127.0.0.1", port, timeout=2)) as client:
      client.request("GET", "/api/companion/download")
      self.assertEqual(client.getresponse().status, 404)
    with patch.object(camera, "stream_road", side_effect=negotiate) as negotiate_camera:
      self.assertEqual(offer("0" * 64)[0], 403)
      negotiate_camera.assert_not_called()
      proof = camera.signal_proof(grant.key, b"offer", nonce, OFFER)
      status, reply = offer(proof)
      self.assertEqual(status, 200)
      self.assertEqual(reply, {"sdp": "signed-answer", "proof": camera.signal_proof(grant.key, b"answer", nonce, "signed-answer")})
      self.assertEqual(offer(proof)[0], 403)
      negotiate_camera.assert_awaited_once()

  def test_frames_wait_for_a_keyframe_after_a_gap_and_drop_stale_frames(self):
    now = time.monotonic_ns()

    def frame(number, header=b"", timestamp=now):
      msg = messaging.new_message(camera.ROAD_TOPIC, valid=True)
      data = msg.qNarrowRoadEncodeData
      data.idx.timestampEof = timestamp
      data.idx.encodeId = number
      data.idx.type = "qcameraH264"
      data.idx.flags = camera.KEYFRAME if header else 0
      data.data = b"frame"
      data.header = header
      return msg.as_reader()

    replies = [frame(0), frame(1, b"key"), frame(2), frame(4), frame(5),
               frame(6, b"old", now - camera.MAX_FRAME_AGE_NS), frame(7, b"new")]
    with (patch.object(messaging, "sub_sock"), patch.object(messaging, "recv_one_or_none", side_effect=replies),
          patch.object(camera.os.path, "exists", return_value=True)):
      reader = camera.RoadFrames()
      self.assertEqual([reader.latest() for _ in replies],
                       [None, (now, b"keyframe"), (now, b"frame"), None, None, None, (now, b"newframe")])

  def test_frames_subscribe_only_once_the_encoder_made_its_queue(self):
    # As root, subscribing first would leave the encoder (the comma user) unable to publish.
    with (patch.object(messaging, "sub_sock") as subscribe, patch.object(messaging, "recv_one_or_none", return_value=None),
          patch.object(camera.os.path, "exists", return_value=False) as exists):
      reader = camera.RoadFrames("livestreamCabinEncodeData")
      self.assertIsNone(reader.latest())
      subscribe.assert_not_called()
      exists.assert_called_with(camera.queue_path("livestreamCabinEncodeData"))
      exists.return_value = True
      self.assertIsNone(reader.latest())
      self.assertIsNone(reader.latest())
      subscribe.assert_called_once_with("livestreamCabinEncodeData", conflate=True)
