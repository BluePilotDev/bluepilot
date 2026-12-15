"""One authenticated, local WebRTC viewer of the existing road encoder."""
import asyncio
from concurrent.futures import Future
import hmac
from ipaddress import IPv4Address
import os
import re
import secrets
import sys
from threading import Event, Lock, Thread
import time

ROAD_TOPIC = "qNarrowRoadEncodeData"
OFFER_SECONDS = 25
MAX_SIGNAL_BYTES = 16 * 1024
MAX_FRAME_AGE_NS = 500_000_000
KEYFRAME = 0x8
SIGNAL_DOMAIN = b"BluePilot Companion camera v1 "


def signal_proof(key, label, nonce, sdp):
  return hmac.digest(key, SIGNAL_DOMAIN + label + b"\0" + bytes.fromhex(nonce) + sdp.encode(), "sha256").hex()


def prepare_offer(sdp, phone):
  """Accept one receive-only H.264 track and use the authenticated client's LAN address for ICE."""
  address = str(IPv4Address(phone))
  lines = sdp.splitlines()
  media = [line for line in lines if line.startswith("m=")]
  if (len(media) != 1 or not media[0].startswith("m=video ") or lines.count("a=recvonly") != 1
      or any(line in ("a=sendrecv", "a=sendonly", "a=inactive") for line in lines)):
    raise ValueError("Offer must request one receive-only video track")
  codecs = set(media[0].split()[3:])
  h264 = {line[9:].split()[0] for line in lines if re.fullmatch(r"a=rtpmap:[0-9]+ H264/90000", line, re.I)}
  formats = {}
  for line in lines:
    match = re.fullmatch(r"a=fmtp:([0-9]+) ([A-Za-z0-9=;\-]+)", line)
    if match and match[1] in codecs & h264 and "packetization-mode=1" in match[2].split(";"):
      formats[int(match[1])] = match[2]
  if not formats:
    raise ValueError("Offer needs H.264 packetization mode 1")

  local = []
  candidates = []
  for line in lines:
    if line.startswith("a=candidate:"):
      parts = line.split()
      if (len(parts) >= 8 and parts[1] == "1" and parts[2].lower() == "udp" and parts[6:8] == ["typ", "host"]
          and parts[3].isdigit() and parts[5].isdigit() and 0 < int(parts[5]) <= 65535):
        parts[4] = address
        candidates.append(" ".join(parts[:8]))
    elif line.startswith("c=IN IP"):
      local.append(f"c=IN IP4 {address}")
    elif line != "a=end-of-candidates" and not line.startswith("a=remote-candidates:"):
      local.append(line)
  if not candidates or len(candidates) > 16:
    raise ValueError("Offer needs local Wi-Fi candidates")
  payload_type = next(iter(formats))
  return "\r\n".join([*local, *dict.fromkeys(candidates), "a=end-of-candidates", ""]), payload_type, formats[payload_type]


def queue_path(topic):
  """The shared-memory file msgq keeps a topic's queue in."""
  base = "/tmp/msgq_" if sys.platform == "darwin" else "/dev/shm/msgq_"
  prefix = os.environ.get("OPENPILOT_PREFIX")
  return f"{base}{prefix}/{topic}" if prefix else base + topic


class RoadFrames:
  """The newest frame of one H.264 encode: the onroad road camera by default, or a parked livestream encode.

  The Companion service runs as root. Subscribing first would create the queue's file as root, and the encoder, which
  runs as the comma user, could then never publish to it: so the subscription waits for the encoder's own file.
  """

  def __init__(self, topic=ROAD_TOPIC):
    from openpilot.cereal import messaging

    self._messaging = messaging
    self._read = messaging.recv_one_or_none
    self._topic = topic
    self._sock = None
    self._previous = None

  def latest(self):
    if self._sock is None:
      if not os.path.exists(queue_path(self._topic)):
        return None
      self._sock = self._messaging.sub_sock(self._topic, conflate=True)
    msg = self._read(self._sock)
    if msg is None or not msg.valid:
      return None
    data = getattr(msg, self._topic)
    idx = data.idx
    age = time.monotonic_ns() - idx.timestampEof
    keyframe = bool(idx.flags & KEYFRAME and data.header)
    continuous = self._previous is not None and idx.encodeId == (self._previous + 1) & 0xFFFFFFFF
    if idx.type != "qcameraH264" or not 0 <= age < MAX_FRAME_AGE_NS or not (keyframe or continuous) or not data.data:
      self._previous = None
      return None
    self._previous = idx.encodeId
    return idx.timestampEof, data.header + data.data


async def stream_road(offer, payload, profile, address, authorized, answer, topic=ROAD_TOPIC, first_frame_seconds=12, tick=None):
  from libdatachannel import (Configuration, Description, FrameInfo, H264RtpPacketizer, NalUnit, PeerConnection,
                             RtcpNackResponder, RtcpSrReporter, RtpPacketizationConfig)

  config = Configuration()
  config.bind_address = address
  config.ice_servers = []
  config.disable_auto_negotiation = True
  config.force_media_transport = True
  peer = PeerConnection(config)
  started = time.monotonic()
  sent = 0
  ending = "not negotiated"
  try:
    description = Description(offer, Description.Type.Offer)
    remote_media = description.media(0)
    if remote_media is None or remote_media.direction() != Description.Direction.RecvOnly:
      raise ValueError("Invalid camera offer")
    peer.set_remote_description(description)
    media = Description.Video(remote_media.mid(), Description.Direction.SendOnly)
    media.add_h264_codec(payload, profile)
    ssrc = secrets.randbits(32)
    media.add_ssrc(ssrc, "bluepilot-road", "bluepilot-road", "road")
    track = peer.add_track(media)
    clock = H264RtpPacketizer.CLOCK_RATE
    rtp = RtpPacketizationConfig(ssrc, "bluepilot-road", payload, clock)
    rtp.start_timestamp = secrets.randbits(32)
    rtp.timestamp = rtp.start_timestamp
    rtp.sequence_number = secrets.randbits(16)
    packetizer = H264RtpPacketizer(NalUnit.Separator.LongStartSequence, rtp, 1200)
    packetizer.add_to_chain(RtcpSrReporter(rtp))
    packetizer.add_to_chain(RtcpNackResponder())
    track.set_media_handler(packetizer)
    peer.set_local_description(Description.Type.Answer)

    deadline = time.monotonic() + 5
    while authorized() and time.monotonic() < deadline:
      if peer.gathering_state() == PeerConnection.GatheringState.Complete:
        local = peer.local_description()
        if local is not None:
          answer.set_result(str(local))
          break
      await asyncio.sleep(.02)
    else:
      ending = "no answer in 5s"
      raise TimeoutError("Could not negotiate the camera connection")

    source = None
    first_timestamp = None
    deadline = time.monotonic() + first_frame_seconds
    recheck = 0.
    closed = {PeerConnection.State.Closed, PeerConnection.State.Failed, PeerConnection.State.Disconnected}
    ending = "no frames sent before the deadline"
    while peer.state() not in closed and (now := time.monotonic()) < deadline:
      if now >= recheck:
        if not authorized() or (tick is not None and not tick()):
          ending = "grant ended"
          break
        recheck = now + .1
      if track.is_open():
        if source is None:
          source = RoadFrames(topic)
        if frame := source.latest():
          timestamp, data = frame
          if first_timestamp is None:
            first_timestamp = timestamp
          pts = (timestamp - first_timestamp) * clock // 1_000_000_000
          track.send_frame(data, FrameInfo((rtp.start_timestamp + pts) & 0xFFFFFFFF))
          sent += 1
          ending = "no new frame for 3s"
          deadline = time.monotonic() + 3
          continue
      await asyncio.sleep(.01)
    if peer.state() in closed:
      ending = "the phone's side closed"
  finally:
    from bluepilot.system.bluetooth import link_log

    try:
      state = str(peer.state()).rsplit(".", 1)[-1]
      track_open = track.is_open() if "track" in locals() else False
    except Exception:  # a binding fault must not hide the stream's end
      state, track_open = "unknown", False
    track_state = "open" if track_open else "never opened" if not sent else "closed"
    link_log.note(f"camera stream ended after {time.monotonic() - started:.1f}s: {ending}; peer {state}, " +
                  f"track {track_state}, {sent} frames sent")
    peer.close()


class CameraGrant:
  def __init__(self, authorized, offer_seconds=OFFER_SECONDS, topic=ROAD_TOPIC, first_frame_seconds=12, tick=None):
    self.topic = topic
    self._first_frame_seconds = first_frame_seconds
    self._tick = tick
    self.key = secrets.token_bytes(32)
    self.expires_at = time.monotonic() + offer_seconds
    self._authorized = authorized
    self._used = False
    self._lock = Lock()
    self._closed = Event()
    # Wi-Fi power save off from now until the grant ends: the phone's offer and the stream come over Wi-Fi
    from bluepilot.system.bluetooth.wifi_awake import hold_for_camera
    hold_for_camera(lambda: not self.expired)

  @property
  def expired(self):
    return self._closed.is_set() or (not self._used and time.monotonic() >= self.expires_at)

  def close(self):
    self._closed.set()

  def negotiate(self, body, phone, address):
    if not isinstance(body, dict) or set(body) != {"sdp", "nonce", "proof"}:
      raise ValueError("Invalid camera offer")
    sdp, nonce, proof = (body[key] for key in ("sdp", "nonce", "proof"))
    if not (isinstance(sdp, str) and 0 < len(sdp) <= MAX_SIGNAL_BYTES and isinstance(nonce, str)
            and re.fullmatch(r"[a-f0-9]{32}", nonce) and isinstance(proof, str) and re.fullmatch(r"[a-f0-9]{64}", proof)):
      raise ValueError("Invalid camera offer")
    if not hmac.compare_digest(proof, signal_proof(self.key, b"offer", nonce, sdp)):
      raise PermissionError("Camera offer could not be authenticated")
    from bluepilot.system.bluetooth import link_log

    try:
      offer, payload, profile = prepare_offer(sdp, phone)
    except ValueError as error:
      link_log.note(f"camera offer from {phone} refused: {error}")
      raise
    candidates = sum(line.startswith("a=candidate:") for line in offer.splitlines())
    data = "yes" if "m=application" in offer else "no"
    link_log.note(f"camera offer from {phone} on {address}: {candidates} host candidates, data channel {data}")
    with self._lock:
      if self._used or self.expired or not self._authorized():
        raise PermissionError("Camera grant expired or used")
      self._used = True
    answer = Future()

    def run():
      try:
        asyncio.run(stream_road(offer, payload, profile, address,
                                lambda: not self._closed.is_set() and self._authorized(), answer,
                                self.topic, self._first_frame_seconds, self._tick))
      except (OSError, RuntimeError, TypeError, ValueError, ImportError) as exc:
        if not answer.done():
          answer.set_exception(exc)
      finally:
        self.close()

    try:
      Thread(target=run, name="companion-camera", daemon=True).start()
      sdp = answer.result(timeout=6)
    except (OSError, RuntimeError, TypeError, ValueError, ImportError) as exc:
      self.close()
      raise OSError("The road camera could not be started") from exc
    return {"sdp": sdp, "proof": signal_proof(self.key, b"answer", nonce, sdp)}
