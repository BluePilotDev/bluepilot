"""One authenticated, local WebRTC viewer of the existing road encoder."""
import asyncio
from concurrent.futures import Future
import hmac
from ipaddress import IPv4Address
import json
import os
import re
import secrets
import sys
from threading import Event, Lock, Thread
import time

ROAD_TOPIC = "qNarrowRoadEncodeData"
HD_ATTRIBUTE = "a=x-bp-road:hd"
OFFER_SECONDS = 25
MAX_SIGNAL_BYTES = 16 * 1024
MAX_FRAME_AGE_NS = 500_000_000
KEYFRAME = 0x8
SIGNAL_DOMAIN = b"BluePilot Companion camera v1 "
OVERLAY_LABEL = "overlay"
MAX_OVERLAY_QUEUED = 4  # about 20 KB of frames waiting (one is about 5 KB)
OVERLAY_RETRY_SECONDS = 1.


def signal_proof(key, label, nonce, sdp):
  return hmac.digest(key, SIGNAL_DOMAIN + label + b"\0" + bytes.fromhex(nonce) + sdp.encode(), "sha256").hex()


def prepare_offer(sdp, phone):
  """Accept one receive-only H.264 track, and at most one data channel section for BP view's onroad data, and use the
  authenticated client's LAN address for ICE."""
  address = str(IPv4Address(phone))
  lines = sdp.splitlines()
  media = [line for line in lines if line.startswith("m=")]
  video = [line for line in media if line.startswith("m=video ")]
  data = [line for line in media if line.startswith("m=application ") and line.split()[-1] == "webrtc-datachannel"]
  # A data channel section's direction means nothing (RFC 8841), and some offerers write a=sendrecv there; everywhere
  # else, the session and the video section together say recvonly once and nothing else.
  directed, section = [], None
  for line in lines:
    if line.startswith("m="):
      section = line
    elif section not in data and line in ("a=recvonly", "a=sendrecv", "a=sendonly", "a=inactive"):
      directed.append(line)
    elif section in data and line in ("a=recvonly", "a=sendonly", "a=inactive"):
      directed.append(line)
  if len(video) != 1 or len(data) > 1 or len(media) != len(video) + len(data) or directed != ["a=recvonly"]:
    raise ValueError("Offer must request one receive-only video track")
  codecs = set(video[0].split()[3:])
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
  candidates = list(dict.fromkeys(candidates))  # a bundled offer repeats them in each section
  if not candidates or len(candidates) > 16:
    raise ValueError("Offer needs local Wi-Fi candidates")
  payload_type = next(iter(formats))
  return "\r\n".join([*local, *candidates, "a=end-of-candidates", ""]), payload_type, formats[payload_type]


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

  def require_keyframe(self):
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


class PreferredRoadFrames:
  """Keep qcamera flowing during encoder startup. Switch only on a newer keyframe on the same camera clock."""

  def __init__(self):
    from bluepilot.system.bluetooth import parked_cameras

    self._request = parked_cameras.request
    self._standard = RoadFrames()
    self._hd = RoadFrames(parked_cameras.TOPICS["road"])
    self._ask_at = 0.
    self._deadline = time.monotonic() + 8.
    self._last = -1
    self._pause_until = 0.

  def latest(self):
    now = time.monotonic()
    if self._hd is not None:
      if now >= self._deadline:
        self._hd = None  # stop refreshing the shared encoder lease, leave other viewers alone
        if self._standard is None:
          self._standard = RoadFrames()  # require a fresh standard keyframe on fallback
      else:
        if now >= self._ask_at:
          self._ask_at = now + 1.
          try:
            self._request(limited=False)
          except OSError:
            pass  # optional encoder unavailable
        frame = self._hd.latest()
        if frame and frame[0] > self._last:
          self._standard = None
          self._deadline = now + 1.2
          self._last = frame[0]
          return frame
        if frame:
          # A delayed IDR must not be followed by a P frame from a different encode.
          self._hd.require_keyframe()
          # The higher bitrate encoder may trail qcamera. Leave one GOP for a newer HD keyframe.
          self._pause_until = now + .35
          if self._standard is not None:
            self._standard.require_keyframe()
    if self._standard is not None and now >= self._pause_until:
      frame = self._standard.latest()
      if frame and frame[0] > self._last:
        self._last = frame[0]
        return frame
      if frame:
        self._standard.require_keyframe()
    return None


class OnroadSender:
  """BP view's onroad data on the data channel the phone opened, one message per new model frame, keyed to the video
  frame's RTP timestamp. Display only: nothing comes back from the phone.

  A data fault stops the data for this stream and never the video. This binding's buffered_amount() crashes the
  process, and a Python callback on the channel can deadlock against send(), so backpressure comes from send() itself:
  it returns False when a message had to queue behind others. After MAX_OVERLAY_QUEUED of those in a row, frames are
  dropped and one is tried each OVERLAY_RETRY_SECONDS until the queue has drained."""

  def __init__(self, channel, source=None):
    self.channel = channel
    self.source = source
    self.queued = 0
    self.retry_at = 0.
    self.stopped = False
    self.sent_at = None

  def fresh(self, now):
    # This is sender health, not proof of presentation on the remote display.
    return not self.stopped and not self.queued and self.sent_at is not None and 0 <= now - self.sent_at < 1.

  def tick(self, first_timestamp, start_timestamp, clock):
    if self.stopped:
      return
    try:
      now = time.monotonic()
      if self.queued >= MAX_OVERLAY_QUEUED and now < self.retry_at:
        return
      if self.source is None:
        if not self.channel.is_open():
          return
        from bluepilot.system.bluetooth.onroad_frame import OnroadSource

        self.source = OnroadSource()
      camera_time = self.source.poll()
      if camera_time is None:
        return
      if not self.channel.is_open():
        self.sent_at = None
        return
      rtp = None
      if first_timestamp is not None:
        rtp = (start_timestamp + (camera_time - first_timestamp) * clock // 1_000_000_000) & 0xFFFFFFFF
      message = self.source.message(rtp)
      if message is None:
        return
      if self.channel.send(json.dumps(message, separators=(",", ":"))):
        self.queued = 0
        self.sent_at = now
      else:
        self.queued += 1
        self.retry_at = now + OVERLAY_RETRY_SECONDS
    except Exception as exc:  # the video must outlive any data fault
      self.stopped = True
      print(f"companion camera: onroad data stopped: {exc!r}", file=sys.stderr)


def wants_high_res(offer, topic):
  return topic == ROAD_TOPIC and HD_ATTRIBUTE in offer.splitlines() and "m=application " in offer


async def stream_road(offer, payload, profile, address, authorized, answer, topic=ROAD_TOPIC, first_frame_seconds=12, tick=None,
                      replay=None):
  from libdatachannel import (Configuration, Description, FrameInfo, H264RtpPacketizer, NalUnit, PeerConnection,
                             RtcpNackResponder, RtcpSrReporter, RtpPacketizationConfig)

  # The authenticated SDP extension belongs only to the onroad road grant. Parked and other cameras keep their topic.
  high_res = wants_high_res(offer, topic)
  if high_res:
    offer = offer.replace(HD_ATTRIBUTE + "\r\n", "")

  config = Configuration()
  config.bind_address = address
  config.ice_servers = []
  config.disable_auto_negotiation = True
  config.force_media_transport = True
  peer = PeerConnection(config)
  overlay = []

  def on_data_channel(channel):
    # BP view's onroad data goes on the road stream's first "overlay" channel; any other channel is left unused.
    if topic == ROAD_TOPIC and not overlay and channel.label() == OVERLAY_LABEL:
      overlay.append(channel if replay is not None else OnroadSender(channel))

  peer.on_data_channel(on_data_channel)
  started = time.monotonic()
  sent = 0
  # BP view is on the phone while its frames go out: the comma's own screen dims (bpview_streaming.py)
  from bluepilot.system.bluetooth.bpview_streaming import StreamingBeat
  showing = StreamingBeat()
  ending = "not negotiated"
  try:
    description = Description(offer, Description.Type.Offer)
    remote_media = next((m for m in map(description.media, range(description.media_count()))
                         if isinstance(m, Description.Media) and m.type() == "video"), None)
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

    if replay is not None:
      # A recording never reads the live queues or marks the comma's own screen as streaming.
      def ready():
        return track.is_open() and bool(overlay) and overlay[0].is_open()

      def send(data, timestamp):
        nonlocal sent
        track.send_frame(data, FrameInfo(timestamp))
        sent += 1

      ending = "parked playback ended"
      await replay.stream(ready, authorized, lambda: overlay[0], send, rtp.start_timestamp, clock)
      return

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
          source = PreferredRoadFrames() if high_res else RoadFrames(topic)
        if overlay:
          overlay[0].tick(first_timestamp, rtp.start_timestamp, clock)
        if frame := source.latest():
          timestamp, data = frame
          if first_timestamp is None:
            first_timestamp = timestamp
          pts = (timestamp - first_timestamp) * clock // 1_000_000_000
          track.send_frame(data, FrameInfo((rtp.start_timestamp + pts) & 0xFFFFFFFF))
          sent += 1
          if overlay and overlay[0].fresh(time.monotonic()):
            showing.beat()
          else:
            showing.end()
          ending = "no new frame for 3s"
          deadline = time.monotonic() + 3
          continue
      await asyncio.sleep(.01)
    if peer.state() in closed:
      ending = "the phone's side closed"
  finally:
    from bluepilot.system.bluetooth import link_log

    showing.end()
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
  def __init__(self, authorized, offer_seconds=OFFER_SECONDS, topic=ROAD_TOPIC, first_frame_seconds=12, tick=None, replay=None):
    self.replay = replay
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
                                self.topic, self._first_frame_seconds, self._tick, self.replay))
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
