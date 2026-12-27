"""One authenticated, local WebRTC viewer of the existing road encoder."""
import asyncio
from collections import deque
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
# The phone can draw on the wide road camera too: with HD, the video follows the comma's own choice of road camera.
WIDE_ATTRIBUTE = "a=x-bp-road:wide"
OFFER_SECONDS = 25
MAX_SIGNAL_BYTES = 16 * 1024
MAX_FRAME_AGE_NS = 500_000_000
KEYFRAME = 0x8
SIGNAL_DOMAIN = b"BluePilot Companion camera v1 "
OVERLAY_LABEL = "overlay"
MAX_OVERLAY_QUEUED = 4  # about 20 KB of frames waiting (one is about 5 KB)
OVERLAY_RETRY_SECONDS = 1.
DISPLAY_SECONDS = 1.5  # measured from sending the displayed frame, never from receiving a delayed reply
FRAMES_KEPT = 40  # two seconds of sent video frames, at 20 a second
MATCH_NS = 25_000_000  # half a frame at 20 Hz; the road and wide cameras' frames of one moment are much closer
HOLD_SECONDS = .25  # how long a model frame's data waits for its video frame to go out
WAITING = object()  # VideoFrames.frame_for: the frame may still go out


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

  camera = "road"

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
  """Keep qcamera flowing during encoder startup. Switch only on a newer keyframe on the same camera clock.

  With wide (the phone draws on the wide road camera too), the HD video follows `wide`, which the caller sets: the
  livestream wide encode while it is set, the narrow one otherwise, each switch made on a newer keyframe of the camera
  switched to, so the phone's decoder never gets a frame that refers to the other camera's. There is no wide qcamera
  encode: before HD starts and after it falls back, the video is the road camera's. `camera` names the camera of the
  frame returned last, "road" or "wide"."""

  def __init__(self, wide=False):
    from bluepilot.system.bluetooth import parked_cameras

    self._request = parked_cameras.request
    self._standard = RoadFrames()
    self._hd = RoadFrames(parked_cameras.TOPICS["road"])
    self._wide = RoadFrames(parked_cameras.TOPICS["wide"]) if wide else None
    self._showing = None  # the HD encode going out, once one is
    self.wide = False
    self.camera = "road"
    self._ask_at = 0.
    self._deadline = time.monotonic() + 8.
    self._last = -1
    self._pause_until = 0.
    self._hold_until = 0.

  def _next(self, frames, frame):
    """Whether a frame may go out: newer than the last sent, and of a later moment when it is the other camera's, so
    no moment is sent twice and the RTP clock never steps back."""
    camera = "wide" if frames is self._wide else "road"
    return frame[0] > self._last + (MATCH_NS if camera != self.camera else 0)

  def _send(self, frames, frame, now):
    self._showing = frames
    self.camera = "wide" if frames is self._wide else "road"
    self._standard = None
    self._deadline = now + 1.2
    self._last = frame[0]
    return frame

  def latest(self):
    now = time.monotonic()
    if self._hd is not None:
      if now >= self._deadline:
        self._hd = self._wide = self._showing = None  # stop refreshing the shared encoder lease, leave other viewers alone
        if self._standard is None:
          self._standard = RoadFrames()  # require a fresh standard keyframe on fallback
      else:
        if now >= self._ask_at:
          self._ask_at = now + 1.
          try:
            self._request(limited=False)
          except OSError:
            pass  # optional encoder unavailable
        wanted = self._wide if self.wide and self._wide is not None else self._hd
        frames = wanted
        if self._showing is not None and wanted is not self._showing:
          # Until the wanted camera has a newer keyframe, the one going out keeps going.
          frame = wanted.latest()
          if frame and self._next(wanted, frame):
            self._showing.require_keyframe()
            return self._send(wanted, frame, now)
          if frame:
            # A keyframe of a moment already sent: the encoder finished it after the other camera's frame. Hold the
            # camera going out for one GOP, so that the next keyframe is the newer.
            wanted.require_keyframe()
            self._hold_until = now + .35
          if now < self._hold_until:
            return None
          frames = self._showing
        frame = frames.latest()
        if frame and self._next(frames, frame):
          return self._send(frames, frame, now)
        if frame:
          # A delayed IDR must not be followed by a P frame from a different encode.
          frames.require_keyframe()
          # The higher bitrate encoder may trail qcamera. Leave one GOP for a newer HD keyframe.
          self._pause_until = now + .35
          if self._standard is not None:
            self._standard.require_keyframe()
    if self._standard is not None and now >= self._pause_until:
      frame = self._standard.latest()
      if frame and frame[0] > self._last:
        self._last = frame[0]
        self.camera = "road"
        return frame
      if frame:
        self._standard.require_keyframe()
    return None


class VideoFrames:
  """The video's RTP clock and the frames lately sent on it, so that each onroad message names the video frame it
  belongs to. With cameras (the video can be the wide road camera's), the RTP timestamp's lowest bit says which camera
  a frame came from, 0 the road camera and 1 the wide: one 90 kHz tick, and the phone knows the camera of the picture on
  its screen even before that frame's message comes."""

  def __init__(self, start, clock, cameras=False):
    self.start = start
    self.clock = clock
    self.cameras = cameras
    self.first = None
    self.camera = "road"  # of the frame sent last
    self.switches = 0
    self._sent = deque(maxlen=FRAMES_KEPT)  # (camera time, rtp, camera)

  def rtp(self, timestamp, camera="road"):
    """The RTP timestamp of camera time `timestamp` (ns) on this video, or None before its first frame."""
    if self.first is None:
      return None
    rtp = (self.start + (timestamp - self.first) * self.clock // 1_000_000_000) & 0xFFFFFFFF
    return rtp & ~1 | (camera == "wide") if self.cameras else rtp

  def send(self, timestamp, camera="road"):
    """Notes a frame going out; returns its RTP timestamp."""
    if self.first is None:
      self.first = timestamp
    elif camera != self.camera:
      self.switches += 1
    self.camera = camera
    rtp = self.rtp(timestamp, camera)
    self._sent.append((timestamp, rtp, camera))
    return rtp

  def frame_for(self, camera_time):
    """The (rtp, camera) of the frame sent for the moment `camera_time` (the road and wide cameras' frames of one moment
    differ by a little); None if the video went on past that moment without one; WAITING while it may still go out."""
    near = min(self._sent, key=lambda sent: abs(sent[0] - camera_time), default=None)
    if near is not None and abs(near[0] - camera_time) <= MATCH_NS:
      return near[1], near[2]
    if self._sent and self._sent[-1][0] > camera_time:
      return None
    return WAITING


class OnroadSender:
  """BP view's onroad data on the data channel the phone opened, one message per new model frame, keyed to the video
  frame's RTP timestamp. The only replies used are display receipts for recent frames and a hidden notice.

  With cameras, a model frame's message waits (up to HOLD_SECONDS) for its video frame to go out, then takes that
  frame's RTP timestamp and names its camera: the wide camera's frame of a moment has its own camera time, a little off
  the road camera's that the model frame carries.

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
    self._display_seq = 0
    self._receipts = deque(maxlen=FRAMES_KEPT)
    self._shown_at = None
    self._radar_until = 0.
    self._waiting = None  # (camera time, give up at) of a model frame waiting for its video frame

  def fresh(self, now):
    # This is sender health, not proof of presentation on the remote display.
    return not self.stopped and not self.queued and self.sent_at is not None and 0 <= now - self.sent_at < 1.

  def presenting(self, now):
    """Poll on the sending thread. Never install a Python callback that can contend with send().

    Receipts are specific to this channel and single use. A hidden page, a missing receipt or an
    older app leaves the comma's normal view on. Limit work per video frame even on a noisy channel.
    """
    if not self.fresh(now):
      self._receipts.clear()
      self._shown_at = None
      self._radar_until = 0.
      return False
    try:
      for _ in range(4):
        reply = self.channel.receive()
        if reply is None:
          break
        if reply == "hidden":
          self._receipts.clear()
          self._shown_at = None
          self._radar_until = 0.
        elif reply == "radar:all":
          # Read-only interest in the existing stream. This never acknowledges a displayed frame.
          self._radar_until = now + DISPLAY_SECONDS
        elif isinstance(reply, str) and len(reply) <= 16:
          for index, (expected, sent_at) in enumerate(self._receipts):
            if reply == expected:
              self._shown_at = sent_at
              for _ in range(index + 1):
                self._receipts.popleft()
              break
    except Exception:  # an unavailable receive path must never interrupt live video or telemetry
      self._receipts.clear()
      self._shown_at = None
    return self._shown_at is not None and 0 <= now - self._shown_at < DISPLAY_SECONDS

  def wide_road(self, wide):
    """Whether the video should be the wide road camera's now, by the comma's own rule (onroad_frame.wide_road), given
    whether it is meant to be. The road camera's once the data has stopped: without it the phone can't tell them apart."""
    if self.stopped or self.source is None:
      return False
    try:
      return bool(self.source.wide_road(wide))
    except Exception as exc:  # the video must outlive any data fault
      self.stopped = True
      print(f"companion camera: onroad data stopped: {exc!r}", file=sys.stderr)
      return False

  def tick(self, video):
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
      if self._waiting is None:
        camera_time = self.source.poll()
        if camera_time is None:
          return
        self._waiting = (camera_time, now + HOLD_SECONDS)
      camera_time, give_up = self._waiting
      sent = video.frame_for(camera_time) if video.cameras else None
      if sent is WAITING and now < give_up:
        return
      self._waiting = None
      if not self.channel.is_open():
        self.sent_at = None
        return
      if sent is None or sent is WAITING:
        sent = video.rtp(camera_time, video.camera), video.camera
      rtp, camera = sent
      if now < self._radar_until:
        message = self.source.message(rtp, camera if video.cameras else None, radar_debug=True)
      else:
        message = self.source.message(rtp, camera) if video.cameras else self.source.message(rtp)
      if message is None:
        return
      self._display_seq += 1
      message["displaySeq"] = self._display_seq
      if self.channel.send(json.dumps(message, separators=(",", ":"))):
        self._receipts.append((f"shown:{self._display_seq}", now))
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


def wants_cameras(offer, topic):
  """The phone can draw on the wide road camera too. Only the HD stream can switch: there is no wide qcamera encode."""
  return wants_high_res(offer, topic) and WIDE_ATTRIBUTE in offer.splitlines()


async def stream_road(offer, payload, profile, address, authorized, answer, topic=ROAD_TOPIC, first_frame_seconds=12, tick=None,
                      replay=None):
  from libdatachannel import (Configuration, Description, FrameInfo, H264RtpPacketizer, NalUnit, PeerConnection,
                             RtcpNackResponder, RtcpSrReporter, RtpPacketizationConfig)

  # The authenticated SDP extension belongs only to the onroad road grant. Parked and other cameras keep their topic.
  high_res = wants_high_res(offer, topic)
  cameras = wants_cameras(offer, topic)
  if high_res:
    offer = offer.replace(HD_ATTRIBUTE + "\r\n", "").replace(WIDE_ATTRIBUTE + "\r\n", "")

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
  # Metering and the eGPU badge follow the stream, even in PiP. Only display receipts change the local screen.
  from bluepilot.system.bluetooth.bpview_streaming import PRESENTING, StreamingBeat
  streaming = StreamingBeat()
  showing = StreamingBeat(PRESENTING)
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
    video = VideoFrames(rtp.start_timestamp, clock, cameras)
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
          source = PreferredRoadFrames(cameras) if high_res else RoadFrames(topic)
        if overlay:
          overlay[0].tick(video)
          if cameras and isinstance(source, PreferredRoadFrames):
            # The comma's choice of road camera, made here so that the phone's picture switches with the comma's view.
            source.wide = overlay[0].wide_road(source.wide)
        if frame := source.latest():
          timestamp, data = frame
          track.send_frame(data, FrameInfo(video.send(timestamp, source.camera)))
          sent += 1
          now = time.monotonic()
          if overlay and overlay[0].fresh(now):
            streaming.beat(now)
          else:
            streaming.end()
          if overlay and overlay[0].presenting(now):
            showing.beat(now)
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
    streaming.end()
    try:
      state = str(peer.state()).rsplit(".", 1)[-1]
      track_open = track.is_open() if "track" in locals() else False
    except Exception:  # a binding fault must not hide the stream's end
      state, track_open = "unknown", False
    track_state = "open" if track_open else "never opened" if not sent else "closed"
    switches = f", {video.switches} road/wide camera switches" if "video" in locals() and video.cameras else ""
    link_log.note(f"camera stream ended after {time.monotonic() - started:.1f}s: {ending}; peer {state}, " +
                  f"track {track_state}, {sent} frames sent{switches}")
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
        # The stream's buffers are freed now (the loop and the peer are gone) but stay in this thread's arena: hand them
        # back, or a few streams in a row fill the service's 128 MiB (heap.py)
        from bluepilot.system.bluetooth import heap
        heap.release()

    try:
      Thread(target=run, name="companion-camera", daemon=True).start()
      sdp = answer.result(timeout=6)
    except (OSError, RuntimeError, TypeError, ValueError, ImportError) as exc:
      self.close()
      raise OSError("The road camera could not be started") from exc
    return {"sdp": sdp, "proof": signal_proof(self.key, b"answer", nonce, sdp)}
