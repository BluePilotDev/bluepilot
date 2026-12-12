from io import BytesIO
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

from cryptography.hazmat.primitives.ciphers.aead import AESGCM
import numpy as np
from PIL import Image

from bluepilot.system.bluetooth import screen, screen_frames


def framebuffer(width, height):
  """RGBA rows bottom-up, as the UI holds them: the bottom row red, the top row blue."""
  pixels = np.zeros((height, width, 4), np.uint8)
  pixels[..., 3] = 255
  pixels[: height // 2, :, 0] = 255
  pixels[height // 2:, :, 2] = 255
  return pixels


class Handler:
  def __init__(self, path, token=None):
    self.path = path
    self.headers = {"X-Companion-Token": token} if token else {}
    self.server = Mock()
    self.status = None
    self.sent = {}
    self.json = None
    self.wfile = BytesIO()

  def send_json_response(self, data, status=200):
    self.status, self.json = status, data

  def send_response(self, status):
    self.status = status

  def send_header(self, name, value):
    self.sent[name] = value

  def end_headers(self):
    pass


class TestScreenFrames(unittest.TestCase):
  def setUp(self):
    self.directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.frames = str(self.directory / "frames")
    self.request = str(self.directory / "request")

  def test_frames_are_halved_on_the_big_screen_and_read_back_whole(self):
    writer, reader = screen_frames.FrameWriter(self.frames), screen_frames.FrameReader(self.frames)
    self.assertIsNone(reader.read())
    source = framebuffer(2160, 1080)
    writer.write(source, now_ns=7)
    sequence, width, height, stamp, pixels = reader.read()
    self.assertEqual((sequence, width, height, stamp), (2, 1080, 540, 7))
    self.assertEqual(bytes(pixels), source[::2, ::2].tobytes())
    self.assertEqual(os.stat(self.frames).st_mode & 0o777, 0o600)
    writer.write(framebuffer(536, 240))
    self.assertEqual(reader.read()[:3], (4, 536, 240))
    writer.close(remove=True)
    self.assertFalse(os.path.exists(self.frames))
    self.assertIsNone(reader.read())

  def test_a_frame_under_way_is_not_read(self):
    writer, reader = screen_frames.FrameWriter(self.frames), screen_frames.FrameReader(self.frames)
    writer.write(framebuffer(536, 240))
    with open(self.frames, "r+b") as file:
      header = bytearray(file.read(screen_frames.HEADER.size))
      magic, _sequence, width, height, stamp = screen_frames.HEADER.unpack(header)
      file.seek(0)
      file.write(screen_frames.HEADER.pack(magic, 3, width, height, stamp))
    with patch.object(screen_frames.time, "sleep"):
      self.assertIsNone(reader.read())

  def test_request_never_follows_a_link_and_only_root_turns_the_screen_dark(self):
    target = self.directory / "target"
    target.write_text("keep")
    os.symlink(target, self.request)
    screen_frames.request(True, self.request)
    self.assertEqual(target.read_text(), "keep")
    self.assertFalse(os.path.islink(self.request))

    requested = screen_frames.Requested(self.request, root_uid=os.getuid())
    self.assertTrue(requested.poll(0.))
    self.assertTrue(requested.dark)
    stranger = screen_frames.Requested(self.request, root_uid=os.getuid() + 1)
    self.assertTrue(stranger.poll(0.))
    self.assertFalse(stranger.dark)

    screen_frames.request(False, self.request)
    self.assertTrue(requested.poll(1.))
    self.assertFalse(requested.dark)
    screen_frames.request(True, self.request, now_ns=time.monotonic_ns() - int(screen_frames.ACTIVE_SECONDS * 1e9) - 1)
    self.assertFalse(requested.poll(2.))
    self.assertFalse(requested.dark)
    screen_frames.stop(self.request)
    self.assertFalse(requested.poll(3.))
    self.assertFalse(requested.dark)


class TestScreenMirror(unittest.TestCase):
  def setUp(self):
    self.directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.frames = str(self.directory / "frames")
    self.request = str(self.directory / "request")
    self.enterContext(patch.object(screen_frames, "REQUEST", self.request))
    self.enterContext(patch.object(screen, "_READER", screen_frames.FrameReader(self.frames)))
    self.enterContext(patch.object(screen, "_ENCODED", None))
    self.enterContext(patch.dict(screen._GRANTS, clear=True))

  def test_encoded_frames_are_upright_jpegs(self):
    source = framebuffer(64, 32)
    image = Image.open(BytesIO(screen.encode(64, 32, source.tobytes())))
    self.assertEqual((image.format, image.size), ("JPEG", (64, 32)))
    pixels = np.asarray(image.convert("RGB"))
    self.assertGreater(pixels[2, 32, 2], 200)  # blue on top
    self.assertGreater(pixels[29, 32, 0], 200)  # red at the bottom

  def test_frames_go_only_to_a_live_grant_sealed_with_its_key(self):
    authorized = Mock(return_value=True)
    grant = screen.ScreenGrant(authorized)
    handler = Handler("/api/companion/screen?after=0&dark=1", "00" * 32)
    screen.serve_http(handler)
    self.assertEqual(handler.status, 403)
    self.assertFalse(os.path.exists(self.request))

    screen_frames.FrameWriter(self.frames).write(framebuffer(64, 32))
    handler = Handler("/api/companion/screen?after=0&dark=1", grant.token.hex())
    screen.serve_http(handler)
    self.assertEqual(handler.status, 200)
    self.assertEqual(handler.sent["X-Screen-Sequence"], "2")
    handler.server.renew.assert_called_once_with(screen.LEASE_SECONDS)
    body = handler.wfile.getvalue()
    jpeg = AESGCM(grant.key).decrypt(body[:12], body[12:], screen.SCREEN_AAD + (2).to_bytes(8, "big"))
    self.assertEqual(Image.open(BytesIO(jpeg)).format, "JPEG")
    self.assertTrue(screen_frames.ASKED.unpack(Path(self.request).read_bytes())[1])

    with patch.object(screen, "WAIT_SECONDS", 0.05), patch.object(screen.time, "sleep"):
      handler = Handler("/api/companion/screen?after=2", grant.token.hex())
      screen.serve_http(handler)
    self.assertEqual((handler.status, handler.sent["X-Screen"]), (204, "off"))
    self.assertFalse(screen_frames.ASKED.unpack(Path(self.request).read_bytes())[1])

    authorized.return_value = False
    handler = Handler("/api/companion/screen?after=0", grant.token.hex())
    screen.serve_http(handler)
    self.assertEqual(handler.status, 403)

    grant.close()
    self.assertFalse(os.path.exists(self.request))
    handler = Handler("/api/companion/screen?after=0", grant.token.hex())
    screen.serve_http(handler)
    self.assertEqual(handler.status, 403)


if __name__ == "__main__":
  unittest.main()
