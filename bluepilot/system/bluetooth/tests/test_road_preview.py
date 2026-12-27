import io
import os
from pathlib import Path
import tempfile
from threading import Event
import unittest
from unittest.mock import Mock, patch

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.backend import companion_download as download
from bluepilot.backend.companion_preview import RoadPreparation, VideoStream
from bluepilot.backend.companion_preview_cache import PreviewCache


class TestRoadPreview(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(download.setup, "STATE", self.root))
    self.enterContext(patch.object(download, "ROUTES_DIR", self.root))
    self.enterContext(patch.object(download, "PREVIEWS", PreviewCache()))
    self.enterContext(patch.object(download, "ROAD", RoadPreparation()))
    self.addCleanup(download.ROAD.finish)
    self.parked = self.enterContext(patch.object(download.pairing, "parked", return_value=True))
    self.clip = "sample--0"
    (self.root / self.clip).mkdir()
    self.source = self.root / self.clip / "fcamera.hevc"
    self.source.write_bytes(b"recording")
    self.movie = b"\0\0\0\x18ftypisom" + os.urandom(2 * VideoStream.BLOCK + 1)

  def test_short_final_block_and_unlinked_movie_work_with_existing_phone_decoder(self):
    path = self.root / "video.mp4"
    path.write_bytes(self.movie)
    key = os.urandom(32)
    with download._clip_bytes(path) as data:
      path.unlink()
      stream = VideoStream(data, key, download.DOWNLOAD_AAD)
      output = io.BytesIO()
      stream.send(output, self.parked)
      body = output.getvalue()
      self.assertEqual(len(body), len(stream))
      self.assertEqual(AESGCM(key).decrypt(body[:12], body[12:], download.DOWNLOAD_AAD), self.movie)

  def test_driving_during_playback_stops_the_response_before_the_next_block(self):
    output = io.BytesIO()
    key = os.urandom(32)
    stream = VideoStream(self.movie, key, download.DOWNLOAD_AAD)
    stream.send(output, Mock(side_effect=[True, False]))
    body = output.getvalue()
    self.assertEqual(len(body), VideoStream.BLOCK + 12)
    with self.assertRaises(InvalidTag):
      AESGCM(key).decrypt(body[:12], body[12:], download.DOWNLOAD_AAD)

  def test_foreground_request_shares_one_encode_and_checks_for_replacement(self):
    preview = download.CameraPreview("front")
    running, resume = Event(), Event()
    self.addCleanup(resume.set)

    def encode(clip, path, camera, units, **kwargs):
      running.set()
      resume.wait(2)
      path.write_bytes(self.movie)

    with (patch.object(download, "full_resolution_available", return_value=True),
          patch.object(download, "package_clip", side_effect=encode) as package):
      download.ROAD.start(self.clip, lambda cancel: download._prepare_road(self.clip, cancel))
      self.assertTrue(running.wait(2))
      resume.set()
      for _ in range(2):
        key = os.urandom(32)
        body = download.encrypted_clip(self.clip, key, preview)
        self.assertEqual(AESGCM(key).decrypt(body[:12], body[12:], download.DOWNLOAD_AAD), self.movie)
      self.assertEqual(package.call_count, 1)
      self.source.write_bytes(b"different")
      download.encrypted_clip(self.clip, key, preview)
      self.assertEqual(package.call_count, 2)

  def test_quick_seeks_replace_only_the_pending_minute_and_keep_one_encoder(self):
    started, resume = Event(), Event()
    self.addCleanup(resume.set)
    calls = []

    def first(cancelled):
      started.set()
      resume.wait(2)
      calls.append(("first", cancelled.is_set()))

    download.ROAD.start("first", first)
    self.assertTrue(started.wait(2))
    download.ROAD.start("intermediate", lambda cancel: calls.append(("intermediate", cancel.is_set())))
    download.ROAD.start("latest", lambda cancel: calls.append(("latest", cancel.is_set())))
    download.ROAD.start("latest", lambda cancel: calls.append(("duplicate", cancel.is_set())))
    self.assertEqual(calls, [])
    resume.set()
    download.ROAD.finish("latest")
    self.assertEqual(calls, [("first", True), ("latest", False)])

  def test_other_camera_cancels_speculation_and_parking_is_rechecked(self):
    running = Event()
    stopped = Event()

    def encode(clip, path, camera, units, *, can_continue):
      running.set()
      if download.ROAD.cancel.wait(2) and not can_continue():
        stopped.set()
      path.write_bytes(self.movie)

    with (patch.object(download, "full_resolution_available", return_value=True),
          patch.object(download, "package_clip", side_effect=encode) as package):
      download.ROAD.start(self.clip, lambda cancel: download._prepare_road(self.clip, cancel))
      self.assertTrue(running.wait(2))
      download.ROAD.finish("sample--1")
      self.assertTrue(stopped.is_set())
      self.assertEqual(download.PREVIEWS.usage()["count"], 0)
      self.parked.return_value = False
      download._prepare_road(self.clip, Event())
      self.assertEqual(package.call_count, 1)

  def test_only_authorized_low_bandwidth_playback_can_request_advance_preparation(self):
    handler = Mock(headers={"X-BluePilot-Prepare-Road": "1"})
    with (patch.object(download, "redeem_clip", side_effect=PermissionError),
          patch.object(download.ROAD, "start") as start):
      download.send_companion_download(handler)
      start.assert_not_called()
    with (patch.object(download, "redeem_clip", return_value=(self.clip, os.urandom(32), None, None)),
          patch.object(download, "encrypted_clip", return_value=VideoStream(self.movie, os.urandom(32), download.DOWNLOAD_AAD)),
          patch.object(download.route_power, "note"), patch.object(download.ROAD, "start") as start):
      download.send_companion_download(handler)
      start.assert_called_once()
      self.assertEqual(start.call_args.args[0], self.clip)

  def test_stuck_background_encoder_releases_slot_and_does_not_publish_a_movie(self):
    with (patch.object(download, "full_resolution_available", return_value=True),
          patch.object(download, "FFMPEG_BINARY", "ffmpeg"),
          patch.object(download, "transcode_parked", side_effect=download.subprocess.TimeoutExpired("encoder", 12)) as run):
      download.ROAD.start(self.clip, lambda cancel: download._prepare_road(self.clip, cancel))
      download.ROAD.finish(self.clip)
      self.assertEqual(run.call_args.kwargs["timeout"], 12)
      self.assertEqual(download.PREVIEWS.usage()["count"], 0)
      self.assertTrue(download.ENCODE_SLOT.acquire(blocking=False))
      download.ENCODE_SLOT.release()

  def test_both_devices_bound_encoder_memory_in_a_scope(self):
    for model in ("comma tizi", "comma mici"):
      with (self.subTest(model=model), patch.object(download.setup, "read", return_value=model),
            patch.object(download, "FFPROBE_BINARY", "ffprobe"), patch.object(download.os, "access", return_value=True),
            patch.object(download.os, "geteuid", return_value=0), patch.object(Path, "exists", return_value=True),
            patch.object(download.subprocess, "Popen") as launch, patch.object(download.route_power, "note")):
        self.assertTrue(download.full_resolution_available())
        launch.return_value.__enter__.return_value.wait.return_value = 0
        download.transcode_parked([str(download.ENCODERD), "--clip"], worker=True, timeout=download.ROAD_PREPARE_TIMEOUT)
        command = launch.call_args.args[0]
        self.assertIn("--scope", command)
        self.assertIn("MemoryMax=96M", command)
        self.assertIn("RuntimeMaxSec=12s", command)
        self.assertIn("TimeoutStopSec=1s", command)
        self.assertIn("BindsTo=" + download.setup.COMPANION_UNIT, command)
