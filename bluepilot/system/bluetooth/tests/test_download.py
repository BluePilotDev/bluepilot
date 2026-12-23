import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, patch
from uuid import uuid4

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.backend import companion_download, config
from bluepilot.backend.companion_preview_cache import PreviewCache
from bluepilot.system.bluetooth import bond, pairing, setup


class TestCompanionDownload(unittest.TestCase):
  def setUp(self):
    directory = self.enterContext(tempfile.TemporaryDirectory())
    self.root = Path(directory)
    self.enterContext(patch.object(setup, "STATE", self.root))
    self.enterContext(patch.object(bond, "BOND_FILE", self.root / "bond.json"))
    self.enterContext(patch.object(pairing, "PARAMS", self.root))
    self.enterContext(patch.object(pairing, "LOCK", self.root / "pairing.lock"))
    self.enterContext(patch.object(companion_download, "GRANT", self.root / "download.json"))
    self.enterContext(patch.object(companion_download, "PREVIEWS", PreviewCache()))
    self.parked = self.enterContext(patch.object(pairing, "parked", return_value=True))
    (self.root / "IsOffroad").write_text("1")
    self.identity = bond.enroll(uuid4())
    self.clip = self.root / "2026-11-21--08-12-00--3"
    self.clip.mkdir()

  def test_download_grant_matches_the_selected_clip_and_can_only_be_redeemed_once(self):
    grant = companion_download.grant_clip(self.clip, self.identity)
    self.assertEqual(companion_download.GRANT.stat().st_mode & 0o777, 0o600)
    with self.assertRaises(PermissionError):
      companion_download.redeem_clip(f"Bearer {'A' * 43}")
    clip, key, bounds, units = companion_download.redeem_clip(f"Bearer {grant['token']}")
    self.assertEqual(clip, self.clip.name)
    self.assertIsNone(bounds)
    self.assertIsNone(units)
    self.assertEqual(key.hex(), grant["key"])
    with self.assertRaises(PermissionError):
      companion_download.redeem_clip(f"Bearer {grant['token']}")

  def test_share_original_log_seals_exact_bytes_and_rejects_replacement(self):
    source = self.clip / "qlog.zst"
    expected = b"original recording log"
    source.write_bytes(expected)
    with patch.object(companion_download, "ROUTES_DIR", self.root):
      log = companion_download.route_log(self.clip, "qlog")
      grant = companion_download.grant_clip(self.clip, self.identity, log)
      self.assertEqual(grant["log"], {"name": "qlog.zst", "bytes": len(expected)})
      name, key, bounds, units = companion_download.redeem_clip(f"Bearer {grant['token']}")
      sealed = companion_download.encrypted_clip(name, key, bounds, units)
      self.assertEqual(AESGCM(key).decrypt(sealed[:12], sealed[12:], companion_download.LOG_AAD + b"qlog.zst"), expected)
      with self.assertRaises(InvalidTag):
        AESGCM(key).decrypt(sealed[:12], sealed[12:], companion_download.DOWNLOAD_AAD)
      with self.assertRaises(PermissionError):
        companion_download.redeem_clip(f"Bearer {grant['token']}")
      replacement = self.clip / "next"
      replacement.write_bytes(expected)
      replacement.replace(source)
      with self.assertRaises(FileNotFoundError):
        companion_download.encrypted_clip(name, key, bounds, units)
      source.unlink()
      source.symlink_to(setup.BOOT_ID)
      self.assertIsNone(companion_download.route_log(self.clip, "qlog"))
      with self.assertRaises(FileNotFoundError):
        companion_download.encrypted_clip(name, key, bounds, units)
      source.unlink()
      with source.open("wb") as file:
        file.truncate(companion_download.MAX_CLIP_BYTES + 1)
      self.assertIsNone(companion_download.route_log(self.clip, "qlog"))

  def test_original_file_larger_than_clip_limit_round_trips_over_one_time_grants(self):
    size = companion_download.MAX_CLIP_BYTES + 71
    source = self.clip / "rlog.zst"
    source.write_bytes(os.urandom(size))
    self.assertIsNone(companion_download.route_log(self.clip, "rlog"))
    result = bytearray()
    with patch.object(companion_download, "ROUTES_DIR", self.root):
      for part in range(5):
        chunk = companion_download.original_chunk(self.clip, source.name, part)
        grant = companion_download.grant_clip(self.clip, self.identity, chunk)
        header = f"Bearer {grant['token']}"
        name, key, bounds, units = companion_download.redeem_clip(header)
        with self.assertRaises(PermissionError):
          companion_download.redeem_clip(header)
        sealed = companion_download.encrypted_clip(name, key, bounds, units)
        self.assertLessEqual(len(sealed), companion_download.ORIGINAL_CHUNK + 28)
        aad = f"BluePilot Companion v1 original\0{name}/rlog.zst\0{chunk.version}\0{part}".encode()
        result.extend(AESGCM(key).decrypt(sealed[:12], sealed[12:], aad))
        with self.assertRaises(InvalidTag):
          AESGCM(key).decrypt(sealed[:12], sealed[12:], aad + b"1")
      self.assertEqual(result, source.read_bytes())
      with self.assertRaises(ValueError):
        companion_download.original_chunk(self.clip, source.name, 5)
      with self.assertRaises(ValueError):
        companion_download.original_chunk(self.clip, "../qlog")
      source.unlink()
      source.symlink_to(setup.BOOT_ID)
      with self.assertRaises(ValueError):
        companion_download.original_chunk(self.clip, source.name)
      with self.assertRaises(FileNotFoundError):
        companion_download.encrypted_clip(name, key, bounds, units)

  def test_trimmed_download_grant_contains_a_bounded_recording_range(self):
    grant = companion_download.grant_clip(self.clip, self.identity, (16, 38))
    _, _, bounds, _ = companion_download.redeem_clip(f"Bearer {grant['token']}")
    self.assertEqual(bounds, (16, 38))
    for invalid in ((-1, 10), (16, 18), (300, 512), (None, 30)):
      with self.assertRaises(ValueError):
        companion_download.grant_clip(self.clip, self.identity, invalid)

  def test_overlay_grant_requires_bounded_full_log_and_keeps_units(self):
    with self.assertRaises(ValueError):
      companion_download.grant_clip(self.clip, self.identity, (16, 38), "metric")
    (self.clip / "rlog.zst").write_bytes(b"recording")
    with self.assertRaises(ValueError):
      companion_download.grant_clip(self.clip, self.identity, overlay_units="metric")
    grant = companion_download.grant_clip(self.clip, self.identity, (16, 38), "metric")
    self.assertEqual(companion_download.redeem_clip(f"Bearer {grant['token']}")[2:], ((16, 38), "metric"))

  def test_span_packages_each_segment_from_its_current_mounted_root(self):
    external = self.root / "external"
    second = external / "2026-11-21--08-12-00--4"
    second.mkdir(parents=True)
    for clip in (self.clip, second):
      (clip / "qcamera.ts").write_bytes(b"recording")
      (clip / "rlog.zst").write_bytes(b"full log")
    span = companion_download.ClipSpan(((self.clip.name, 1180, 1200), (second.name, 0, 20)))
    output = self.root / "trim.mp4"
    with (patch.object(companion_download, "ROUTES_DIR", self.root),
          patch.object(companion_download, "external_recording_root", return_value=external) as mounted,
          patch.object(companion_download, "FFMPEG_BINARY", "ffmpeg"),
          patch.object(companion_download, "transcode_parked", side_effect=lambda *_args, **_kwargs: output.write_bytes(b"\0\0\0\x18ftypisom")) as render):
      companion_download.validate_overlay(self.clip, span, "metric")
      companion_download.package_clip(self.clip.name, output, span, "metric")
      self.assertEqual(render.call_args.args[0][-6:], [str(self.clip / "qcamera.ts"), "1180", "1200", str(second / "qcamera.ts"), "0", "20"])
      moved = external / self.clip.name
      self.clip.rename(moved)
      companion_download.package_clip(self.clip.name, output, span)
      self.assertEqual(render.call_args.args[0][-6], str(moved / "qcamera.ts"))
      mounted.return_value = None
      with self.assertRaises(FileNotFoundError):
        companion_download.package_clip(self.clip.name, output, span)

  def test_span_grant_validates_camera_timing_and_keeps_the_exact_frame_plan(self):
    next_clip = self.root / "2026-11-21--08-12-00--4"
    next_clip.mkdir()
    clips = {3: (self.clip, ["lq"]), 4: (next_clip, ["lq"])}
    first = SimpleNamespace(frame_counts={"lq": 1200}, windows={"lq": (1_000_000_000, 61_000_000_000)})
    second = SimpleNamespace(frame_counts={"lq": 400}, windows={"lq": (61_003_000_000, 81_003_000_000)})
    with patch.object(companion_download, "recorded_clip", side_effect=[first, second]):
      bounds = companion_download.span_for_recording(clips, 3, 1100, 4, 80)
    grant = companion_download.grant_clip(self.clip, self.identity, bounds)
    self.assertEqual(grant["parts"], [[3, 1100, 1200], [4, 0, 80]])
    self.assertTrue(grant["render"])
    self.assertEqual(companion_download.redeem_clip(f"Bearer {grant['token']}")[2:], (bounds, None))
    second.windows["lq"] = (61_300_000_000, 81_300_000_000)
    with patch.object(companion_download, "recorded_clip", side_effect=[first, second]), self.assertRaisesRegex(ValueError, "gap"):
      companion_download.span_for_recording(clips, 3, 1100, 4, 80)
    with patch.object(companion_download, "recorded_clip", return_value=first), self.assertRaisesRegex(ValueError, "missing"):
      companion_download.span_for_recording({3: clips[3]}, 3, 1100, 4, 80)

  def test_original_camera_uses_hardware_bounds_and_retries_a_large_output(self):
    camera = self.clip / "ecamera.hevc"
    camera.write_bytes(b"wide road input")
    span = companion_download.ClipSpan(((self.clip.name, 101, 151),), "wide")
    result = b"\0\0\0\x18ftypisom"
    commands = []

    def encode(args, *, worker):
      self.assertTrue(worker)
      commands.append(args)
      output = Path(args[2])
      if len(commands) == 1:
        with output.open("wb") as file:
          file.truncate(companion_download.MAX_CLIP_BYTES + 1)
      else:
        output.write_bytes(result)

    with (patch.object(companion_download, "ROUTES_DIR", self.root),
          patch.object(companion_download, "full_resolution_available", return_value=True),
          patch.object(companion_download, "transcode_parked", side_effect=encode),
          patch.object(companion_download.subprocess, "check_output", return_value=b"50\n")):
      key = bytes(range(32))
      sealed = companion_download.encrypted_clip(self.clip.name, key, span)
    self.assertEqual(AESGCM(key).decrypt(sealed[:12], sealed[12:], companion_download.DOWNLOAD_AAD), result)
    for args in commands:
      self.assertEqual(args[3:5], ["5.055", "2.490"])
      self.assertEqual(args[-1], str(camera))
    self.assertEqual([args[6] for args in commands], ["6000000", "3000000"])
    with self.assertRaises(ValueError):
      companion_download.grant_clip(self.clip, self.identity, span, "metric")

  def test_camera_preview_uses_the_recorded_track_and_accepts_a_short_segment(self):
    camera = self.clip / "ecamera.hevc"
    camera.write_bytes(b"wide road input")
    preview = companion_download.CameraPreview("wide")
    grant = companion_download.grant_clip(self.clip, self.identity, preview)
    self.assertEqual((grant["camera"], grant["render"]), ("wide", True))
    name, key, bounds, overlay = companion_download.redeem_clip("Bearer " + grant["token"])
    self.assertEqual((bounds, overlay), (preview, None))
    data = b"\0\0\0\x18ftypisom"

    def encode(args, *, worker):
      self.assertTrue(worker)
      self.assertEqual(args[3:7], ["0.005", "59.990", "--bitrate", str(companion_download.PREVIEW_BITRATE)])
      self.assertEqual(args[-1], str(camera))
      Path(args[2]).write_bytes(data)

    with (patch.object(companion_download, "ROUTES_DIR", self.root),
          patch.object(companion_download, "full_resolution_available", return_value=True),
          patch.object(companion_download, "transcode_parked", side_effect=encode),
          patch.object(companion_download.subprocess, "check_output", return_value=b"87\n")):
      sealed = companion_download.encrypted_clip(name, key, bounds)
    self.assertEqual(AESGCM(key).decrypt(sealed[:12], sealed[12:], companion_download.DOWNLOAD_AAD), data)

  def test_preview_reuses_encoding_and_reseals_each_download_until_the_source_changes(self):
    camera = self.clip / "ecamera.hevc"
    camera.write_bytes(b"wide source")
    preview = companion_download.CameraPreview("wide")
    first_key, next_key = bytes(range(32)), bytes(reversed(range(32)))

    def package(clip, output, bounds, units):
      self.assertEqual((clip, bounds, units), (self.clip.name, preview, None))
      output.write_bytes(b"\0\0\0\x18ftypisom" + camera.read_bytes())

    def open_payload(key):
      reply = companion_download.encrypted_clip(self.clip.name, key, preview)
      return AESGCM(key).decrypt(reply[:12], reply[12:], companion_download.DOWNLOAD_AAD)

    with (patch.object(companion_download, "ROUTES_DIR", self.root),
          patch.object(companion_download, "package_clip", side_effect=package) as encode):
      first = open_payload(first_key)
      self.assertTrue(companion_download.ENCODE_SLOT.acquire(blocking=False))
      try:
        self.assertEqual(open_payload(next_key), first)
      finally:
        companion_download.ENCODE_SLOT.release()
      encode.assert_called_once()
      previous = camera.stat()
      camera.write_bytes(b"replacement")
      os.utime(camera, ns=(previous.st_atime_ns, previous.st_mtime_ns))
      self.assertEqual(camera.stat().st_size, previous.st_size)
      self.assertNotEqual(open_payload(next_key), first)
      self.assertEqual(encode.call_count, 2)
      companion_download.PREVIEWS.clear()
      open_payload(next_key)
      self.assertEqual(encode.call_count, 3)
      camera.unlink()
      with self.assertRaises(FileNotFoundError):
        open_payload(next_key)

  def test_preview_cache_evicts_least_recent_files_to_hold_its_byte_budget(self):
    cache = PreviewCache(byte_limit=4)
    first = ("recording--0", "front", b"first")
    wide = ("recording--0", "wide", b"wide")
    final = ("recording--1", "front", b"last")
    cache.put(first, b"aa")
    cache.put(wide, b"bb")
    self.assertEqual(cache.get(first), b"aa")
    cache.put(final, b"cc")
    self.assertIsNone(cache.get(wide))
    self.assertEqual(cache.get(first), b"aa")
    self.assertEqual(cache.get(final), b"cc")

  def test_leaving_parked_state_or_forgetting_the_phone_invalidates_download_access(self):
    grant = companion_download.grant_clip(self.clip, self.identity)
    self.parked.return_value = False
    (self.root / "IsOffroad").write_text("0")
    with self.assertRaises(PermissionError):
      companion_download.redeem_clip(f"Bearer {grant['token']}")
    with self.assertRaises(PermissionError):
      bond.revoke()
    self.parked.return_value = True
    (self.root / "IsOffroad").write_text("1")
    bond.revoke()
    with self.assertRaises(PermissionError):
      companion_download.redeem_clip(f"Bearer {grant['token']}")

  def test_trim_stops_the_encoder_when_the_device_leaves_parked_state(self):
    process = MagicMock()
    process.poll.return_value = None
    process.wait.side_effect = companion_download.subprocess.TimeoutExpired(["ffmpeg"], .25)
    self.parked.side_effect = [True, True, False]
    with patch.object(companion_download.subprocess, "Popen") as start:
      start.return_value.__enter__.return_value = process
      with self.assertRaises(PermissionError):
        companion_download.transcode_parked(["ffmpeg"])
    process.kill.assert_called_once()

  def test_leaving_parked_state_stops_an_overlay_and_both_encoders(self):
    process = MagicMock(pid=123)
    process.poll.return_value = None
    process.wait.side_effect = companion_download.subprocess.TimeoutExpired(["python"], .25)
    self.parked.side_effect = [True, True, False]
    with (patch.object(companion_download.subprocess, "Popen") as start,
          patch.object(companion_download.os, "killpg") as kill):
      start.return_value.__enter__.return_value = process
      with self.assertRaises(PermissionError):
        companion_download.transcode_parked(["python"], worker=True)
    self.assertTrue(start.call_args.kwargs["start_new_session"])
    self.assertTrue((start.call_args.kwargs["cwd"] / "bluepilot/backend/companion_overlay.py").is_file())
    kill.assert_called_once_with(123, companion_download.signal.SIGKILL)

  def test_recording_is_encrypted_and_rejects_symlinks(self):
    source = self.clip / "qcamera.ts"
    source.write_bytes(b"recording input")
    expected = b"\0\0\0\x18ftypisom"
    key = bytes(range(32))
    with (patch.object(companion_download, "ROUTES_DIR", self.root),
          patch.object(companion_download, "FFMPEG_BINARY", "ffmpeg"),
          patch.object(companion_download, "transcode_parked", side_effect=lambda args: Path(args[-1]).write_bytes(expected))):
      result = companion_download.encrypted_clip(self.clip.name, key)
      self.assertNotIn(expected, result)
      self.assertEqual(AESGCM(key).decrypt(result[:12], result[12:], companion_download.DOWNLOAD_AAD), expected)
      source.unlink()
      source.symlink_to(setup.BOOT_ID)
      with self.assertRaises(FileNotFoundError):
        companion_download.encrypted_clip(self.clip.name, key)


  def test_media_tools_are_available_to_the_parked_service_without_a_venv_path(self):
    from ffmpeg import BIN_DIR

    with patch.dict(os.environ, {"PATH": "/bin"}), patch.object(config.shutil, "which", return_value=None):
      self.assertEqual(config._find_media_tool("ffmpeg"), str(Path(BIN_DIR) / "ffmpeg"))
      self.assertEqual(config._find_media_tool("ffprobe"), str(Path(BIN_DIR) / "ffprobe"))
