from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from uuid import uuid4

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from bluepilot.backend import companion_download as download, companion_exports as exports
from bluepilot.backend.companion_preview_cache import PreviewCache
from bluepilot.system.bluetooth import bond, pairing, setup, storage

VIDEO = b"\0\0\0\x18ftypisom"


class TestDurableExports(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(setup, "STATE", self.root))
    self.enterContext(patch.object(bond, "BOND_FILE", self.root / "bond.json"))
    self.enterContext(patch.object(pairing, "LOCK", self.root / "pairing.lock"))
    self.enterContext(patch.object(pairing, "parked", return_value=True))
    self.enterContext(patch.object(download, "GRANT", self.root / "grant.json"))
    self.enterContext(patch.object(exports, "resume"))
    self.identity = bond.enroll(uuid4())
    self.clip = self.root / "recording--0"
    self.span = download.ClipSpan(((self.clip.name, 10, 90),))

  def test_resume_and_retry_delivery_without_reencoding(self):
    self.assertEqual(exports.submit(17, self.span, self.clip, self.identity, None)["state"], "queued")
    self.assertEqual(exports.submit(17, self.span, self.clip, self.identity, None)["id"], 17)
    first = exports._take()
    self.assertEqual(first["state"], "encoding")
    resumed = exports._take()
    self.assertEqual(resumed, first)
    self.assertEqual(exports.list_exports(self.identity)["jobs"][0]["state"], "encoding")

    def encode(_clip, path, _span, _units, *, can_continue):
      self.assertTrue(can_continue())
      path.write_bytes(VIDEO)

    with patch.object(exports, "package_clip", side_effect=encode) as render:
      exports._render(resumed)
      self.assertEqual(exports.list_exports(self.identity)["jobs"][0]["state"], "ready")
      for _ in range(2):
        grant = download.grant_clip(self.clip, self.identity, export_id=17)
        header = "Bearer " + grant["token"]
        clip, key, bounds, overlay = download.redeem_clip(header)
        sealed = download.encrypted_clip(clip, key, bounds, overlay)
        self.assertEqual(AESGCM(key).decrypt(sealed[:12], sealed[12:], download.DOWNLOAD_AAD), VIDEO)
        with self.assertRaises(PermissionError):
          download.redeem_clip(header)
      render.assert_called_once()
    exports.finish(17, self.identity, saved=True)
    self.assertEqual(exports.list_exports(self.identity)["jobs"][0]["state"], "saved")
    self.assertFalse(exports._path(17, "mp4").exists())

  def test_the_onroad_screen_needs_the_full_log_and_renders_in_its_own_scope(self):
    routes = self.root / "routes"
    part = routes / self.clip.name
    part.mkdir(parents=True)
    self.enterContext(patch.object(download, "ROUTES_DIR", routes))
    self.enterContext(patch.object(download, "external_recording_root", return_value=None))
    self.enterContext(patch.object(download, "FFMPEG_BINARY", "ffmpeg"))
    with self.assertRaisesRegex(ValueError, "full log"):
      exports.submit(18, self.span, self.clip, self.identity, None, render="onroad")
    with self.assertRaises(ValueError):
      exports.submit(18, self.span, self.clip, self.identity, "metric", render="onroad")
    (part / "rlog.zst").write_bytes(b"log")
    (part / "fcamera.hevc").write_bytes(b"video")
    job = exports.submit(18, self.span, self.clip, self.identity, None, render="onroad")
    self.assertTrue(job["onroad"])
    self.assertFalse(job["drivingOverlay"])
    # The same identifier with another style is a different export.
    with self.assertRaises(ValueError):
      exports.submit(18, self.span, self.clip, self.identity, None)

    def run(command, *, worker, timeout, can_continue):
      self.assertTrue(worker and can_continue())
      self.assertEqual(timeout, download.ONROAD_RENDER_TIMEOUT)
      self.assertEqual(tuple(command[:len(download.ONROAD_SCOPE)]), download.ONROAD_SCOPE)
      self.assertEqual(command[-2:], ["front", f"{part}:10:90"])
      Path(command[-3]).write_bytes(VIDEO)

    with patch.object(download, "transcode_parked", side_effect=run) as transcode:
      exports._render(exports._take())
    transcode.assert_called_once()
    self.assertEqual(exports.list_exports(self.identity)["jobs"][0]["state"], "ready")

  def test_onroad_render_arguments_are_bounded_segment_ranges(self):
    from bluepilot.backend import companion_onroad

    parts = companion_onroad.parse_parts(["/data/a--1:10:90", "/data/a--2:0:1200"])
    self.assertEqual([(str(path), start, end) for path, start, end in parts], [("/data/a--1", 10, 90), ("/data/a--2", 0, 1200)])
    for bad in (["/data/a--1:90:10"], ["/data/a--1:0:1201"], []):
      with self.assertRaises(ValueError):
        companion_onroad.parse_parts(bad)

  def test_onroad_render_draws_the_road_view_of_the_comma_that_recorded_it(self):
    from bluepilot.backend import companion_onroad

    four = companion_onroad.screen_for("mici")
    self.assertEqual((four.view, four.width, four.height), ("MiciAugmentedRoadViewBP", 536, 240))
    self.assertNotIn("BIG", four.environment)  # the comma four's layout
    three_x = companion_onroad.screen_for("tizi")
    self.assertEqual((three_x.view, three_x.width, three_x.height, three_x.environment["BIG"]), ("AugmentedRoadViewBP", 1080, 540, "1"))
    self.assertEqual(companion_onroad.screen_for("pc"), three_x)
    for screen in (four, three_x):  # H.264 takes even sizes
      self.assertEqual((screen.width % 2, screen.height % 2), (0, 0))

  def test_onroad_render_reads_the_low_res_videos_size(self):
    from bluepilot.backend import companion_onroad

    # ffprobe lists a qcamera.ts stream once for each MPEG-TS program it is in
    with patch.object(companion_onroad.subprocess, "check_output", return_value="526,330\n\n526,330\n"):
      self.assertEqual(companion_onroad._size("ffprobe", Path("qcamera.ts")), (526, 330))
    with patch.object(companion_onroad.subprocess, "check_output", return_value="1928,1208\n"):
      self.assertEqual(companion_onroad._size("ffprobe", Path("fcamera.hevc")), (1928, 1208))

  def test_onroad_render_leaves_the_commas_own_screen_alone(self):
    from bluepilot.backend import companion_onroad
    from openpilot.common.hardware import HARDWARE

    with patch.object(HARDWARE, "set_screen_brightness", create=True) as brightness, \
         patch.object(HARDWARE, "set_display_power", create=True) as power:
      with companion_onroad._screen_untouched():
        HARDWARE.set_screen_brightness(30)
        HARDWARE.set_display_power(False)
      brightness.assert_not_called()
      power.assert_not_called()
      HARDWARE.set_screen_brightness(70)  # back to the real call afterwards
      brightness.assert_called_once_with(70)

  def test_acknowledging_an_earlier_job_keeps_a_replacement_file(self):
    exports.submit(17, self.span, self.clip, self.identity, None)
    job = exports._take()
    job["state"] = "ready"
    exports._write(job)
    media = exports._path(17, "mp4")
    media.write_bytes(VIDEO)
    with self.assertRaises(FileNotFoundError):
      exports.finish(17, self.identity, saved=True, expected_created=job["created"] - 1)
    self.assertEqual(media.read_bytes(), VIDEO)
    self.assertEqual(exports.list_exports(self.identity)["jobs"][0]["state"], "ready")
    for _ in range(2):
      exports.finish(17, self.identity, saved=True, expected_created=job["created"])
    self.assertFalse(media.exists())

  def test_cancel_during_encoding_and_forget(self):
    grant = download.grant_clip(self.clip, self.identity)
    exports.submit(18, self.span, self.clip, self.identity, None)
    job = exports._take()

    def encode(_clip, path, _span, _units, *, can_continue):
      path.write_bytes(VIDEO)
      exports.finish(18, self.identity, saved=False)
      self.assertFalse(can_continue())
      raise PermissionError("Canceled")

    with patch.object(exports, "package_clip", side_effect=encode):
      exports._render(job)
    self.assertEqual(exports.list_exports(self.identity)["jobs"][0]["state"], "canceled")
    self.assertFalse(exports._path(18, "encoding.mp4").exists())
    bond.forget(self.identity)
    new_phone = bond.enroll(uuid4())
    with self.assertRaises(PermissionError):
      exports.list_exports(self.identity)
    self.assertEqual(exports.list_exports(new_phone)["jobs"], [])
    self.assertFalse(exports._path(18).exists())
    with self.assertRaises(PermissionError):
      download.redeem_clip("Bearer " + grant["token"])

  def test_each_phone_keeps_its_own_exports_and_grants(self):
    other = bond.enroll(self.identity.service)
    exports.submit(17, self.span, self.clip, self.identity, None)
    exports.submit(18, self.span, self.clip, other, None)
    self.assertEqual([job["id"] for job in exports.list_exports(self.identity)["jobs"]], [17])
    self.assertEqual([job["id"] for job in exports.list_exports(other)["jobs"]], [18])
    # One phone can't take over or finish the other's export by its identifier
    with self.assertRaisesRegex(ValueError, "in use"):
      exports.submit(18, self.span, self.clip, self.identity, None)
    with self.assertRaises(FileNotFoundError):
      exports.finish(18, self.identity, saved=False)
    self.assertEqual(exports.list_exports(other)["jobs"][0]["state"], "queued")

    # Both phones hold a download grant at once
    first = download.grant_clip(self.clip, self.identity)
    second = download.grant_clip(self.clip, other)
    self.assertEqual(download.redeem_clip("Bearer " + first["token"])[0], self.clip.name)
    with self.assertRaises(PermissionError):
      download.redeem_clip("Bearer " + first["token"])
    third = download.grant_clip(self.clip, self.identity)

    # Forgetting one phone drops its exports and grant, not the other phone's
    bond.forget(other)
    with self.assertRaises(PermissionError):
      download.redeem_clip("Bearer " + second["token"])
    self.assertEqual([job["id"] for job in exports.list_exports(self.identity)["jobs"]], [17])
    self.assertFalse(exports._path(18).exists())
    self.assertEqual(download.redeem_clip("Bearer " + third["token"])[0], self.clip.name)

  def test_the_encoder_takes_every_paired_phone_s_queue(self):
    other = bond.enroll(self.identity.service)
    exports.submit(18, self.span, self.clip, other, None)
    job = exports._take()
    self.assertEqual(job["id"], 18)

    def encode(_clip, path, _span, _units, *, can_continue):
      self.assertTrue(can_continue())
      bond.forget(other)
      self.assertFalse(can_continue())
      raise PermissionError("Forgotten")

    with patch.object(exports, "package_clip", side_effect=encode):
      exports._render(job)
    self.assertFalse(exports._path(18, "mp4").exists())

  def test_storage_reports_owned_ready_exports_and_only_clears_preview_memory(self):
    exports.submit(20, self.span, self.clip, self.identity, None)
    ready = exports._take()
    exports.submit(21, self.span, self.clip, self.identity, None)
    ready["state"] = "ready"
    exports._path(20, "mp4").write_bytes(VIDEO)
    exports._write(ready)
    other = {**ready, "id": 22, "bond": ready["bond"] + 1}
    exports._path(22, "mp4").write_bytes(VIDEO)
    exports._write(other)
    self.clip.mkdir()
    (self.clip / "qcamera.ts").write_bytes(b"recording")
    cache = PreviewCache(byte_limit=50)
    cache.put(("key", "front", b"hash"), b"preview")
    with patch.object(storage, "PREVIEWS", cache):
      initial = storage.report(self.identity)
      self.assertEqual(initial["readyExports"], {"count": 1, "bytes": len(VIDEO)})
      self.assertEqual(initial["previews"], {"count": 1, "bytes": 7, "limit": 50})
      with download.DOWNLOAD_SLOT:
        busy = storage.report(self.identity, clear_previews=True)
      self.assertTrue(busy["busy"])
      self.assertEqual(busy["previews"], initial["previews"])
      cleared = storage.report(self.identity, clear_previews=True)
      self.assertEqual(cleared["cleared"], {"count": 1, "bytes": 7})
      self.assertEqual(cleared["previews"], {"count": 0, "bytes": 0, "limit": 50})
      self.assertEqual(cleared["readyExports"], initial["readyExports"])
      with self.assertRaises(PermissionError):
        storage.report(None, clear_previews=True)
      with patch.object(pairing, "parked", return_value=False), self.assertRaises(PermissionError):
        storage.report(self.identity, clear_previews=True)
    self.assertEqual(exports._path(20, "mp4").read_bytes(), VIDEO)
    self.assertEqual(exports._path(22, "mp4").read_bytes(), VIDEO)
    self.assertTrue(exports._path(21).exists())
    self.assertEqual((self.clip / "qcamera.ts").read_bytes(), b"recording")
