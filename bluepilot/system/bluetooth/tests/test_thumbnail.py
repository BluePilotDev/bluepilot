from io import BytesIO
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from PIL import Image
import zstandard

from bluepilot.backend.companion import MAX_THUMBNAIL_BYTES, clip_thumbnail, route_thumbnail
from openpilot.cereal import log


class TestRouteThumbnail(unittest.TestCase):
  def test_thumbnail_comes_from_the_named_recording_qlog(self):
    route = "2026-12-07--09-00-00"
    with tempfile.TemporaryDirectory() as temp:
      root = Path(temp)
      first = root / f"{route}--0"
      second = root / f"{route}--1"
      first.mkdir()
      second.mkdir()
      output = BytesIO()
      Image.new("RGB", (480, 270), (57, 122, 206)).save(output, "JPEG")
      event = log.Event.new_message()
      event.init("thumbnail").thumbnail = output.getvalue()
      (second / "qlog.zst").write_bytes(zstandard.compress(event.to_bytes()))
      result = route_thumbnail(root, route)
      self.assertIsNotNone(result)
      self.assertIsNone(clip_thumbnail(first))
      self.assertEqual(clip_thumbnail(second), result)
      self.assertLessEqual(len(result), MAX_THUMBNAIL_BYTES)
      with Image.open(BytesIO(result)) as preview:
        self.assertEqual(preview.size, (144, 81))
      self.assertIsNone(route_thumbnail(root, "2026-12-07--12-00-00"))

  def test_finds_a_later_preview_and_uses_only_a_current_road_cache(self):
    route = "2026-12-07--09-00-00"
    with tempfile.TemporaryDirectory() as temp:
      root = Path(temp)
      for number in range(8):
        (root / f"{route}--{number}").mkdir()
      first = root / f"{route}--0"
      (first / "dcamera.hevc").touch()
      cache = root / f"{route}.jpg"
      preview = Image.new("RGB", (480, 270), (57, 122, 206))
      with patch("bluepilot.backend.companion.THUMBNAIL_CACHE", root):
        preview.save(cache, "JPEG")
        self.assertIsNone(route_thumbnail(root, route))
        front = first / "fcamera.hevc"
        front.touch()
        os.utime(cache, (1, 1))
        os.utime(front, (2, 2))
        self.assertIsNone(route_thumbnail(root, route))
        preview.save(cache, "JPEG")
        os.utime(cache, (3, 3))
        self.assertIsNotNone(route_thumbnail(root, route))
        cache.unlink()
        output = BytesIO()
        preview.save(output, "JPEG")
        event = log.Event.new_message()
        event.init("thumbnail").thumbnail = output.getvalue()
        (root / f"{route}--7" / "qlog.zst").write_bytes(zstandard.compress(event.to_bytes()))
        self.assertIsNotNone(route_thumbnail(root, route))
