from pathlib import Path
import tempfile
import unittest

from bluepilot.backend.recording_storage import review_storage, volume_identity


class TestRecordingStorage(unittest.TestCase):
  def test_counts_segment_copies_and_regular_files_on_each_volume(self):
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    internal, external = root / "internal", root / "external"
    route = "2026-01-01--12-00-00"
    first, duplicate, second = internal / f"{route}--0", external / f"{route}--0", external / f"{route}--1"
    for segment, footage in ((first, b"first"), (duplicate, b"copy"), (second, b"second")):
      segment.mkdir(parents=True)
      (segment / "qcamera.ts").write_bytes(footage)
    (duplicate / "rlog.lock").touch()
    (first / "symlink").symlink_to(second / "qcamera.ts")
    (internal / f"{route}--2").symlink_to(second, target_is_directory=True)
    sibling = external / f"{route}1--0"
    sibling.mkdir()
    (sibling / "qcamera.ts").write_bytes(b"another drive")

    report = review_storage(internal, external, route, {0, 1, 2}, lambda: None, opened_external_volume=volume_identity(external))
    self.assertEqual(report, {"route": route, "segments": 2, "missing": 1, "partial": True, "sources": [
      {"source": "internal", "copies": 1, "bytes": 5, "locked": 0},
      {"source": "external", "copies": 2, "bytes": 10, "locked": 1},
    ]})
    self.assertEqual((second / "qcamera.ts").read_bytes(), b"second")

  def test_reports_a_partial_inventory_for_an_unavailable_volume(self):
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    route = "2026-01-01--12-00-00"
    recorded = root / f"{route}--0"
    recorded.mkdir()
    (recorded / "qlog").write_bytes(b"fixture")
    report = review_storage(root, root / "detached", route, {0, 1}, lambda: None, opened_external_volume=None)
    self.assertEqual(report["missing"], 1)
    self.assertTrue(report["partial"])
    self.assertEqual(report["sources"], [{"source": "internal", "copies": 1, "bytes": 7, "locked": 0}])

  def test_a_detached_duplicate_volume_still_makes_the_review_partial(self):
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    internal, external = root / "internal", root / "external"
    route = "2026-01-01--12-00-00"
    for source in (internal, external):
      (source / f"{route}--0").mkdir(parents=True)
    attached = volume_identity(external)
    complete = review_storage(internal, external, route, {0}, lambda: None, opened_external_volume=attached)
    self.assertFalse(complete["partial"])
    detached = review_storage(internal, None, route, {0}, lambda: None, opened_external_volume=attached)
    self.assertEqual(detached["missing"], 0)
    self.assertTrue(detached["partial"])
