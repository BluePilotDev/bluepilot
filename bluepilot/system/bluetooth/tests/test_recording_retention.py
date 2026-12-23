from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import unittest
from unittest.mock import patch

from bluepilot.system import recording_retention
from openpilot.system.loggerd import deleter


class TestCompanionRecordingCleanup(unittest.TestCase):
  def test_cleanup_uses_current_priority_for_the_whole_drive(self):
    with TemporaryDirectory() as directory:
      root = Path(directory) / "logs"
      drive = "2025-01-01--13-00-00"
      first = root / f"{drive}--0"
      later = root / f"{drive}--4"
      other = root / "2025-01-02--14-00-00--0"
      for segment in (first, later, other):
        segment.mkdir(parents=True)
      with (patch.object(recording_retention, "MARKERS", Path(directory) / "priority"),
            patch.object(deleter.Paths, "log_root", return_value=str(root)),
            patch.object(deleter, "get_available_bytes", return_value=0),
            patch.object(deleter, "get_available_percent", return_value=0)):
        segments = [first.name, later.name, other.name]
        self.assertEqual(deleter.get_preserved_segments(segments), set())
        self.assertTrue(recording_retention.prioritize(drive, True))
        self.assertEqual(deleter.deleter_step(), (True, str(other)))
        self.assertTrue(first.exists() and later.exists())
        self.assertFalse(recording_retention.prioritize(drive, False))
        self.assertEqual(deleter.get_preserved_segments(segments[:2]), set())
        self.assertEqual(deleter.deleter_step(), (True, str(first)))

  def test_external_cleanup_retains_an_older_prioritized_recording(self):
    with TemporaryDirectory() as directory:
      root = Path(directory) / "internal"
      external = Path(directory) / "external"
      drive = "2025-01-01--13-00-00"
      prioritized = external / f"{drive}--3"
      standard = external / "2025-01-02--14-00-00--0"
      moving = root / "2025-01-03--15-00-00--0"
      for segment in (prioritized, standard, moving):
        segment.mkdir(parents=True)
      done = Event()
      with (patch.object(recording_retention, "MARKERS", Path(directory) / "priority"),
            patch.object(deleter.Paths, "log_root", return_value=str(root)),
            patch.object(deleter.Paths, "log_root_external", return_value=str(external)),
            patch.object(Path, "is_mount", return_value=True),
            patch.object(deleter, "get_available_bytes", return_value=0),
            patch.object(deleter, "get_available_percent", return_value=0),
            patch.object(done, "wait", side_effect=lambda _: done.set())):
        self.assertTrue(recording_retention.prioritize(drive, True))
        deleter.deleter_thread(done)
        self.assertTrue(prioritized.is_dir())
        self.assertFalse(standard.exists())
        self.assertTrue((external / moving.name).is_dir())

  def test_cleanup_skips_a_route_that_disappeared_after_listing(self):
    with TemporaryDirectory() as directory:
      root = Path(directory)
      missing = root / "2025-01-01--13-00-00--0"
      remaining = root / "2025-01-02--13-00-00--0"
      remaining.mkdir()
      with (patch.object(recording_retention, "MARKERS", root / "priority"),
            patch.object(deleter.Paths, "log_root", return_value=str(root)),
            patch.object(deleter, "listdir_by_creation", return_value=[missing.name, remaining.name]),
            patch.object(deleter, "get_available_bytes", return_value=0),
            patch.object(deleter, "get_available_percent", return_value=0)):
        self.assertEqual(deleter.deleter_step(), (True, str(remaining)))
        self.assertFalse(remaining.exists())
