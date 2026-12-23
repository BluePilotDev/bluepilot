from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import tempfile
from threading import Event
import unittest
from unittest.mock import patch

from bluepilot.backend import recording_removal
from bluepilot.backend.recording_storage import volume_identity
from bluepilot.system import recording_cleanup


class TestRecordingRemoval(unittest.TestCase):
  def setUp(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.internal, self.external = self.root / "internal", self.root / "external"
    self.route = "2026-01-01--12-00-00"
    self.first = self.segment(self.internal, self.route, 0)
    self.duplicate = self.segment(self.external, self.route, 0)
    self.last = self.segment(self.external, self.route, 1)
    self.other = self.segment(self.internal, f"{self.route}1", 0)
    self.enterContext(patch.object(recording_cleanup, "_lock_path", return_value=self.root / "locks" / "recordings.lock"))

  def segment(self, volume, route, number):
    directory = volume / f"{route}--{number}"
    directory.mkdir(parents=True)
    (directory / "qcamera.ts").write_bytes(b"synthetic clip")
    return directory

  def review(self):
    return recording_removal.prepare_removal(self.internal, self.external, self.route, {0, 1}, lambda: None,
                                             opened_external_volume=volume_identity(self.external))

  def remove(self, review, check=lambda: None, external_root=None):
    return recording_removal.remove_reviewed_recording(self.internal, external_root or (lambda: self.external), review, check)

  def test_removes_only_the_reviewed_drive_across_both_volumes(self):
    review = self.review()
    self.assertEqual(self.remove(review), recording_removal.RemovalResult(3, 3))
    self.assertFalse(any(path.exists() for path in (self.first, self.duplicate, self.last)))
    self.assertTrue(self.other.is_dir())

  def test_a_changed_file_or_a_detached_volume_invalidates_the_review_before_removal(self):
    review = self.review()
    (self.duplicate / "qcamera.ts").write_bytes(b"replacement footage")
    with self.assertRaises(recording_removal.RecordingChanged):
      self.remove(review)
    self.assertTrue(self.first.is_dir())
    with self.assertRaises(recording_removal.RecordingChanged):
      self.remove(self.review(), external_root=lambda: None)
    self.assertTrue(self.last.is_dir())

  def test_a_locked_clip_or_unrecognized_directory_cannot_be_reviewed_for_removal(self):
    lock = self.duplicate / "qlog.lock"
    lock.touch()
    with self.assertRaises(recording_removal.RecordingChanged):
      self.review()
    lock.unlink()
    (self.last / "unexpected").mkdir()
    with self.assertRaises(recording_removal.RecordingChanged):
      self.review()

  def test_rechecks_the_parked_gate_after_each_removed_copy(self):
    review = self.review()

    def check():
      if not self.first.exists():
        raise PermissionError("The comma is no longer parked")

    self.assertEqual(self.remove(review, check), recording_removal.RemovalResult(1, 3))
    self.assertTrue(self.duplicate.is_dir() and self.last.is_dir())

  def test_a_failed_recursive_removal_cannot_report_a_complete_drive(self):
    def interrupted(path, *, dir_fd):
      os_path = self.internal / path / "qcamera.ts"
      os_path.unlink()
      raise OSError("Synthetic disk error")

    review = self.review()
    with patch.object(recording_removal.shutil, "rmtree", side_effect=interrupted):
      self.assertEqual(self.remove(review), recording_removal.RemovalResult(0, 3))
    self.assertTrue(self.last.is_dir())
    with self.assertRaises(recording_removal.RecordingChanged):
      self.remove(review)

  def test_an_automatic_move_waits_until_the_recording_lock_is_released(self):
    started, moved = Event(), Event()
    destination = self.external / self.other.name

    def cleanup():
      started.set()
      recording_cleanup.cleanup_move(self.other, destination)
      moved.set()

    with ThreadPoolExecutor(max_workers=1) as worker:
      with recording_cleanup.recording_change_lock():
        operation = worker.submit(cleanup)
        self.assertTrue(started.wait(2))
        self.assertFalse(moved.wait(.05))
        self.assertTrue(self.other.is_dir())
        with self.assertRaises(BlockingIOError):
          self.review()
      operation.result(timeout=2)
    self.assertTrue(destination.is_dir())
    self.assertFalse(self.other.exists())
