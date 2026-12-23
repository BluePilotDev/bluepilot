import os
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth import parked_cameras

SECOND = 1_000_000_000


class TestParkedCameras(unittest.TestCase):
  def setUp(self):
    self.path = str(Path(self.enterContext(tempfile.TemporaryDirectory())) / "cameras")
    self.uid = os.getuid()

  def watching(self, now):
    return parked_cameras.watching(self.path, root_uid=self.uid, now_ns=now)

  def test_cameras_run_only_while_asked_and_never_past_the_limit(self):
    self.assertFalse(self.watching(0))
    start = 1_000 * SECOND
    self.assertTrue(parked_cameras.request(self.path, now_ns=start))
    self.assertTrue(self.watching(start + SECOND))
    self.assertFalse(self.watching(start + int(parked_cameras.ACTIVE_SECONDS * SECOND) + 1))
    self.assertFalse(parked_cameras.watching(self.path, root_uid=self.uid + 1, now_ns=start + SECOND))

    # Asked every few seconds, one watch ends at the limit and a new one may start after a pause.
    now = start
    while now - start <= parked_cameras.MAX_SECONDS * SECOND - 5 * SECOND:
      now += 5 * SECOND
      self.assertTrue(parked_cameras.request(self.path, now_ns=now))
    now += 10 * SECOND
    self.assertFalse(parked_cameras.request(self.path, now_ns=now - 5 * SECOND))
    later = now + int(parked_cameras.ACTIVE_SECONDS * SECOND) + SECOND
    self.assertTrue(parked_cameras.request(self.path, now_ns=later))
    self.assertTrue(self.watching(later))
    parked_cameras.stop(self.path)
    self.assertFalse(self.watching(later))

  def test_driving_asks_do_not_count_toward_the_parked_limit(self):
    start = 1_000 * SECOND
    now = start
    while now - start <= parked_cameras.MAX_SECONDS * SECOND + 60 * SECOND:
      now += 5 * SECOND
      self.assertTrue(parked_cameras.request(self.path, now_ns=now, limited=False))
    self.assertTrue(self.watching(now + SECOND))

  def test_a_link_in_place_of_the_request_is_replaced_not_followed(self):
    target = Path(self.path).with_name("target")
    target.write_text("keep")
    os.symlink(target, self.path)
    self.assertTrue(parked_cameras.request(self.path))
    self.assertEqual(target.read_text(), "keep")
    self.assertFalse(os.path.islink(self.path))

  def test_the_manager_runs_the_cameras_while_a_phone_watches_parked_or_driving(self):
    with patch.object(parked_cameras, "watching", return_value=True):
      self.assertTrue(parked_cameras.wanted(False, None, None))
      self.assertTrue(parked_cameras.wanted(True, None, None))
    with patch.object(parked_cameras, "watching", return_value=False):
      self.assertFalse(parked_cameras.wanted(False, None, None))
      self.assertFalse(parked_cameras.wanted(True, None, None))

  def test_the_manager_hook_reaches_camerad_and_the_stream_encoder(self):
    # The manager imports this module by its openpilot.bluepilot name.
    from openpilot.bluepilot.system.bluetooth import parked_cameras as hooked
    from openpilot.system.manager import process_config

    cameras = [proc for proc in process_config.procs if proc.name in ("camerad", "stream_encoderd", "encoderd")]
    car = SimpleNamespace(notCar=False)
    with patch.object(hooked, "watching", return_value=True):
      self.assertEqual({proc.name for proc in cameras if proc.should_run(False, ParamsStub(), car)}, {"camerad", "stream_encoderd"})
    with patch.object(hooked, "watching", return_value=False):
      self.assertEqual({proc.name for proc in cameras if proc.should_run(False, ParamsStub(), car)}, set())


class ParamsStub:
  def get_bool(self, key):
    return False

  def get(self, key, *args, **kwargs):
    return None


if __name__ == "__main__":
  unittest.main()
