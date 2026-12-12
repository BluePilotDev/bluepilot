import os
from contextlib import contextmanager
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from bluepilot.system import software_repair as sr

GIT_ENV = {"GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@example.com", "GIT_COMMITTER_NAME": "t",
           "GIT_COMMITTER_EMAIL": "t@example.com", "GIT_CONFIG_COUNT": "1",
           "GIT_CONFIG_KEY_0": "protocol.file.allow", "GIT_CONFIG_VALUE_0": "always"}


def git(cwd, *args):
  return subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True, text=True).stdout.strip()


class FakeDevice(sr.Device):
  def __init__(self, offroad=True, staged=True):
    self.calls: list[str] = []
    self._offroad, self._staged = offroad, staged

  def offroad(self):
    return self._offroad

  def reboot(self):
    self.calls.append("reboot")

  def update_gone(self):
    self.calls.append("update gone")

  @contextmanager
  def updater_stopped(self):
    self.calls.append("updater stopped")
    yield
    self.calls.append("updater released")

  def staged(self):
    return self._staged

  def dismount(self, base):
    self.calls.append("dismount")

  def clear_staging(self, base):
    self.calls.append("clear staging")

  def repair_ownership(self, base):
    self.calls.append("ownership")
    return 3

  def clear_build(self, base):
    self.calls.append("clear build")


class TestSoftwareRepair(unittest.TestCase):
  def _job(self) -> dict:
    job = sr.job(self.base)
    self.assertIsNotNone(job, "no job state written")
    assert job is not None
    return job

  def setUp(self):
    self.enterContext(patch.dict(os.environ, GIT_ENV))
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.origin = root / "origin"
    self.origin.mkdir()
    git(self.origin, "init", "-q", "-b", "main")
    (self.origin / "a.txt").write_text("one")
    (self.origin / ".gitignore").write_text("build/\n")
    git(self.origin, "add", ".")
    git(self.origin, "commit", "-qm", "one")
    self.base = root / "checkout"
    git(root, "clone", "-q", str(self.origin), str(self.base))
    (self.origin / "a.txt").write_text("two")
    git(self.origin, "commit", "-qam", "two on origin")
    self.target = git(self.origin, "rev-parse", "HEAD")
    # local work: a commit origin doesn't have, a changed file and an untracked one
    (self.base / "local.txt").write_text("mine")
    git(self.base, "add", "local.txt")
    git(self.base, "commit", "-qm", "local")
    self.local_head = git(self.base, "rev-parse", "HEAD")
    (self.base / "a.txt").write_text("edited")
    (self.base / "new.txt").write_text("untracked")
    (self.base / "build").mkdir()
    (self.base / "build" / "out.o").write_text("object")

  def test_preview_says_what_a_reset_removes(self):
    device = FakeDevice()
    self.assertEqual(sr.run(sr.PREVIEW, base=self.base, device=device), 0)
    job = self._job()
    self.assertEqual(job["state"], sr.DONE)
    result = job["result"]
    self.assertEqual((result["branch"], result["target"], result["ahead"], result["behind"]), ("main", self.target, 1, 1))
    self.assertEqual(result["changed"], 2)  # a.txt and new.txt; the ignored build isn't counted
    self.assertTrue(result["staged"])
    self.assertEqual(device.calls, [])  # a preview changes nothing

  def test_reset_matches_origin_and_keeps_a_backup(self):
    sr.run(sr.PREVIEW, base=self.base, device=FakeDevice())
    device = FakeDevice()
    self.assertEqual(sr.run(sr.RESET, self.target, base=self.base, device=device), 0)
    self.assertEqual(git(self.base, "rev-parse", "HEAD"), self.target)
    self.assertEqual(git(self.base, "status", "--porcelain"), "")
    self.assertEqual((self.base / "a.txt").read_text(), "two")
    self.assertFalse((self.base / "new.txt").exists())
    self.assertTrue((self.base / "build" / "out.o").exists())  # ignored files (the build) stay
    self.assertEqual(device.calls, ["updater stopped", "clear staging", "ownership", "updater released", "update gone",
                                    "reboot"])
    backup = self._job()["result"]["backup"]
    self.assertTrue(backup.startswith(sr.BACKUP_PREFIX))
    # the backup holds the local commit, the edit and the untracked file
    self.assertEqual(git(self.base, "rev-parse", f"{backup}^"), self.local_head)
    self.assertEqual(git(self.base, "show", f"{backup}:a.txt"), "edited")
    self.assertEqual(git(self.base, "show", f"{backup}:new.txt"), "untracked")
    self.assertEqual(git(self.base, "show", f"{backup}:local.txt"), "mine")

  def test_reset_of_a_clean_checkout_backs_up_head_itself(self):
    git(self.base, "checkout", "-q", "--", "a.txt")
    (self.base / "new.txt").unlink()
    sr.run(sr.PREVIEW, base=self.base, device=FakeDevice())
    self.assertEqual(sr.run(sr.RESET, self.target, base=self.base, device=FakeDevice()), 0)
    self.assertEqual(git(self.base, "rev-parse", self._job()["result"]["backup"]), self.local_head)

  def test_nothing_runs_onroad(self):
    device = FakeDevice(offroad=False)
    self.assertEqual(sr.run(sr.RESET, self.target, base=self.base, device=device), 1)
    job = self._job()
    self.assertEqual((job["state"], job["error"]), (sr.FAILED, "Park first"))
    self.assertEqual(device.calls, [])
    self.assertEqual(git(self.base, "rev-parse", "HEAD"), self.local_head)

  def test_reset_to_a_commit_that_isnt_here_changes_nothing(self):
    device = FakeDevice()
    self.assertEqual(sr.run(sr.RESET, "0" * 40, base=self.base, device=device), 1)
    self.assertTrue(self._job()["error"].endswith("check again"))
    self.assertEqual(device.calls, [])
    self.assertEqual(git(self.base, "rev-parse", "HEAD"), self.local_head)

  def test_a_detached_checkout_is_refused(self):
    git(self.base, "checkout", "-q", "--detach")
    self.assertEqual(sr.run(sr.PREVIEW, base=self.base, device=FakeDevice()), 1)
    self.assertEqual(self._job()["error"], "The checkout isn't on a branch")

  def test_discard_and_ownership_hold_the_updater(self):
    device = FakeDevice()
    self.assertEqual(sr.run(sr.DISCARD, base=self.base, device=device), 0)
    self.assertEqual(device.calls, ["updater stopped", "clear staging", "updater released", "update gone"])
    device = FakeDevice()
    self.assertEqual(sr.run(sr.OWNERSHIP, base=self.base, device=device), 0)
    self.assertEqual(device.calls, ["updater stopped", "dismount", "ownership", "updater released"])
    self.assertEqual(self._job()["result"], {"paths": 3})

  def test_rebuild_clears_the_build_and_reboots_unless_prebuilt(self):
    device = FakeDevice()
    self.assertEqual(sr.run(sr.REBUILD, base=self.base, device=device), 0)
    self.assertEqual(device.calls, ["clear build", "reboot"])
    (self.base / "prebuilt").touch()
    device = FakeDevice()
    self.assertEqual(sr.run(sr.REBUILD, base=self.base, device=device), 1)
    self.assertEqual(device.calls, [])
    with self.assertRaises(ValueError):
      sr.start(sr.REBUILD, base=self.base)

  def test_start_refuses_bad_requests(self):
    with self.assertRaises(ValueError):
      sr.start("format", base=self.base)
    with self.assertRaises(ValueError):
      sr.start(sr.RESET, "origin/main", base=self.base)

  def test_a_job_that_died_reads_as_failed(self):
    sr.Job(sr.DISCARD, self.base, FakeDevice()).write()
    job = self._job()
    self.assertEqual((job["state"], job["error"]), (sr.FAILED, "The job stopped before it finished"))


if __name__ == "__main__":
  unittest.main()
