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


  def test_a_reader_probe_does_not_drop_a_new_job(self):
    import fcntl
    import threading

    with open(sr._lock_path(self.base), "a") as probe:
      fcntl.flock(probe, fcntl.LOCK_EX)  # a reader's probe, held longer than any real one
      threading.Timer(0.3, fcntl.flock, (probe, fcntl.LOCK_UN)).start()
      self.assertEqual(sr.run(sr.PREVIEW, base=self.base, device=FakeDevice()), 0)
    self.assertEqual(self._job()["state"], sr.DONE)

  def test_a_job_that_cannot_get_its_lock_leaves_the_running_jobs_state(self):
    import fcntl

    sr.run(sr.PREVIEW, base=self.base, device=FakeDevice())
    before = sr._state_file(self.base).read_text()
    with open(sr._lock_path(self.base), "a") as other, patch.object(sr, "LOCK_WAIT_S", 0.1):
      fcntl.flock(other, fcntl.LOCK_EX)
      self.assertEqual(sr.run(sr.DISCARD, base=self.base, device=FakeDevice()), 1)
    self.assertEqual(sr._state_file(self.base).read_text(), before)

  def test_a_root_owned_checkout_is_not_given_to_root(self):
    root_owned = os.stat_result((0o40755, 0, 0, 1, 0, 0, 0, 0, 0, 0))
    with (patch("openpilot.bluepilot.system.updated.updated_bp.repair_ownership") as repair,
          patch.object(Path, "stat", return_value=root_owned)):
      with self.assertRaisesRegex(sr.RepairError, "belongs to root"):
        sr.Device().repair_ownership(self.base)
    repair.assert_not_called()

  def test_start_while_busy_raises_busy_not_a_plain_permission_error(self):
    import fcntl

    with open(sr._lock_path(self.base), "a") as other:
      fcntl.flock(other, fcntl.LOCK_EX)
      with self.assertRaises(sr.Busy):
        sr.start(sr.DISCARD, base=self.base)


class TestResetWithSubmodules(unittest.TestCase):
  """A checkout with a submodule: the reset backs up work inside it and fetches its new pin before resetting."""

  def setUp(self):
    self.enterContext(patch.dict(os.environ, GIT_ENV))
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.sub_origin = root / "sub"
    self.sub_origin.mkdir()
    git(self.sub_origin, "init", "-q", "-b", "main")
    (self.sub_origin / "s.txt").write_text("one")
    git(self.sub_origin, "add", ".")
    git(self.sub_origin, "commit", "-qm", "sub one")
    self.origin = root / "origin"
    self.origin.mkdir()
    git(self.origin, "init", "-q", "-b", "main")
    git(self.origin, "submodule", "add", "-q", str(self.sub_origin), "sub")
    git(self.origin, "commit", "-qm", "with sub")
    self.base = root / "checkout"
    git(root, "clone", "-q", "--recurse-submodules", str(self.origin), str(self.base))
    self.old_head = git(self.base, "rev-parse", "HEAD")
    # origin moves the pin
    (self.sub_origin / "s.txt").write_text("two")
    git(self.sub_origin, "commit", "-qam", "sub two")
    self.new_pin = git(self.sub_origin, "rev-parse", "HEAD")
    git(self.origin / "sub", "pull", "-q", "origin", "main")
    git(self.origin, "commit", "-qam", "move the pin")
    self.target = git(self.origin, "rev-parse", "HEAD")
    git(self.base, "fetch", "-q", "origin")
    self.sub = self.base / "sub"

  def test_work_inside_a_submodule_is_backed_up_in_its_own_repository(self):
    (self.sub / "s.txt").write_text("my commit")
    git(self.sub, "commit", "-qam", "on a detached head")  # a commit no branch holds
    detached = git(self.sub, "rev-parse", "HEAD")
    (self.sub / "s.txt").write_text("uncommitted")
    self.assertEqual(sr.run(sr.PREVIEW, base=self.base, device=FakeDevice()), 0)
    preview = sr.job(self.base)
    assert preview is not None
    self.assertEqual(preview["result"]["submodules"], 1)

    self.assertEqual(sr.run(sr.RESET, self.target, base=self.base, device=FakeDevice()), 0)
    self.assertEqual(git(self.sub, "rev-parse", "HEAD"), self.new_pin)
    reset = sr.job(self.base)
    assert reset is not None
    backup = reset["result"]["backup"]
    self.assertEqual(git(self.sub, "show", f"{backup}:s.txt"), "uncommitted")
    self.assertEqual(git(self.sub, "rev-parse", f"{backup}^"), detached)

  def test_a_clean_submodule_on_a_branch_gets_no_backup(self):
    self.assertEqual(sr.run(sr.RESET, self.target, base=self.base, device=FakeDevice()), 0)
    self.assertEqual(git(self.sub, "branch", "--list", "bp-backup/*"), "")

  def test_a_pin_is_fetched_from_where_the_target_says_the_submodule_lives(self):
    moved = self.sub_origin.parent / "sub-moved"
    git(self.sub_origin.parent, "clone", "-q", str(self.sub_origin), str(moved))
    (moved / "s.txt").write_text("only at the new home")
    git(moved, "commit", "-qam", "moved")
    pin = git(moved, "rev-parse", "HEAD")
    git(self.origin, "config", "-f", ".gitmodules", "submodule.sub.url", str(moved))
    git(self.origin / "sub", "fetch", "-q", str(moved), "main")
    git(self.origin / "sub", "checkout", "-q", pin)
    git(self.origin, "commit", "-qam", "the submodule moved")
    target = git(self.origin, "rev-parse", "HEAD")
    git(self.base, "fetch", "-q", "--no-recurse-submodules", "origin")

    sr.fetch_pins(self.base, target, dict(os.environ))  # the checkout's sub still points at the old home
    git(self.sub, "cat-file", "-e", f"{pin}^{{commit}}")
    self.assertEqual(sr.run(sr.RESET, target, base=self.base, device=FakeDevice()), 0)
    self.assertEqual(git(self.sub, "rev-parse", "HEAD"), pin)

  def test_a_pin_it_cannot_fetch_is_left_to_the_update_which_rolls_back(self):
    (self.base / "mine.txt").write_text("untracked")
    with patch.object(sr, "_pins", return_value=[("sub", "f" * 40)]):
      sr.fetch_pins(self.base, self.target, dict(os.environ))  # no error: best effort
    real_git = sr._git

    def unreachable(base, *args, **kwargs):
      if args[:2] == ("submodule", "update") and kwargs.get("env") is not None:
        raise sr.RepairError("not our ref")
      return real_git(base, *args, **kwargs)

    with patch.object(sr, "_git", unreachable):
      self.assertEqual(sr.run(sr.RESET, self.target, base=self.base, device=FakeDevice()), 1)
    self.assertEqual(git(self.base, "rev-parse", "HEAD"), self.old_head)
    backup = sr.job(self.base)
    assert backup is not None
    self.assertEqual(git(self.base, "show", f"{backup['result']['backup']}:mine.txt"), "untracked")

  def test_a_failure_before_the_backup_names_none(self):
    with patch.object(sr, "fetch_pins", side_effect=sr.RepairError("no network")):
      self.assertEqual(sr.run(sr.RESET, self.target, base=self.base, device=FakeDevice()), 1)
    job = sr.job(self.base)
    assert job is not None
    self.assertNotIn("backup", job["result"])
    self.assertEqual(git(self.base, "rev-parse", "HEAD"), self.old_head)

  def test_a_failed_submodule_update_goes_back_to_the_old_commit(self):
    real_git = sr._git

    def failing_update(base, *args, **kwargs):
      if args[:2] == ("submodule", "update") and kwargs.get("env") is not None:
        raise sr.RepairError("network down")
      return real_git(base, *args, **kwargs)

    with patch.object(sr, "fetch_pins"), patch.object(sr, "_git", failing_update):
      self.assertEqual(sr.run(sr.RESET, self.target, base=self.base, device=FakeDevice()), 1)
    job = sr.job(self.base)
    assert job is not None
    self.assertTrue("back on its old commit" in job["error"], job["error"])
    self.assertTrue(job["result"]["backup"].startswith(sr.BACKUP_PREFIX))
    self.assertEqual(git(self.base, "rev-parse", "HEAD"), self.old_head)
    self.assertEqual(git(self.base, "status", "--porcelain"), "")


if __name__ == "__main__":
  unittest.main()
