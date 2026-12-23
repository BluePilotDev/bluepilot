import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from bluepilot.system.updated import submodules

GIT_ENV = {"GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@example.com", "GIT_COMMITTER_NAME": "t",
           "GIT_COMMITTER_EMAIL": "t@example.com", "GIT_CONFIG_COUNT": "1",
           "GIT_CONFIG_KEY_0": "protocol.file.allow", "GIT_CONFIG_VALUE_0": "always"}


def git(cwd, *args):
  return subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True, text=True).stdout.strip()


class TestSubmodules(unittest.TestCase):
  def setUp(self):
    self.enterContext(patch.dict(os.environ, GIT_ENV))
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    library = root / "library"
    library.mkdir()
    git(library, "init", "-q", "-b", "main")
    (library / "a.txt").write_text("one")
    git(library, "add", ".")
    git(library, "commit", "-qm", "one")
    self.first = git(library, "rev-parse", "HEAD")
    (library / "a.txt").write_text("two")
    git(library, "commit", "-qam", "two")
    self.second = git(library, "rev-parse", "HEAD")
    self.base = root / "checkout"
    self.base.mkdir()
    git(self.base, "init", "-q", "-b", "main")
    git(self.base, "submodule", "add", "-q", str(library), "lib")
    git(self.base, "commit", "-qm", "add lib")

  def test_listing_shows_the_pin_against_the_checked_out_commit(self):
    git(self.base / "lib", "checkout", "-q", self.first)
    (self.base / "lib" / "a.txt").write_text("edited")
    module, = submodules.listing(self.base)["submodules"]
    self.assertEqual((module["path"], module["pinned"], module["checkedOut"]), ("lib", self.second, self.first))
    self.assertEqual(module["state"], submodules.DIFFERS)
    self.assertTrue(module["dirty"])
    self.assertTrue(module["pinnedPresent"])
    self.assertTrue(module["url"].endswith("/library"))

  def test_listing_changes_nothing_under_git(self):
    # the launcher skips a downloaded update when anything under .git is newer than the updater's marker
    tracked = self.base / "lib" / "a.txt"
    os.utime(tracked, ns=(1, 1))  # same content, new time: a plain git status would rewrite the submodule's index
    git_dir = self.base / ".git"
    before = {path: path.stat().st_mtime_ns for path in [git_dir, *git_dir.rglob("*")]}
    module, = submodules.listing(self.base)["submodules"]
    self.assertFalse(module["dirty"])
    self.assertEqual({path: path.stat().st_mtime_ns for path in [git_dir, *git_dir.rglob("*")]}, before)

  def test_sync_brings_the_submodule_to_its_pin_and_records_the_job(self):
    git(self.base / "lib", "checkout", "-q", self.first)
    self.assertEqual(submodules.sync("lib", self.base), 0)
    module, = submodules.listing(self.base)["submodules"]
    self.assertEqual(module["state"], submodules.CURRENT)
    job = submodules.job(self.base)
    assert job is not None
    self.assertEqual((job["state"], job["target"], job["error"]), (submodules.DONE, "lib", ""))

  def test_unknown_targets_are_refused(self):
    with self.assertRaises(ValueError):
      submodules.start("not-a-submodule", self.base)

  def test_urls_drop_schemes_users_and_credentials(self):
    self.assertEqual(submodules.display_url("git@github.com:ford-op/repo.git"), "github.com/ford-op/repo")
    self.assertEqual(submodules.display_url("https://user:token@github.com/a/b.git"), "github.com/a/b")
    self.assertEqual(submodules.display_url("../repo.git"), "../repo.git")


  def test_no_sync_while_a_software_repair_runs(self):
    import fcntl

    with open(submodules._git_dir(self.base) / submodules.REPAIR_LOCK, "a") as repair:
      fcntl.flock(repair, fcntl.LOCK_EX)
      self.assertTrue(submodules.repairing(self.base))
      with self.assertRaises(submodules.Busy):
        submodules.start("all", self.base)
      self.assertEqual(submodules.sync("all", self.base), 1)  # one already started when the repair began
    job = submodules.job(self.base)
    assert job is not None
    self.assertEqual((job["state"], job["error"]), (submodules.FAILED, "A Software repair is running"))


if __name__ == "__main__":
  unittest.main()
