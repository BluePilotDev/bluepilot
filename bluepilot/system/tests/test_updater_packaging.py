"""The AGNOS updater (openpilot/common/hardware/comma/updater) is stored the way .gitattributes says it is.

It is comma's build, kept in LFS as on bp-dev. A merge once brought in the LFS pointer while .gitattributes still
turned LFS off for the file, so a checkout kept 133 bytes of pointer text where the executable belongs, and
launch_chffrplus.sh fell back to flashing AGNOS with no screen."""
import subprocess
import unittest
from pathlib import Path

from openpilot.common.basedir import BASEDIR

UPDATER = "openpilot/common/hardware/comma/updater"
LFS_POINTER = b"version https://git-lfs.github.com/spec/v1\n"


def _git(*args: str) -> subprocess.CompletedProcess:
  return subprocess.run(["git", *args], cwd=BASEDIR, capture_output=True, timeout=30)


class TestUpdaterPackaging(unittest.TestCase):
  def setUp(self):
    attr = _git("check-attr", "filter", "--", UPDATER)
    blob = _git("cat-file", "-p", f":{UPDATER}")
    if attr.returncode != 0 or blob.returncode != 0:
      self.skipTest("not a git checkout")
    self.lfs = attr.stdout.decode().strip().endswith(": lfs")
    self.blob = blob.stdout

  def test_a_pointer_is_only_committed_where_lfs_hydrates_it(self):
    if self.blob.startswith(LFS_POINTER):
      self.assertTrue(self.lfs, f"{UPDATER} is committed as an LFS pointer but .gitattributes turns LFS off for it: " +
                                "a checkout would keep the pointer text in place of the executable")

  def test_a_hydrated_updater_is_an_executable(self):
    data = Path(BASEDIR, UPDATER).read_bytes()[:len(LFS_POINTER)]
    if data.startswith(LFS_POINTER):
      self.skipTest("LFS not pulled in this checkout")
    self.assertEqual(data[:4], b"\x7fELF", f"{UPDATER} is neither an LFS pointer nor an executable")


if __name__ == "__main__":
  unittest.main()
