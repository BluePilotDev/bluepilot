"""launch_chffrplus.sh's fix_egl_adreno: the GPU links go back on the Adreno drivers, and a correct image is left alone.

AGNOS points libEGL.so.1 and libGLESv2.so.2 at libEGL_adreno.so and libGLESv2_adreno.so. A device whose links were
re-pointed at libEGL.so.1.0.0 / libGLESv2.so.2.0.0 (BluePilot's old fix, removed in #265, or any ldconfig run) has no
EGL display: on a comma four the UI dies with "Failed to get EGL display". fix_egl_adreno puts the links back. It must
not touch a correct image (the old fix's check misread one as broken and blanked the screen), must do nothing on an
AGNOS without the Adreno files, and must never restart magic.service. The function runs here against a temporary
library folder with sudo stubbed (it logs, and runs only ln); the device's own commands never run."""
import os
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

from openpilot.common.basedir import BASEDIR

SCRIPT = Path(BASEDIR) / "launch_chffrplus.sh"
DEVICE_LIB = "/usr/lib/aarch64-linux-gnu"

# sudo is logged; only ln runs, so the links change inside the temporary folder and nothing is remounted. FAIL_RW,
# FAIL_LN and FAIL_RO make that step fail; findmnt reports / as ROOT_OPTS (read-only unless a test says otherwise)
SUDO_STUB = """
sudo() {
  echo "sudo $*" >> "$LOG"
  if [ "$1" = ln ]; then [ -n "$FAIL_LN" ] && return 1; "$@"; return; fi
  [ "$*" = "mount -o remount,rw /" ] && [ -n "$FAIL_RW" ] && return 1
  [ "$*" = "mount -o remount,ro /" ] && [ -n "$FAIL_RO" ] && return 1
  return 0
}
findmnt() { echo "${ROOT_OPTS:-ro,relatime}"; }
"""


def _function(name: str) -> str:
  match = re.search(rf"^function {name} {{\n.*?^}}\n", SCRIPT.read_text(), re.M | re.S)
  assert match is not None, f"{name} not found in {SCRIPT}"
  return match.group(0)


class TestFixEglAdreno(unittest.TestCase):
  def setUp(self):
    self._tmp = tempfile.TemporaryDirectory()
    self.lib = Path(self._tmp.name, "lib")
    self.lib.mkdir()
    self.log = Path(self._tmp.name, "log")
    self.log.touch()

  def tearDown(self):
    self._tmp.cleanup()

  def _files(self, *names: str):
    for name in names:
      (self.lib / name).write_text(name)

  def _link(self, link: str, target: str):
    (self.lib / link).symlink_to(target)

  def _run(self, expect_rc: int = 0, **env: str) -> list[str]:
    function = _function("fix_egl_adreno")
    self.assertEqual(function.count(f"local lib={DEVICE_LIB}\n"), 1, "the test redirects the device's library folder")
    script = Path(self._tmp.name, "run.sh")
    script.write_text(SUDO_STUB + function.replace(f"local lib={DEVICE_LIB}\n", f'local lib="{self.lib}"\n') + "fix_egl_adreno\n")
    result = subprocess.run(["bash", str(script)], env=dict(os.environ, LOG=str(self.log), **env), timeout=10, capture_output=True)
    self.assertEqual(result.returncode, expect_rc, result.stderr.decode())
    return self.log.read_text().splitlines()

  def _broken(self):
    """Both links left on glvnd, as the old fix or an ldconfig leaves them."""
    self._files("libEGL_adreno.so", "libGLESv2_adreno.so", "libEGL.so.1.0.0", "libGLESv2.so.2.0.0")
    self._link("libEGL.so.1", "libEGL.so.1.0.0")
    self._link("libGLESv2.so.2", "libGLESv2.so.2.0.0")

  def _target(self, link: str) -> str:
    return os.readlink(self.lib / link)

  def test_links_left_on_glvnd_go_back_to_adreno(self):
    # what the old fix (and ldconfig) leaves: the UI can't get an EGL display
    self._files("libEGL_adreno.so", "libGLESv2_adreno.so", "libEGL.so.1.0.0", "libGLESv2.so.2.0.0")
    self._link("libEGL.so.1", "libEGL.so.1.0.0")
    self._link("libGLESv2.so.2", "libGLESv2.so.2.0.0")

    log = self._run()
    self.assertEqual(self._target("libEGL.so.1"), "libEGL_adreno.so")
    self.assertEqual(self._target("libGLESv2.so.2"), "libGLESv2_adreno.so")
    self.assertEqual(log, [
      "sudo mount -o remount,rw /",
      f"sudo ln -sf libEGL_adreno.so {self.lib}/libEGL.so.1",
      f"sudo ln -sf libGLESv2_adreno.so {self.lib}/libGLESv2.so.2",
      "sudo mount -o remount,ro /",
    ])

  def test_a_fresh_agnos_image_is_left_alone(self):
    # AGNOS's own links: nothing is remounted or rewritten
    self._files("libEGL_adreno.so", "libGLESv2_adreno.so", "libEGL.so.1.0.0", "libGLESv2.so.2.0.0")
    self._link("libEGL.so.1", "libEGL_adreno.so")
    self._link("libGLESv2.so.2", "libGLESv2_adreno.so")

    self.assertEqual(self._run(), [])
    self.assertEqual(self._target("libEGL.so.1"), "libEGL_adreno.so")
    self.assertEqual(self._target("libGLESv2.so.2"), "libGLESv2_adreno.so")

  def test_a_link_that_reaches_adreno_another_way_is_left_alone(self):
    # the check compares where the links resolve, not the text of the link
    self._files("libEGL_adreno.so", "libGLESv2_adreno.so")
    self._link("libEGL.so.1", str(self.lib / "libEGL_adreno.so"))
    self._link("libGLESv2.so.2", "./libGLESv2_adreno.so")

    self.assertEqual(self._run(), [])

  def test_only_the_wrong_link_is_rewritten(self):
    self._files("libEGL_adreno.so", "libGLESv2_adreno.so", "libGLESv2.so.2.0.0")
    self._link("libEGL.so.1", "libEGL_adreno.so")
    self._link("libGLESv2.so.2", "libGLESv2.so.2.0.0")

    log = self._run()
    self.assertEqual(self._target("libGLESv2.so.2"), "libGLESv2_adreno.so")
    self.assertEqual(log, [
      "sudo mount -o remount,rw /",
      f"sudo ln -sf libGLESv2_adreno.so {self.lib}/libGLESv2.so.2",
      "sudo mount -o remount,ro /",
    ])

  def test_an_agnos_without_the_adreno_files_is_left_alone(self):
    # never point a link at a file that isn't there
    self._files("libEGL.so.1.0.0", "libGLESv2.so.2.0.0", "libEGL_adreno.so")
    self._link("libEGL.so.1", "libEGL.so.1.0.0")
    self._link("libGLESv2.so.2", "libGLESv2.so.2.0.0")

    self.assertEqual(self._run(), [])
    self.assertEqual(self._target("libEGL.so.1"), "libEGL.so.1.0.0")
    self.assertEqual(self._target("libGLESv2.so.2"), "libGLESv2.so.2.0.0")

  def test_a_missing_link_is_created(self):
    self._files("libEGL_adreno.so", "libGLESv2_adreno.so")
    self._link("libEGL.so.1", "libEGL_adreno.so")

    self._run()
    self.assertEqual(self._target("libGLESv2.so.2"), "libGLESv2_adreno.so")

  def test_a_failed_read_write_remount_is_a_failed_repair(self):
    # nothing can be written, so nothing is tried, and launch is told
    self._broken()
    log = self._run(expect_rc=1, FAIL_RW="1")
    self.assertEqual(log, ["sudo mount -o remount,rw /"])
    self.assertEqual(self._target("libEGL.so.1"), "libEGL.so.1.0.0")

  def test_a_failed_link_write_is_a_failed_repair_and_root_goes_back_read_only(self):
    self._broken()
    log = self._run(expect_rc=1, FAIL_LN="1")
    self.assertEqual(log[0], "sudo mount -o remount,rw /")
    self.assertEqual(log[-1], "sudo mount -o remount,ro /")
    self.assertEqual(self._target("libEGL.so.1"), "libEGL.so.1.0.0")

  def test_a_failed_read_only_remount_is_reported(self):
    # the links are right, but / is left writable: say so
    self._broken()
    self._run(expect_rc=1, FAIL_RO="1")
    self.assertEqual(self._target("libEGL.so.1"), "libEGL_adreno.so")
    self.assertEqual(self._target("libGLESv2.so.2"), "libGLESv2_adreno.so")

  def test_a_root_already_writable_is_left_writable(self):
    # a device whose / was already read-write (a developer's) keeps it that way: nothing is remounted
    self._broken()
    log = self._run(ROOT_OPTS="rw,relatime")
    self.assertEqual(log, [f"sudo ln -sf libEGL_adreno.so {self.lib}/libEGL.so.1",
                           f"sudo ln -sf libGLESv2_adreno.so {self.lib}/libGLESv2.so.2"])
    self.assertEqual(self._target("libEGL.so.1"), "libEGL_adreno.so")

  def test_launch_says_when_the_repair_failed(self):
    launch = _function("launch")
    self.assertRegex(launch, r"fix_egl_adreno \|\| echo \"EGL: ")

  def test_it_runs_on_agnos_before_the_ui_starts(self):
    launch = _function("launch")
    agnos = launch.index("if [ -f /AGNOS ]; then")
    self.assertLess(launch.index("agnos_init", agnos), launch.index("fix_egl_adreno", agnos))
    self.assertLess(launch.index("fix_egl_adreno", agnos), launch.index("./manager.py"))
    self.assertNotIn("magic", _function("fix_egl_adreno").split("local lib=")[1], "magic.service must not be restarted (#265)")


if __name__ == "__main__":
  unittest.main()
