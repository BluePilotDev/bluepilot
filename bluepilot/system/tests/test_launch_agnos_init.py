"""launch_chffrplus.sh's AGNOS update: when the bundled updater can't start, the device flashes without its screen.

On a device whose AGNOS isn't the build's, agnos_init runs the bundled updater (a zipapp built from older source) in a
loop. On a newer AGNOS that updater dies at once (its UI code needs pyray's raygui, which that AGNOS's pyray lacks), so
the device looped for ever. The updater is only a screen around `agnos.py --swap`, which runs on its own: the loop now
runs that when the updater fails, and reboots once it has swapped. `sudo reboot` only queues the reboot and returns, so
after it the script must start nothing else: a second `agnos.py --swap` while the system shuts down would mark the slot
it just switched to unbootable and start flashing again. agnos_init runs here against stub programs (sudo, the updater,
agnos.py), the device's own commands never; the stub reboot returns, as the real one does."""
import os
import re
import signal
import subprocess
import tempfile
import unittest
from pathlib import Path

from openpilot.common.basedir import BASEDIR

SCRIPT = Path(BASEDIR) / "launch_chffrplus.sh"
MODEL = "/sys/firmware/devicetree/base/model"

UPDATER = """#!/bin/sh
echo updater >> "$LOG"
exit "$UPDATER_EXIT"
"""
AGNOS_PY = """#!/bin/sh
echo "agnos $1" >> "$LOG"
echo "${2##*/}" >> "$LOG.manifests"
if [ "$1" = "--verify" ]; then exit "$VERIFY_EXIT"; fi
n=$(grep -c "agnos --swap" "$LOG")
[ "$n" -gt "$SWAP_FAILS" ]
"""
# agnos_init alone, with sudo and rm as shell functions (sudo reboot is logged and returns, as the real one does; the
# first REBOOT_FAILS requests fail)
RUN = """
sudo() {
  echo "sudo $*" >> "$LOG"
  if [ "$1" = reboot ] && [ "$(grep -c '^sudo reboot' "$LOG")" -le "$REBOOT_FAILS" ]; then return 1; fi
}
rm() { :; }
source "$AGNOS_INIT"
agnos_init
"""


class TestAgnosInit(unittest.TestCase):
  def _run(self, updater_exit: int, swap_fails: int = 0, timeout: float = 1., verify_exit: int = 1,
           reboot_fails: int = 0, model: str = "comma tizi") -> tuple[list[str], bool]:
    with tempfile.TemporaryDirectory() as d:
      comma = Path(d, "openpilot/common/hardware/comma")
      comma.mkdir(parents=True)
      for name, text in (("updater", UPDATER), ("agnos.py", AGNOS_PY)):
        (comma / name).write_text(text)
        (comma / name).chmod(0o755)
      agnos_init = Path(d, "agnos_init.sh")
      match = re.search(r"^function agnos_init \{\n[\s\S]*?^\}", SCRIPT.read_text(), re.M)
      assert match is not None
      agnos_init.write_text(match.group().replace("/VERSION", '$DIR/VERSION').replace(MODEL, '"$DIR/model"') + "\n")
      Path(d, "model").write_text(model + "\0")
      Path(d, "VERSION").write_text("installed-version\n")
      sleep = Path(d, "sleep")
      sleep.write_text('#!/bin/sh\nif [ "$1" = infinity ]; then exec /bin/sleep 60; fi\nexec /bin/sleep 0.01\n')
      sleep.chmod(0o755)
      log = Path(d, "log")
      log.touch()
      env = dict(os.environ, DIR=d, LOG=str(log), AGNOS_INIT=str(agnos_init), PATH=d + os.pathsep + os.environ["PATH"],
                 AGNOS_VERSION="not-the-installed-one",
                 UPDATER_EXIT=str(updater_exit), SWAP_FAILS=str(swap_fails), VERIFY_EXIT=str(verify_exit),
                 REBOOT_FAILS=str(reboot_fails))
      with subprocess.Popen(["bash", "-c", RUN], env=env, start_new_session=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as proc:
        try:
          proc.communicate(timeout=timeout)
          ended = True
        except subprocess.TimeoutExpired:
          # Updater stubs can still write to the fixture after Bash is killed.
          try:
            os.killpg(proc.pid, signal.SIGKILL)
          except ProcessLookupError:
            pass
          proc.communicate()  # Wait for the shell and its children to close the output pipe.
          ended = False
      manifests = Path(f"{log}.manifests")
      self.manifests = set(manifests.read_text().split()) if manifests.exists() else set()
      return [line for line in log.read_text().splitlines() if not line.startswith(("sudo rm", "sudo abctl", "sudo chgrp", "sudo chmod"))], ended

  def test_an_updater_that_cant_start_flashes_without_its_screen(self):
    # after the reboot request the script waits for the shutdown: nothing else starts
    log, ended = self._run(updater_exit=1)
    self.assertFalse(ended)
    self.assertEqual(log, ["agnos --verify", "updater", "agnos --swap", "sudo reboot"],
                     "something started after the reboot request")

  def test_a_failed_swap_goes_round_again(self):
    log, ended = self._run(updater_exit=1, swap_fails=1)
    self.assertFalse(ended)
    self.assertEqual(log, ["agnos --verify", "updater", "agnos --swap", "updater", "agnos --swap", "sudo reboot"],
                     "something started after the reboot request")

  def test_a_verified_update_starts_nothing_after_its_reboot_request(self):
    # comma's own line: the update is already written, so it reboots; the updater's screen must not start meanwhile
    log, ended = self._run(updater_exit=1, verify_exit=0)
    self.assertFalse(ended)
    self.assertEqual(log, ["agnos --verify", "sudo reboot"], "something started after the reboot request")

  def test_a_failed_reboot_request_is_asked_again_and_nothing_else_runs(self):
    log, ended = self._run(updater_exit=1, reboot_fails=2)
    self.assertFalse(ended)
    self.assertEqual(log, ["agnos --verify", "updater", "agnos --swap", "sudo reboot", "sudo reboot", "sudo reboot"])

  def test_a_working_updater_runs_as_before(self):
    # its screen does the swap and reboots the device itself; the fallback never runs
    log, ended = self._run(updater_exit=0)
    self.assertFalse(ended)
    self.assertNotIn("agnos --swap", log)
    self.assertEqual(log[:2], ["agnos --verify", "updater"])

  def test_the_comma_three_flashes_its_own_manifest_once_and_never_runs_the_updater(self):
    # an updater that had swapped would be followed by a second --swap, and the comma 3X's bootloaders brick a comma three
    for updater_exit in (0, 1):
      log, ended = self._run(updater_exit=updater_exit, model="comma tici")
      self.assertFalse(ended)
      self.assertEqual(log, ["agnos --verify", "agnos --swap", "sudo reboot"])
      self.assertEqual(self.manifests, {"agnos_tici.json"})

  def test_a_comma_three_with_the_update_written_only_verifies(self):
    log, _ = self._run(updater_exit=1, verify_exit=0, model="comma tici")
    self.assertEqual(log, ["agnos --verify", "sudo reboot"])

  def test_the_others_never_get_the_comma_three_manifest(self):
    for model in ("comma tizi", "comma mici"):
      self._run(updater_exit=1, model=model)
      self.assertEqual(self.manifests, {"agnos.json"})


if __name__ == "__main__":
  unittest.main()
