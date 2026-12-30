"""The stock updater pieces BluePilot's wrapper (bluepilot/system/updated/updated_bp.py) builds on.

The wrapper subclasses the stock Updater and swaps some of the stock module's functions for ones that call them. When
an upstream sync renames or reshapes one of them, this fails on the sync's PR, not on a device whose updater then
runs without BluePilot's additions (or, for the ones main() looks up, without its local-build guard)."""
import inspect
import os
import unittest

from openpilot.common.basedir import BASEDIR
from openpilot.bluepilot.system.updated import process, updated_bp
from openpilot.system.updated import updated as up


def _params(fn) -> list[str]:
  return list(inspect.signature(fn).parameters)


class TestStockUpdaterContract(unittest.TestCase):
  def test_module_names(self):
    for name in ("run", "init_overlay", "finalize_update", "handle_agnos_update", "set_consistent_flag", "main",
                 "Updater", "WaitTimeHelper", "LOCK_FILE", "STAGING_ROOT", "OVERLAY_MERGED", "FINALIZED",
                 "dismount_overlay", "OVERLAY_INIT"):
      self.assertTrue(hasattr(up, name), f"updated.{name} is gone")
    self.assertEqual(_params(up.run), ["cmd", "cwd"])
    self.assertEqual(_params(up.set_consistent_flag), ["consistent"])
    self.assertEqual(_params(up.WaitTimeHelper.sleep), ["self", "t"])

  def test_updater_methods(self):
    for name in ("update_available", "update_ready", "target_branch", "has_internet"):
      self.assertIsInstance(inspect.getattr_static(up.Updater, name), property, f"Updater.{name} is not a property")
    self.assertEqual(_params(up.Updater.set_params), ["self", "update_success", "failed_count", "exception"])
    for name in ("check_for_update", "fetch_update", "get_branch", "get_commit_hash"):
      self.assertTrue(callable(getattr(up.Updater, name, None)), f"Updater.{name} is gone")

  def test_main_looks_up_what_the_wrapper_swaps(self):
    """main() must build its Updater and WaitTimeHelper by module name, and the update steps must call the module's
    functions by name, or the wrapper's versions are never used."""
    main = inspect.getsource(up.main)
    self.assertIn("Updater()", main)
    self.assertIn("WaitTimeHelper()", main)
    self.assertIn("init_overlay()", main)
    self.assertIn("check_for_update()", main)
    self.assertIn("fetch_update()", main)
    self.assertIn("set_params(", main)
    fetch = inspect.getsource(up.Updater.fetch_update)
    self.assertIn('run(["git", "fetch", "origin"', fetch)
    self.assertIn("finalize_update()", fetch)
    self.assertIn("handle_agnos_update()", fetch)
    self.assertIn("lfs.sh", fetch)
    self.assertIn('"ls-remote"', inspect.getsource(up.Updater.check_for_update))
    agnos = inspect.getsource(up.handle_agnos_update)
    self.assertRegex(agnos, r"import .*\bflash_agnos_update\b")  # imported at call time: the wrapper's copy is the one used
    self.assertIn("AGNOS_VERSION", agnos)

  def test_a_missing_init_file_makes_the_overlay_again(self):
    """The ownership repair takes the overlay down and removes OVERLAY_INIT: the stock init_overlay must then make
    the staging area again rather than reuse it."""
    init = inspect.getsource(up.init_overlay)
    self.assertIn("OVERLAY_INIT.is_file() and os.path.ismount(OVERLAY_MERGED)", init)
    self.assertIn("dismount_overlay()", init)
    self.assertIn('"mount", "-t", "overlay"', init)

  def test_agnos_flash_logs_each_partition(self):
    from openpilot.common.hardware.comma import agnos
    self.assertEqual(_params(agnos.flash_agnos_update)[:3], ["manifest_path", "target_slot_number", "cloudlog"])
    self.assertIn('cloudlog.info(f"Downloading and writing {partition[\'name\']}")', inspect.getsource(agnos))

  def test_the_panels_signal_the_stock_title(self):
    """The wrapper takes the stock module's process title; the panels find the updater by it."""
    for path in ("openpilot/selfdrive/ui/layouts/settings/software.py",
                 "openpilot/selfdrive/ui/sunnypilot/layouts/settings/software.py",
                 "bluepilot/ui/widgets/software_card.py"):
      with open(os.path.join(BASEDIR, path)) as f:
        self.assertIn(updated_bp.STOCK_TITLE, f.read(), path)
    from openpilot.system.manager import process as manager_process
    self.assertIn("setproctitle(proc)", inspect.getsource(manager_process.launcher))  # why the wrapper sets its own

  def test_manager_runs_the_wrapper_as_updated(self):
    from openpilot.common.bluepilot import is_bluepilot
    if not is_bluepilot():
      self.skipTest("not a BluePilot build")
    from openpilot.bluepilot.system.manager.restarting_process import RestartingPythonProcess
    from openpilot.system.manager.process_config import managed_processes
    p = managed_processes[process.NAME]
    assert isinstance(p, RestartingPythonProcess)
    self.assertEqual(p.module, process.MODULE)

  def test_replace_keeps_the_stock_entry_s_conditions(self):
    from openpilot.system.manager.process import PythonProcess
    calls = []

    def stock_should_run(started, params, CP):
      calls.append(started)
      return not started

    other = PythonProcess("other", "x.y", stock_should_run)
    procs = process.replace([other, PythonProcess("updated", "openpilot.system.updated.updated", stock_should_run,
                                                  enabled=False)])
    self.assertIs(procs[0], other)
    self.assertEqual((procs[1].name, procs[1].module, procs[1].enabled), ("updated", process.MODULE, False))

    class P:
      off = False

      def get_bool(self, key):
        return self.off if key == "DisableUpdates" else False
    params = P()
    self.assertTrue(procs[1].should_run(False, params, None))
    self.assertFalse(procs[1].should_run(True, params, None))
    params.off = True
    self.assertFalse(procs[1].should_run(False, params, None))


if __name__ == "__main__":
  unittest.main()
