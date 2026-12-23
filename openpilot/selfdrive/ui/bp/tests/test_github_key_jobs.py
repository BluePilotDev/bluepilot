import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

from openpilot.bluepilot.system import github_key as gk
from openpilot.selfdrive.ui.bp.layouts.settings import utilities_dialog as ud
from openpilot.selfdrive.ui.bp.lib import github_key_jobs as kj
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.system.ui.widgets import DialogResult

KEY = {"github": b"private\n", "github.pub": b"public\n", "config": b"Host github.com\n"}


class Dialog:
  """ConfirmDialogBP's arguments, without its fonts."""
  def __init__(self, text, confirm_text, cancel_text=None, callback=None):
    self.text, self.confirm_text, self.callback = text, confirm_text, callback


class JobsTest(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    root = Path(self.tmp.name)
    self.paths = gk.Paths(home=str(root / "home"), system=str(root / "default"), persist=str(root / "persist"),
                          backup=str(root / "backup"), remount=None)
    self.jobs = kj.KeyJobs(self.paths)
    self.pushed = []
    push = patch.object(kj.gui_app, "push_widget", side_effect=self.pushed.append)
    dialog = patch.object(kj, "ConfirmDialogBP", Dialog)
    for p in (push, dialog):
      p.start()
      self.addCleanup(p.stop)

  def tearDown(self):
    self.tmp.cleanup()

  def put_key(self, folder: str) -> None:
    Path(folder).mkdir(parents=True, exist_ok=True)
    for name, data in KEY.items():
      Path(folder, name).write_bytes(data)

  def answer(self, result: DialogResult) -> None:
    dialog = self.pushed.pop()
    dialog.callback(result)


class TestPendingAgnos(unittest.TestCase):
  def test_only_a_different_known_version(self):
    with tempfile.TemporaryDirectory() as root:
      Path(root, "launch_env.sh").write_text('export AGNOS_VERSION="20.7"\n')
      for running, want in (("20.6", "20.7"), ("20.7", ""), ("", "")):
        with self.subTest(running=running), patch.object(kj, "os_version", return_value=running):
          self.assertEqual(kj.pending_agnos(root), want)
      with patch.object(kj, "os_version", return_value="20.6"):
        self.assertEqual(kj.pending_agnos(str(Path(root, "missing"))), "")


class TestInstallUpdate(JobsTest):
  def install(self, agnos: str, question: str | None = "Install?"):
    reboot = MagicMock()
    with patch.object(kj, "pending_agnos", return_value=agnos):
      kj.install_update(reboot, question, self.jobs)
    return reboot

  def test_no_agnos_asks_the_usual_question(self):
    self.put_key(self.paths.home)
    reboot = self.install("")
    self.assertEqual(self.pushed[-1].confirm_text, "Reboot")
    self.answer(DialogResult.CANCEL)
    reboot.assert_not_called()
    reboot = self.install("")
    self.answer(DialogResult.CONFIRM)
    reboot.assert_called_once_with()
    self.assertFalse(Path(self.paths.backup).exists())

  def test_the_home_button_reboots_without_asking(self):
    self.install("", question=None).assert_called_once_with()
    self.assertEqual(self.pushed, [])

  def test_agnos_without_a_key_asks_nothing_new(self):
    self.install("20.7", question=None).assert_called_once_with()
    self.assertEqual(self.pushed, [])

  def test_agnos_with_a_current_backup_asks_nothing_new(self):
    self.put_key(self.paths.home)
    gk.backup(self.paths)
    self.install("20.7", question=None).assert_called_once_with()

  def test_agnos_backs_the_key_up_then_reboots(self):
    self.put_key(self.paths.home)
    reboot = self.install("20.7", question=None)
    reboot.assert_not_called()
    self.assertTrue("AGNOS 20.7" in self.pushed[-1].text, self.pushed[-1].text)
    self.answer(DialogResult.CONFIRM)
    reboot.assert_called_once_with()
    self.assertTrue(gk.read_state(self.paths).backup_current)

  def test_agnos_cancel_neither_backs_up_nor_reboots(self):
    self.put_key(self.paths.home)
    reboot = self.install("20.7")
    self.answer(DialogResult.CANCEL)
    reboot.assert_not_called()
    self.assertFalse(Path(self.paths.backup).exists())

  def test_a_failed_backup_does_not_reboot(self):
    self.put_key(self.paths.home)
    reboot = self.install("20.7")
    with patch.object(kj.gk, "backup", side_effect=PermissionError("denied")), patch.object(kj.cloudlog, "exception"):
      self.answer(DialogResult.CONFIRM)
    reboot.assert_not_called()
    self.assertTrue("denied" in self.pushed[-1].text, self.pushed[-1].text)


class TestJobs(JobsTest):
  def run_job(self, job: str) -> None:
    with patch.object(kj.threading, "Thread") as thread:
      self.assertTrue(self.jobs.start(job))
      self.assertFalse(self.jobs.start(job))  # one at a time
      self.assertEqual(self.jobs.running, job)
      thread.call_args.kwargs["target"](*thread.call_args.kwargs["args"])
    self.assertEqual(self.jobs.running, "")

  def test_backup(self):
    self.put_key(self.paths.home)
    self.run_job(kj.BACKUP)
    self.assertEqual(self.jobs.tone, hc.GOOD)
    self.assertTrue(self.jobs.state(force=True).backup_current)

  def test_restore_then_asks_github(self):
    self.put_key(self.paths.backup_keys)
    with patch.object(kj.gk, "restore") as restore, patch.object(kj.gk, "check_github", return_value=False):
      self.run_job(kj.RESTORE)
    restore.assert_called_once_with(self.paths)
    self.assertEqual(self.jobs.tone, hc.WORK)
    self.assertTrue("did not accept" in self.jobs.message, self.jobs.message)

  def test_a_failed_job_says_why(self):
    error = subprocess.CalledProcessError(1, ["sudo", "mount"], stderr="mount: / is busy\n")
    with patch.object(kj.gk, "keep", side_effect=error), patch.object(kj.cloudlog, "exception"):
      self.run_job(kj.KEEP)
    self.assertEqual((self.jobs.tone, self.jobs.message), (hc.BAD, "Keep failed: mount: / is busy"))


class TestPage(unittest.TestCase):
  def buttons(self, state: gk.KeyState, running: str = "", offroad: bool = True) -> dict:
    return {job: (enabled, primary) for job, _, enabled, primary in ud.key_buttons(state, running, offroad)}

  def test_after_an_agnos_update_restore_is_the_one_to_press(self):
    b = self.buttons(gk.KeyState(backed_up=True))
    self.assertEqual(b[ud.RESTORE], (True, True))
    self.assertFalse(b[ud.BACKUP][0])
    self.assertEqual(self.buttons(gk.KeyState(backed_up=True), offroad=False)[ud.RESTORE], (False, True))

  def test_a_key_not_backed_up_asks_for_a_backup(self):
    b = self.buttons(gk.KeyState(on_device=True, kept=True))
    self.assertEqual(b[ud.BACKUP], (True, True))
    self.assertEqual(b[ud.RESTORE], (False, False))

  def test_a_key_only_in_home_offers_keep(self):
    b = self.buttons(gk.KeyState(on_device=True, backed_up=True, backup_current=True))
    self.assertEqual(b[ud.KEEP], (True, True))
    self.assertNotIn(ud.RESTORE, b)

  def test_nothing_runs_while_a_job_does(self):
    b = self.buttons(gk.KeyState(on_device=True, kept=True, backed_up=True), running=kj.TEST)
    self.assertFalse(any(enabled for enabled, _ in b.values()))

  def test_rows(self):
    rows = ud.key_rows(gk.KeyState(backed_up=True, backup_date="2026-11-22 01:34:10"))
    self.assertEqual([(value, tone) for _, value, tone in rows],
                     [("Missing", hc.BAD), ("-", hc.IDLE), ("Saved Nov 22 01:34", hc.GOOD)])
    rows = ud.key_rows(gk.KeyState(on_device=True, backed_up=True, backup_date="d"))
    self.assertEqual([(value, tone) for _, value, tone in rows],
                     [("Present", hc.GOOD), ("Lost at reboot", hc.WORK), ("A different key, d", hc.WORK)])


if __name__ == "__main__":
  unittest.main()
