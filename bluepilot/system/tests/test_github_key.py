import os
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock

from openpilot.bluepilot.system import github_key as gk

KEY = {"github": b"private key\n", "github.pub": b"ssh-ed25519 AAAA public\n", "config": b"Host github.com\n  Port 443\n"}


def mode(path: Path) -> int:
  return stat.S_IMODE(path.stat().st_mode)


class KeyTest(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    root = Path(self.tmp.name)
    self.paths = gk.Paths(home=str(root / "home"), system=str(root / "default"), persist=str(root / "persist"),
                          backup=str(root / "data/commautil/backups/ssh"), remount=None)

  def tearDown(self):
    self.tmp.cleanup()

  def put(self, folder: str, files: dict[str, bytes] = KEY) -> None:
    os.makedirs(folder, exist_ok=True)
    for name, data in files.items():
      Path(folder, name).write_bytes(data)


class TestState(KeyTest):
  def test_nothing_anywhere(self):
    state = gk.read_state(self.paths)
    self.assertEqual(state, gk.KeyState())
    self.assertFalse(state.needs_backup)
    self.assertFalse(state.needs_restore)

  def test_key_only_in_home_is_not_kept_and_needs_a_backup(self):
    self.put(self.paths.home)
    state = gk.read_state(self.paths)
    self.assertTrue(state.on_device)
    self.assertFalse(state.kept)
    self.assertTrue(state.needs_backup)

  def test_an_incomplete_key_is_not_on_the_device(self):
    self.put(self.paths.home, {"github": KEY["github"], "github.pub": KEY["github.pub"]})
    self.assertFalse(gk.read_state(self.paths).on_device)

  def test_after_an_agnos_update_the_backup_is_left_to_restore(self):
    self.put(self.paths.backup_keys)
    Path(self.paths.metadata).write_text("Backup Date: 2026-11-22 01:34:10\nLast SSH Test: x\n")
    state = gk.read_state(self.paths)
    self.assertTrue(state.needs_restore)
    self.assertFalse(state.needs_backup)
    self.assertEqual(state.backup_date, "2026-11-22 01:34:10")

  def test_a_backup_of_another_key_is_out_of_date(self):
    self.put(self.paths.home)
    self.put(self.paths.system)
    self.put(self.paths.backup_keys, {**KEY, "github": b"older key\n"})
    state = gk.read_state(self.paths)
    self.assertTrue(state.kept)
    self.assertTrue(state.backed_up)
    self.assertFalse(state.backup_current)
    self.assertTrue(state.needs_backup)


class TestBackup(KeyTest):
  def test_backup_in_the_comma_utility_layout(self):
    self.put(self.paths.home)
    self.put(self.paths.persist, {"id_rsa": b"device key\n", "id_rsa.pub": b"device pub\n"})
    os.chmod(Path(self.paths.persist, "id_rsa"), 0o640)
    os.mkdir(Path(self.paths.persist, "subdir"))
    gk.backup(self.paths, now=0)

    keys, persist = Path(self.paths.backup_keys), Path(self.paths.backup_persist)
    self.assertEqual({p.name: p.read_bytes() for p in keys.iterdir()}, KEY)
    self.assertEqual(mode(keys / "github"), 0o600)
    self.assertEqual(mode(keys / "config"), 0o644)
    # the Comma Utility's integrity check wants both folders at 700
    self.assertEqual((mode(keys), mode(persist)), (0o700, 0o700))
    self.assertEqual(sorted(p.name for p in persist.iterdir()), ["id_rsa", "id_rsa.pub"])
    self.assertEqual(mode(persist / "id_rsa"), 0o640)
    self.assertTrue(Path(self.paths.metadata).read_text().startswith("Backup Date: "))
    state = gk.read_state(self.paths)
    self.assertTrue(state.backup_current)
    self.assertFalse(state.needs_backup)
    self.assertTrue(state.backup_date)

  def test_no_key_no_backup(self):
    with self.assertRaises(FileNotFoundError):
      gk.backup(self.paths)
    self.assertFalse(Path(self.paths.backup).exists())

  def test_backup_replaces_an_older_one(self):
    self.put(self.paths.home)
    self.put(self.paths.backup_keys, {**KEY, "github": b"older key\n"})
    gk.backup(self.paths)
    self.assertEqual(Path(self.paths.backup_keys, "github").read_bytes(), KEY["github"])


class TestRestore(KeyTest):
  def test_restore_writes_home_and_the_system_copy(self):
    self.put(self.paths.backup_keys)
    gk.restore(self.paths, sudo=())
    home, system = Path(self.paths.home), Path(self.paths.system)
    for folder in (home, system):
      self.assertEqual({p.name: p.read_bytes() for p in folder.iterdir()}, KEY)
      self.assertEqual(mode(folder / "github"), 0o600)
      self.assertEqual(mode(folder / "github.pub"), 0o644)
    self.assertEqual((mode(home), mode(system)), (0o700, 0o700))
    state = gk.read_state(self.paths)
    self.assertTrue(state.on_device and state.kept and state.backup_current)

  def test_restore_leaves_persist_alone(self):
    self.put(self.paths.backup_keys)
    self.put(self.paths.backup_persist, {"id_rsa": b"backed up\n"})
    self.put(self.paths.persist, {"id_rsa": b"device\n"})
    gk.restore(self.paths, sudo=())
    self.assertEqual(Path(self.paths.persist, "id_rsa").read_bytes(), b"device\n")

  def test_no_backup_changes_nothing(self):
    self.put(self.paths.backup_keys, {"github": KEY["github"]})
    with self.assertRaises(FileNotFoundError):
      gk.restore(self.paths, sudo=())
    self.assertFalse(Path(self.paths.home).exists())

  def test_keep_remounts_the_system_partition_around_the_copy(self):
    self.put(self.paths.home)
    run = MagicMock()
    paths = gk.Paths(home=self.paths.home, system="/usr/default/home/comma/.ssh", remount="/")
    gk.keep(paths, run=run)
    commands = [c.args[0] for c in run.call_args_list]
    owner = ["-o", str(os.getuid()), "-g", str(os.getgid())]
    self.assertEqual(commands[0], ["sudo", "-n", "mount", "-o", "remount,rw", "/"])
    self.assertEqual(commands[1], ["sudo", "-n", "install", "-d", "-m", "700", *owner, paths.system])
    self.assertEqual(commands[2], ["sudo", "-n", "install", "-m", "600", *owner, os.path.join(paths.home, "github"),
                                   os.path.join(paths.system, "github")])
    self.assertEqual(commands[-1], ["sudo", "-n", "mount", "-o", "remount,ro", "/"])
    self.assertEqual(len(commands), 6)

  def test_a_failed_copy_still_remounts_read_only(self):
    self.put(self.paths.home)
    calls = []

    def run(command, **kwargs):
      calls.append(command)
      if "install" in command:
        raise subprocess.CalledProcessError(1, command)

    with self.assertRaises(subprocess.CalledProcessError):
      gk.keep(gk.Paths(home=self.paths.home, system="/x", remount="/"), sudo=(), run=run)
    self.assertEqual(calls[-1], ["mount", "-o", "remount,ro", "/"])


class TestCheckGithub(unittest.TestCase):
  def test_greeting_on_stderr_means_accepted(self):
    run = MagicMock(return_value=subprocess.CompletedProcess([], 1, "", "Hi you! You've successfully authenticated, but"))
    self.assertTrue(gk.check_github(run))
    self.assertIn("BatchMode=yes", run.call_args.args[0])

  def test_refused_or_unreachable(self):
    self.assertFalse(gk.check_github(MagicMock(return_value=subprocess.CompletedProcess([], 255, "", "Permission denied"))))
    self.assertFalse(gk.check_github(MagicMock(side_effect=subprocess.TimeoutExpired("ssh", 1))))


if __name__ == "__main__":
  unittest.main()
