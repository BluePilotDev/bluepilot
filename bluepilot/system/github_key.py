"""BluePilot: back up and restore the comma's GitHub SSH key, as the Comma Utility does, from the Software page.

A device that installs from a private repository over SSH keeps its GitHub key in /home/comma/.ssh (github,
github.pub and config). On AGNOS /home is an overlay on /usr/default/home, on the read-only system partition: a
key written only to /home is gone at the next reboot, and the copy in /usr/default is gone after an AGNOS update,
which replaces the system partition. /data survives both.

The backup uses the Comma Utility's folder and layout (/data/commautil/backups/ssh: .ssh/, persist_comma/ and
metadata.txt), so either tool restores what the other saved. A restore writes the key to /home/comma/.ssh and to
/usr/default/home/comma/.ssh (with sudo, the system partition remounted read-write for the copy). Unlike the Comma
Utility's restore it leaves /persist/comma alone: that is the device's own identity, on a partition AGNOS updates
don't touch.
"""
import os
import subprocess
import time
from collections.abc import Callable
from dataclasses import dataclass

from openpilot.common.utils import atomic_write

KEY_FILES = ("github", "github.pub", "config")
PRIVATE = "github"
SUDO = ("sudo", "-n")
COMMAND_TIMEOUT = 20.0
TEST_TIMEOUT = 20.0
AUTHENTICATED = "successfully authenticated"
DATE_LABEL = "Backup Date:"


@dataclass(frozen=True)
class Paths:
  home: str = "/home/comma/.ssh"
  system: str = "/usr/default/home/comma/.ssh"   # what /home starts from at each boot
  persist: str = "/persist/comma"
  backup: str = "/data/commautil/backups/ssh"
  remount: str | None = "/"                      # the read-only mount system is on; None: writable as it is

  @property
  def backup_keys(self) -> str:
    return os.path.join(self.backup, ".ssh")

  @property
  def backup_persist(self) -> str:
    return os.path.join(self.backup, "persist_comma")

  @property
  def metadata(self) -> str:
    return os.path.join(self.backup, "metadata.txt")


PATHS = Paths()


@dataclass(frozen=True)
class KeyState:
  on_device: bool = False       # all three files in /home/comma/.ssh
  kept: bool = False            # the system copy matches: the key survives a reboot (not an AGNOS update)
  backed_up: bool = False       # a complete backup in /data
  backup_current: bool = False  # and it matches the key on the device
  backup_date: str = ""

  @property
  def needs_backup(self) -> bool:
    return self.on_device and not self.backup_current

  @property
  def needs_restore(self) -> bool:
    return self.backed_up and not self.on_device


def _read(folder: str) -> dict[str, bytes] | None:
  """The three key files in folder, or None if any is missing or unreadable."""
  files = {}
  for name in KEY_FILES:
    try:
      with open(os.path.join(folder, name), "rb") as f:
        files[name] = f.read()
    except OSError:
      return None
  return files


def backup_date(paths: Paths = PATHS) -> str:
  try:
    with open(paths.metadata) as f:
      for line in f:
        if line.startswith(DATE_LABEL):
          return line[len(DATE_LABEL):].strip()
  except OSError:
    pass
  return ""


def read_state(paths: Paths = PATHS) -> KeyState:
  home, system, backup = _read(paths.home), _read(paths.system), _read(paths.backup_keys)
  return KeyState(on_device=home is not None, kept=home is not None and system == home, backed_up=backup is not None,
                  backup_current=home is not None and backup == home, backup_date=backup_date(paths) if backup else "")


def _mode(name: str) -> int:
  return 0o600 if name == PRIVATE else 0o644


def _write(path: str, data: bytes, mode: int) -> None:
  with atomic_write(path, "wb", overwrite=True) as f:
    f.write(data)
    os.fchmod(f.fileno(), mode)


def backup(paths: Paths = PATHS, now: float | None = None) -> None:
  """Copy the key, and what /persist/comma holds, to the backup. Raises FileNotFoundError with no key on the device."""
  files = _read(paths.home)
  if files is None:
    raise FileNotFoundError(f"no GitHub key in {paths.home}")
  for folder in (paths.backup_keys, paths.backup_persist):
    os.makedirs(folder, exist_ok=True)
    os.chmod(folder, 0o700)
  for name, data in files.items():
    _write(os.path.join(paths.backup_keys, name), data, _mode(name))
  try:
    entries = sorted(os.scandir(paths.persist), key=lambda e: e.name)
  except OSError:
    entries = []
  for entry in entries:
    if not entry.is_file(follow_symlinks=False):
      continue
    try:
      with open(entry.path, "rb") as f:
        data = f.read()
    except OSError:
      continue  # one the comma user can't read stays out
    _write(os.path.join(paths.backup_persist, entry.name), data, entry.stat().st_mode & 0o777)
  stamp = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now))
  with atomic_write(paths.metadata, "w", overwrite=True) as f:
    f.write(f"{DATE_LABEL} {stamp}\nBackup Contents:\n- ~/.ssh/ files\n- /persist/comma/ contents\n")


def _run(command: list[str], run: Callable = subprocess.run) -> None:
  run(command, capture_output=True, text=True, timeout=COMMAND_TIMEOUT, check=True)


def keep(paths: Paths = PATHS, sudo: tuple[str, ...] = SUDO, run: Callable = subprocess.run) -> None:
  """Copy the key in /home/comma/.ssh to the system copy, so it is there after a reboot."""
  if _read(paths.home) is None:
    raise FileNotFoundError(f"no GitHub key in {paths.home}")
  owner = ["-o", str(os.getuid()), "-g", str(os.getgid())]
  if paths.remount:
    _run([*sudo, "mount", "-o", "remount,rw", paths.remount], run)
  try:
    _run([*sudo, "install", "-d", "-m", "700", *owner, paths.system], run)
    for name in KEY_FILES:
      _run([*sudo, "install", "-m", f"{_mode(name):o}", *owner, os.path.join(paths.home, name),
            os.path.join(paths.system, name)], run)
  finally:
    if paths.remount:
      try:
        _run([*sudo, "mount", "-o", "remount,ro", paths.remount], run)
      except (OSError, subprocess.SubprocessError):
        pass  # still read-write until the next boot: no worse than the Comma Utility leaves it


def restore(paths: Paths = PATHS, sudo: tuple[str, ...] = SUDO, run: Callable = subprocess.run) -> None:
  """Put the backed-up key in /home/comma/.ssh and in the system copy. Raises FileNotFoundError with no backup."""
  files = _read(paths.backup_keys)
  if files is None:
    raise FileNotFoundError(f"no complete backup in {paths.backup_keys}")
  os.makedirs(paths.home, exist_ok=True)
  os.chmod(paths.home, 0o700)
  for name, data in files.items():
    _write(os.path.join(paths.home, name), data, _mode(name))
  keep(paths, sudo, run)


def check_github(run: Callable = subprocess.run, timeout: float = TEST_TIMEOUT) -> bool:
  """Whether GitHub accepts the key: ssh -T answers with a greeting and exit status 1 when it does."""
  try:
    out = run(["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "git@github.com"],
              capture_output=True, text=True, timeout=timeout, check=False)
  except (OSError, subprocess.SubprocessError):
    return False
  return AUTHENTICATED in (out.stdout or "") + (out.stderr or "")
