"""Readback of pandad's existing firmware comparison for Device Health."""

import os
from pathlib import Path
import time

from openpilot.common.utils import atomic_write

FIRMWARE_STATUS = Path("/dev/shm/bluepilot-panda-firmware")
CLOCK = getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)


def boot_time() -> float:
  return time.clock_gettime(CLOCK)


def record_firmware_match(matches: bool | None) -> None:
  """Record only the result. A status file error must never fail a firmware check."""
  try:
    if matches is None:
      FIRMWARE_STATUS.unlink(missing_ok=True)
      return
    with atomic_write(str(FIRMWARE_STATUS), overwrite=True) as stream:
      stream.write(f"{os.getpid()} {boot_time()} {int(matches)}\n")
  except OSError:
    pass


def firmware_check(pid: int) -> tuple[float, bool] | None:
  """Read the comparison timestamp and result for the running wrapper."""
  try:
    recorded_pid, timestamp, result = FIRMWARE_STATUS.read_text().split()
    checked_at = float(timestamp)
    if int(recorded_pid) == pid and 0 < checked_at <= boot_time() and result in ("0", "1"):
      return checked_at, result == "1"
  except (OSError, ValueError):
    pass
  return None
