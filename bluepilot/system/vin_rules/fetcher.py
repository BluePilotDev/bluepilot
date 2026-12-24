"""Downloads vin_rules_v1.json from GitHub once a day when there is a network; the car code reads it at the next boot."""
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

import requests

from opendbc.sunnypilot.car.ford.fingerprints_ext import VIN_RULES_DIR, VIN_RULES_NAME, parse_vin_rules

URL = "https://raw.githubusercontent.com/BluePilotDev/opendbc/bp-full/opendbc/sunnypilot/car/ford/" + VIN_RULES_NAME
INTERVAL = 24 * 3600
RETRY = 600
POLL = 10

CHECKED = "last_checked"        # mtime = the last finished check
REFRESH = "refresh_requested"   # present = download now (the vehicle page's reload button)

UPDATED, CURRENT, FAILED = "updated", "current", "failed"


def _revision(path: Path) -> int:
  try:
    return parse_vin_rules(json.loads(path.read_text()))[0]
  except (OSError, ValueError, KeyError, TypeError, AttributeError):
    return -1


def fetch_once(url: str = URL, directory: Path = VIN_RULES_DIR) -> str:
  """One attempt: UPDATED if a newer valid file was written, CURRENT if ours is as new, else FAILED."""
  try:
    directory.mkdir(exist_ok=True)  # not the parents: /data/media/0 exists on a device only
    response = requests.get(url, timeout=10)
    if response.status_code == 404:  # nothing published at that URL: check again tomorrow, not in ten minutes
      return CURRENT
    response.raise_for_status()
    revision, _ = parse_vin_rules(response.json())
    target = directory / VIN_RULES_NAME
    if revision <= _revision(target):
      return CURRENT
    tmp = target.with_name(f"{VIN_RULES_NAME}.{os.getpid()}.tmp")
    tmp.write_bytes(response.content)
    os.replace(tmp, target)
    return UPDATED
  except (requests.RequestException, OSError, ValueError, KeyError, TypeError, AttributeError):
    return FAILED


def request_refresh(directory: Path = VIN_RULES_DIR) -> None:
  (directory / REFRESH).touch()


def due(directory: Path = VIN_RULES_DIR, now: float | None = None) -> bool:
  if (directory / REFRESH).exists():
    return True
  try:
    return (now or datetime.now().timestamp()) - (directory / CHECKED).stat().st_mtime >= INTERVAL
  except OSError:
    return True


def check(url: str = URL, directory: Path = VIN_RULES_DIR) -> str:
  """fetch_once, then restart the daily clock and clear a request unless it failed."""
  status = fetch_once(url, directory)
  if status != FAILED:
    (directory / CHECKED).touch()
    (directory / REFRESH).unlink(missing_ok=True)
  return status


def main() -> None:
  if "--once" in sys.argv:
    print(check())
    return
  retry_at = 0.0
  while True:
    requested = (VIN_RULES_DIR / REFRESH).exists()
    if due() and (requested or time.monotonic() >= retry_at):
      if check() == FAILED:
        retry_at = time.monotonic() + RETRY
    time.sleep(POLL)


if __name__ == "__main__":
  main()
