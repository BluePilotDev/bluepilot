"""Per-recording cleanup priority shared by Companion and loggerd."""
import os
from pathlib import Path
import re
import stat

from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths

MARKERS = (Path(Paths.comma_home()) if PC else Path("/data/bluepilot")) / "retained-recordings"
ROUTE_NAME = re.compile(r"[A-Za-z0-9_-]{1,255}")


def is_prioritized(route: str) -> bool:
  if ROUTE_NAME.fullmatch(route) is None:
    return False
  try:
    return stat.S_ISREG((MARKERS / route).lstat().st_mode)
  except OSError:
    return False


def prioritize(route: str, keep: bool) -> bool:
  if ROUTE_NAME.fullmatch(route) is None:
    raise ValueError("Invalid recording name")
  if keep:
    MARKERS.mkdir(parents=True, exist_ok=True)
  try:
    directory = os.open(MARKERS, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
  except FileNotFoundError:
    if keep:
      raise
    return False
  try:
    if keep:
      try:
        os.close(os.open(route, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644, dir_fd=directory))
      except FileExistsError:
        pass
    else:
      try:
        os.unlink(route, dir_fd=directory)
      except FileNotFoundError:
        pass
    return is_prioritized(route)
  finally:
    os.close(directory)


def prioritized_segments(segments: list[str]) -> set[str]:
  try:
    with os.scandir(MARKERS) as entries:
      routes = {entry.name for entry in entries if entry.is_file(follow_symlinks=False)}
  except OSError:
    return set()
  return {segment for segment in segments if segment.rpartition("--")[0] in routes}


def pinned_routes() -> set[str]:
  """The recordings kept longer, which Companion calls pinned."""
  try:
    with os.scandir(MARKERS) as entries:
      return {entry.name for entry in entries if entry.is_file(follow_symlinks=False) and ROUTE_NAME.fullmatch(entry.name)}
  except OSError:
    return set()
