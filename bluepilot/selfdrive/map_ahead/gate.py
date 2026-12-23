"""
BluePilot: when bp_map_ahead runs. Kept apart from the process so process_config imports nothing heavy.

Only onroad, on a device with the rendered world (the comma 3X: the comma four has none, so settings restored from a
3X backup start nothing there), with the rendered world drawn (Minimal Driving View, scene 1, or 2, the old scenic road,
which the UI moves to 1), its map roads setting on, and maps downloaded by mapd. With any of those off the process is
not started and mapAheadBP is not sent.
"""
import functools
import os

from openpilot.common.hardware.hw import Paths
from openpilot.common.params import UnknownKeyName

PROCESS = "bp_map_ahead"
SCENES_DRAWN = (1, 2)   # BPDrivingScene; rendered_world.DRIVING_SCENES_DRAWN, not imported here to keep the UI out
NO_RENDERED_WORLD = ("mici",)  # device types whose UI has no rendered world: the comma four


@functools.cache
def has_rendered_world() -> bool:
  from openpilot.common.hardware import HARDWARE
  return HARDWARE.get_device_type() not in NO_RENDERED_WORLD


def maps_downloaded(root: str | None = None) -> bool:
  return os.path.isdir(os.path.join(Paths.mapd_root() if root is None else root, "offline"))


def should_run(started: bool, params, CP) -> bool:
  if not started or not params.get_bool("BPSceneMapRoads") or not params.get_bool("BPHideCameraView"):
    return False
  try:
    scene = int(params.get("BPDrivingScene", return_default=True) or 0)
  except (UnknownKeyName, TypeError, ValueError):
    return False
  return scene in SCENES_DRAWN and has_rendered_world() and maps_downloaded()
