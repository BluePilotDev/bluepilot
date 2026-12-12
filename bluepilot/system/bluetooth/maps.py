"""Offline OpenStreetMap data for mapd, chosen and downloaded from a paired Companion while parked.

The selection is kept in the params the comma's own OSM panel writes, so either one can change it, and mapd_manager
downloads it the same way for both. Codes are those of mapd's region lists: two capital letters for a country and, for
the United States only, a state (two letters) or All. The comma four's settings have no OSM panel.
"""
import json
import math
import os
from pathlib import Path
import platform
import re
import time

from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params

from bluepilot.system.bluetooth import pairing

REVISION = 1
CODE = re.compile(r"[A-Z]{2}")
ALL_STATES = "All"
MAX_TITLE = 64
MAX_REQUEST = 256
MAX_VERSION = 64
SIZE_SECONDS = 30
MAX_FILES = 10 ** 7

_size: tuple[float, int] | None = None


def _memory():
  # mapd_manager keeps the running download in the memory params; macOS builds have only the one store.
  return Params("/dev/shm/params") if platform.system() != "Darwin" else Params()


def _offline():
  return Path(Paths.mapd_root()) / "offline"


def _text(value, limit):
  if isinstance(value, bytes):
    value = value.decode("utf-8", "replace")
  if not isinstance(value, str):
    return None
  value = value.strip()
  return value if 0 < len(value) <= limit and value.isprintable() else None


def _count(value):
  return value if type(value) is int and 0 <= value <= MAX_FILES else None


def _map_size():
  """Bytes of downloaded map data, measured at most every 30 seconds: the folder holds many small files."""
  global _size
  now = time.monotonic()
  if _size is not None and now - _size[0] < SIZE_SECONDS:
    return _size[1]
  total = 0
  folders = [str(_offline())] if _offline().is_dir() else []
  while folders:
    try:
      with os.scandir(folders.pop()) as entries:
        for entry in entries:
          if entry.is_file(follow_symlinks=False):
            total += entry.stat(follow_symlinks=False).st_size
          elif entry.is_dir(follow_symlinks=False):
            folders.append(entry.path)
    except OSError:
      pass
  _size = (now, total)
  return total


def _forget_size():
  global _size
  _size = None


def _downloading(memory):
  return bool(memory.get("OSMDownloadLocations"))


def _region(params, key):
  code = params.get(f"{key}Name")
  code = code.decode() if isinstance(code, bytes) else code
  title = _text(params.get(f"{key}Title"), MAX_TITLE)
  return code if isinstance(code, str) else None, title


def snapshot(params, memory=None):
  memory = _memory() if memory is None else memory
  country, country_title = _region(params, "OsmLocation")
  state, state_title = _region(params, "OsmState")
  country_ok = country is not None and CODE.fullmatch(country) is not None
  state_ok = country == "US" and state is not None and (state == ALL_STATES or CODE.fullmatch(state) is not None)
  try:
    downloaded = float(params.get("OsmDownloadedDate") or 0)
  except (TypeError, ValueError):
    downloaded = 0
  progress = params.get("OSMDownloadProgress")
  done = _count(progress.get("downloaded_files")) if isinstance(progress, dict) else None
  total = _count(progress.get("total_files")) if isinstance(progress, dict) else None
  downloading = _downloading(memory)
  pending = params.get_bool("OsmDbUpdatesCheck")
  deleting = params.get_bool("Mapd_ClearCache")
  if deleting:
    _forget_size()
  return {
    "revision": REVISION,
    "parked": pairing.parked(),
    "version": _text(params.get("MapdVersion"), MAX_VERSION),
    "country": {"code": country, "title": country_title or country} if country_ok else None,
    "state": {"code": state, "title": state_title or state} if state_ok else None,
    "downloadedAt": downloaded if math.isfinite(downloaded) and 0 < downloaded < 1e11 else None,
    "size": None if deleting else _map_size(),
    "deleting": deleting,
    "downloading": downloading,
    "progress": {"done": done, "total": total} if downloading and done is not None and total and done <= total else None,
    "pending": pending,
    # As the comma's panel judges it: a requested download that stopped short of its file count.
    "failed": pending and not downloading and done is not None and bool(total) and done < total,
    "outdated": bool(params.get("Offroad_OSMUpdateRequired")),
  }


# Busy or driving is an answer, not an error: over Wi-Fi a refused command would end the session.
ACCEPTED, DRIVING, DOWNLOADING, DELETING, NO_REGION = range(5)


def _refusal(params, memory):
  if not pairing.parked():
    return DRIVING
  if _downloading(memory):
    return DOWNLOADING
  # mapd_manager deletes within a second, and the delete clears the saved region too.
  if params.get_bool("Mapd_ClearCache"):
    return DELETING
  return ACCEPTED


def select(params, value, memory=None):
  """Saves a region and starts its download, as choosing one on the comma's OSM panel does. Returns ACCEPTED or why not."""
  memory = _memory() if memory is None else memory
  if not isinstance(value, bytes) or len(value) > MAX_REQUEST:
    raise ValueError("Invalid map region")
  try:
    request = json.loads(value)
  except (UnicodeDecodeError, ValueError) as error:
    raise ValueError("Invalid map region") from error
  if not isinstance(request, dict) or set(request) - {"country", "countryTitle", "state", "stateTitle"}:
    raise ValueError("Invalid map region")
  country, state = request.get("country"), request.get("state")
  country_title = _text(request.get("countryTitle"), MAX_TITLE)
  state_title = _text(request.get("stateTitle"), MAX_TITLE)
  if not isinstance(country, str) or not CODE.fullmatch(country) or country_title is None:
    raise ValueError("Invalid map country")
  if country == "US":
    if not isinstance(state, str) or not (state == ALL_STATES or CODE.fullmatch(state)) or state_title is None:
      raise ValueError("Choose a state, or all states")
  elif state is not None or request.get("stateTitle") is not None:
    raise ValueError("Only the United States has states")
  if (refusal := _refusal(params, memory)) != ACCEPTED:
    return refusal

  params.put_bool("OsmLocal", True)
  params.put("OsmLocationName", country)
  params.put("OsmLocationTitle", country_title)
  if country == "US":
    params.put("OsmStateName", state)
    params.put("OsmStateTitle", state_title)
  else:
    params.remove("OsmStateName")
    params.remove("OsmStateTitle")
  params.put_bool("OsmDbUpdatesCheck", True)
  return ACCEPTED


UPDATE, DELETE = 0, 1


def request(params, action, memory=None):
  """0 downloads the saved region again; 1 deletes every downloaded map and the selection. Returns ACCEPTED or why not."""
  if action not in (UPDATE, DELETE):
    raise ValueError("Unknown map action")
  memory = _memory() if memory is None else memory
  if (refusal := _refusal(params, memory)) != ACCEPTED:
    return refusal
  if action == UPDATE:
    if snapshot(params, memory)["country"] is None:
      return NO_REGION
    params.put_bool("OsmDbUpdatesCheck", True)
  else:
    params.put_bool("Mapd_ClearCache", True)
    _forget_size()
  return ACCEPTED
