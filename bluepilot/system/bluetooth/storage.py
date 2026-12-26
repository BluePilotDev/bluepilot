"""Storage summaries and preview-cache maintenance for the parked Companion."""
import shutil

from bluepilot.backend.companion_download import DOWNLOAD_SLOT
from bluepilot.backend.companion_exports import ready_storage
from bluepilot.backend.companion_preview import ROAD
from bluepilot.backend.companion_preview_cache import PREVIEWS
from bluepilot.system.bluetooth import bond, pairing, setup


def report(identity, *, clear_previews=False):
  with pairing.pairing_lock():
    if identity is None or not pairing.parked() or not bond.trusted(identity):
      raise PermissionError("Park and pair before reading Companion storage")
    disk = shutil.disk_usage(setup.STATE)
    try:
      generation = bond.generation(identity, initialize=False)
    except (FileNotFoundError, PermissionError):
      exports = {"count": 0, "bytes": 0}
    else:
      exports = ready_storage(generation)
    result = {"revision": 1, "disk": {"total": disk.total, "free": disk.free}, "readyExports": exports}
    if clear_previews:
      # A download can be preparing a preview or serving the finished MP4.
      # Acquire after the pairing lock only with a nonblocking attempt.
      if not DOWNLOAD_SLOT.acquire(blocking=False):
        result["busy"] = True
      else:
        try:
          if not pairing.parked():
            raise PermissionError("Park the comma before clearing previews")
          ROAD.finish()
          result["cleared"] = PREVIEWS.clear()
        finally:
          DOWNLOAD_SLOT.release()
    result["previews"] = PREVIEWS.usage()
    return result
