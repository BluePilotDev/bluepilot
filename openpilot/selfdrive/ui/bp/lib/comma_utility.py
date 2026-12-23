import http.client
import threading
import urllib.request  # noqa: F401 -- shared opener, also used by the offscreen tests
from enum import Enum, auto

from openpilot.common.swaglog import cloudlog
from openpilot.bluepilot.system.comma_utility import DESTINATION, URL as URL, download
from openpilot.selfdrive.ui.ui_state import ui_state


class DownloadState(Enum):
  READY = auto()
  DOWNLOADING = auto()
  SAVED = auto()
  FAILED = auto()


class CommaUtilityDownload:
  def __init__(self):
    self.state = DownloadState.READY

  def can_start(self) -> bool:
    return ui_state.is_offroad() and self.state is not DownloadState.DOWNLOADING

  def start(self) -> None:
    if self.can_start():
      self.state = DownloadState.DOWNLOADING
      threading.Thread(target=self._download, daemon=True).start()

  def _download(self) -> None:
    try:
      download(DESTINATION)
    except (OSError, http.client.HTTPException, ValueError):
      cloudlog.exception("Comma Utility download failed")
      self.state = DownloadState.FAILED
    else:
      self.state = DownloadState.SAVED


comma_utility = CommaUtilityDownload()
