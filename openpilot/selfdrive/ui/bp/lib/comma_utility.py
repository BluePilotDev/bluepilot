import http.client
import os
import threading
import urllib.request
from enum import Enum, auto

from openpilot.common.swaglog import cloudlog
from openpilot.common.utils import atomic_write
from openpilot.selfdrive.ui.ui_state import ui_state

URL = "https://raw.githubusercontent.com/tonesto7/op-utilities/main/CommaUtility.sh"
DESTINATION = "/data/CommaUtility.sh"
MAX_BYTES = 256 * 1024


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
      with urllib.request.urlopen(URL, timeout=15) as response:
        script = response.read(MAX_BYTES + 1)
        length = response.headers.get("Content-Length")
      if len(script) > MAX_BYTES or (length is not None and len(script) != int(length)):
        raise ValueError("Unexpected Comma Utility download size")
      if not script.startswith(b"#!/bin/bash\n"):
        raise ValueError("Unexpected Comma Utility script header")

      with atomic_write(DESTINATION, "wb", overwrite=True) as output:
        output.write(script)
        os.fchmod(output.fileno(), 0o755)
    except (OSError, http.client.HTTPException, ValueError):
      cloudlog.exception("Comma Utility download failed")
      self.state = DownloadState.FAILED
    else:
      self.state = DownloadState.SAVED


comma_utility = CommaUtilityDownload()
