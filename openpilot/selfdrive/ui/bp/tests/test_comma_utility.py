import io
import stat
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from openpilot.selfdrive.ui.bp.lib import comma_utility as utility

SCRIPT = b"#!/bin/bash\necho Comma Utility\n"


class Response(io.BytesIO):
  def __init__(self, body: bytes, length: int):
    super().__init__(body)
    self.headers = {"Content-Length": str(length)}


class TestCommaUtilityDownload(unittest.TestCase):
  def test_saves_executable_at_destination(self):
    with tempfile.TemporaryDirectory() as tmpdir:
      dest = Path(tmpdir) / "CommaUtility.sh"
      dest.write_text("old version")
      download = utility.CommaUtilityDownload()
      with patch.object(utility, "DESTINATION", str(dest)), \
           patch.object(utility.urllib.request, "urlopen", return_value=Response(SCRIPT, len(SCRIPT))) as fetch:
        download._download()
      fetch.assert_called_once_with(utility.URL, timeout=15)
      self.assertEqual(download.state, utility.DownloadState.SAVED)
      self.assertEqual(dest.read_bytes(), SCRIPT)
      self.assertEqual(stat.S_IMODE(dest.stat().st_mode), 0o755)

  def test_failed_download_keeps_previous_copy(self):
    for body, length in ((SCRIPT[:-5], len(SCRIPT)), (b"<html>", 6)):
      with self.subTest(body=body), tempfile.TemporaryDirectory() as tmpdir:
        dest = Path(tmpdir) / "CommaUtility.sh"
        dest.write_text("old version")
        download = utility.CommaUtilityDownload()
        with patch.object(utility, "DESTINATION", str(dest)), \
             patch.object(utility.urllib.request, "urlopen", return_value=Response(body, length)), \
             patch.object(utility.cloudlog, "exception"):
          download._download()
        self.assertEqual(download.state, utility.DownloadState.FAILED)
        self.assertEqual(dest.read_text(), "old version")
        self.assertEqual(list(Path(tmpdir).iterdir()), [dest])

  def test_start_only_offroad_and_once_per_download(self):
    download = utility.CommaUtilityDownload()
    with patch.object(utility.threading, "Thread") as thread, patch.object(utility.ui_state, "is_offroad") as offroad:
      offroad.return_value = False
      download.start()
      thread.assert_not_called()
      offroad.return_value = True
      download.start()
      download.start()
      thread.assert_called_once_with(target=download._download, daemon=True)
      thread.return_value.start.assert_called_once_with()
      self.assertEqual(download.state, utility.DownloadState.DOWNLOADING)
