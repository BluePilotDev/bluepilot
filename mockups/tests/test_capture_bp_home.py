"""Smoke-test the desktop captures with the same renderer as the UI."""
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from PIL import Image


class TestHomeCapture(unittest.TestCase):
  def check_frames(self, stock: bool, count: int) -> None:
    """Run each mode separately because the layout classes are chosen at import."""
    with tempfile.TemporaryDirectory() as folder:
      env = dict(os.environ, BP_CAPTURE_DIR=folder, STOCK_REGRESSION=str(int(stock)))
      proc = subprocess.run([sys.executable, "-m", "mockups.capture_bp_home"], cwd=Path(__file__).resolve().parents[2],
                            env=env, capture_output=True, text=True, timeout=90)
      self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
      files = list(Path(folder).glob("bp_home_*.png"))
      self.assertEqual(len(files), count)
      frames = set()
      for path in files:
        with self.subTest(path=path.name), Image.open(path) as image:
          self.assertEqual(image.size, (536, 240))
          self.assertIsNotNone(image.getbbox(), "blank capture")
          self.assertFalse(image.tobytes() in frames, "duplicate capture")
          frames.add(image.tobytes())

  def test_bluepilot(self):
    self.check_frames(stock=False, count=13)

  def test_upstream(self):
    self.check_frames(stock=True, count=2)
