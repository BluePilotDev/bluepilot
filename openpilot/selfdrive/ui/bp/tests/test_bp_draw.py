"""BluePilot's stand-ins for raylib calls raylib_nb lacks (bluepilot/ui/lib/bp_draw.py), drawn offscreen, pixels read back.

The drawing runs in a child process (this file run as a script): raylib has one window per process.
Skips when no window can be created (on Linux with no display CI sets RAYLIB_BACKEND=headless).
"""
import json
import os
import subprocess
import sys
import unittest

NO_WINDOW = 77


def _child() -> None:
  os.environ["OFFSCREEN"] = "1"
  try:
    import raylib_nb as rl
  except (ImportError, OSError) as e:
    print(f"NOWINDOW {e}")
    sys.exit(NO_WINDOW)
  import numpy as np
  from openpilot.system.ui.lib.application import gui_app
  from openpilot.bluepilot.ui.lib.bp_draw import texture_from_rgba

  rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
  rl.init_window(gui_app.width, gui_app.height, "bp draw")
  if not rl.is_window_ready():
    print("NOWINDOW raylib has no window after init")
    sys.exit(NO_WINDOW)

  def frame(draw) -> np.ndarray:
    rl.begin_drawing()
    rl.clear_background(rl.BLACK)
    draw()
    screen = rl.cpu.screen().copy()  # rows bottom up
    rl.end_drawing()
    return screen

  def px(screen, x: float, y: float) -> list[int]:
    scale = screen.shape[1] / gui_app.width
    return [int(c) for c in screen[screen.shape[0] - 1 - int(y * scale), int(x * scale)][:3]]

  out: dict = {}

  # a 2x2 image, top row red | green, bottom row blue | white, drawn 40x40 with point filtering
  rgba = np.array([[[255, 0, 0, 255], [0, 255, 0, 255]], [[0, 0, 255, 255], [255, 255, 255, 255]]], np.uint8)
  tex = texture_from_rgba(rgba, bilinear=False)
  s = frame(lambda: rl.draw_texture_pro(tex, rl.Rectangle(0, 0, 2, 2), rl.Rectangle(100, 50, 40, 40), rl.Vector2(0, 0), 0, rl.WHITE))
  out["texture"] = {"size": [tex.width, tex.height], "tl": px(s, 110, 60), "tr": px(s, 130, 60), "bl": px(s, 110, 80), "br": px(s, 130, 80)}


  print("RESULTS " + json.dumps(out))


class TestBpDraw(unittest.TestCase):
  results: dict | None = None
  output = ""

  @classmethod
  def setUpClass(cls):
    proc = subprocess.run([sys.executable, os.path.abspath(__file__)], capture_output=True, text=True, timeout=300)
    cls.output = proc.stdout + proc.stderr
    if proc.returncode == NO_WINDOW:
      raise unittest.SkipTest(cls.output.strip().splitlines()[-1])
    line = next((ln for ln in proc.stdout.splitlines() if ln.startswith("RESULTS ")), None)
    cls.results = json.loads(line[len("RESULTS "):]) if line else None

  def _r(self, key: str) -> dict:
    self.assertIsNotNone(self.results, f"child crashed:\n{self.output[-6000:]}")
    assert self.results is not None
    return self.results[key]

  def test_texture_from_rgba_keeps_rows_top_down(self):
    t = self._r("texture")
    self.assertEqual(t["size"], [2, 2])
    self.assertEqual(t["tl"], [255, 0, 0])
    self.assertEqual(t["tr"], [0, 255, 0])
    self.assertEqual(t["bl"], [0, 0, 255])
    self.assertEqual(t["br"], [255, 255, 255])

if __name__ == "__main__":
  _child()
