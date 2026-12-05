"""BluePilot's two gradient helpers (bluepilot/ui/lib/bp_shaders.py) drawn offscreen, pixels read back.

The drawing runs in a child process (this file run as a script): raylib has one window per process.
Skips when no window can be created, except in CI (on Linux with no display CI sets RAYLIB_BACKEND=headless).
"""
import json
import os
import subprocess
import sys
import unittest

NO_WINDOW = 77


def _child() -> None:
  os.environ["OFFSCREEN"] = "1"
  import time
  try:
    import raylib_nb as rl
  except (ImportError, OSError) as e:
    print(f"NOWINDOW {e}")
    sys.exit(NO_WINDOW)
  import numpy as np
  from openpilot.system.ui.lib.application import gui_app
  from openpilot.bluepilot.ui.lib.bp_shaders import draw_rainbow_polygon, draw_shader_circle_gradient

  rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
  rl.init_window(gui_app.width, gui_app.height, "bp gradients")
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

  w, h = gui_app.width, gui_app.height
  out: dict = {}

  cx, cy, r = w / 2, h / 2, 50
  s = frame(lambda: draw_shader_circle_gradient(cx, cy, r, rl.Color(255, 0, 0, 255), rl.Color(0, 0, 255, 255)))
  out["circle"] = {"top": px(s, cx, cy - r + 5), "center": px(s, cx, cy), "bottom": px(s, cx, cy + r - 5),
                   "outside": px(s, cx + r + 10, cy)}

  rect = rl.Rectangle(0, 0, w, h)
  quad = np.array([[0, 0], [w, 0], [w, h], [0, h]], dtype=np.float32)
  ys = (h * 0.2, h * 0.5, h * 0.8)
  s1 = frame(lambda: draw_rainbow_polygon(rect, quad, rainbow_v=2.0, alpha=1.0))
  time.sleep(0.4)
  s2 = frame(lambda: draw_rainbow_polygon(rect, quad, rainbow_v=2.0, alpha=1.0))
  out["rainbow"] = {"first": [px(s1, w / 2, y) for y in ys], "later": [px(s2, w / 2, y) for y in ys]}
  print("RESULTS " + json.dumps(out))


class TestBpGradients(unittest.TestCase):
  results: dict | None = None
  output = ""

  @classmethod
  def setUpClass(cls):
    proc = subprocess.run([sys.executable, os.path.abspath(__file__)], capture_output=True, text=True, timeout=300)
    cls.output = proc.stdout + proc.stderr
    if proc.returncode == NO_WINDOW:
      if os.environ.get("CI"):  # CI always has a window (RAYLIB_BACKEND=headless): no window there is a failure
        raise AssertionError(f"no window in CI: {cls.output.strip().splitlines()[-1]}")
      raise unittest.SkipTest(cls.output.strip().splitlines()[-1])
    line = next((ln for ln in proc.stdout.splitlines() if ln.startswith("RESULTS ")), None)
    cls.results = json.loads(line[len("RESULTS "):]) if line else None

  def _r(self, key: str) -> dict:
    self.assertIsNotNone(self.results, f"child crashed:\n{self.output[-6000:]}")
    assert self.results is not None
    return self.results[key]

  def test_circle_runs_top_color_to_bottom_color(self):
    c = self._r("circle")
    top, center, bottom = c["top"], c["center"], c["bottom"]
    self.assertGreater(top[0], 200)  # red at the top
    self.assertLess(top[2], 60)
    self.assertGreater(bottom[2], 200)  # blue at the bottom
    self.assertLess(bottom[0], 60)
    self.assertTrue(60 < center[0] < 200 and 60 < center[2] < 200, center)  # a blend in between
    self.assertEqual(c["outside"], [0, 0, 0])

  def test_rainbow_is_saturated_and_varies_along_the_path(self):
    first = self._r("rainbow")["first"]
    for color in first:  # HSV with S = V = 1: one channel full, one empty
      self.assertGreaterEqual(max(color), 250, color)
      self.assertLessEqual(min(color), 5, color)
    self.assertGreater(len({tuple(c) for c in first}), 1, first)

  def test_rainbow_moves_as_its_offset_advances(self):
    rb = self._r("rainbow")
    for a, b in zip(rb["first"], rb["later"], strict=True):
      self.assertGreater(sum(abs(x - y) for x, y in zip(a, b, strict=True)), 30, (a, b))


if __name__ == "__main__":
  _child()
