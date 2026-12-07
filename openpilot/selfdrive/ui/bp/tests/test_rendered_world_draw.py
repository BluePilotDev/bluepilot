"""The rendered world's own drawing primitives (rendered_world.py) and its vertical gradient (lib/gradients.py) drawn
offscreen, pixels read back.

raylib_nb's draw_triangle_strip skips clockwise triangles, and the scene's quads and ridgelines come out either way
round, so the scene draws its strips without culling; raylib_nb has no draw_ellipse, so the tree crowns are polygons.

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
  try:
    import raylib_nb as rl
  except (ImportError, OSError) as e:
    print(f"NOWINDOW {e}")
    sys.exit(NO_WINDOW)
  import numpy as np
  from openpilot.system.ui.lib.application import gui_app
  from openpilot.system.ui.lib.polygon import draw_polygon
  from openpilot.selfdrive.ui.bp.lib.gradients import vertical_gradient
  from openpilot.selfdrive.ui.bp.onroad.rendered_world import RenderedWorld, TriBatch, draw_ellipse, draw_strip

  rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
  rl.init_window(gui_app.width, gui_app.height, "bp rendered world")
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

  white = rl.Color(255, 255, 255, 255)
  out: dict = {}

  # a 160 px square as a strip (two triangles of opposite winding), in both orders; everything here fits the comma
  # four's 536 x 240 canvas, the smallest gui_app draws
  x0, y0, x1, y1 = 40.0, 20.0, 200.0, 180.0
  strip = [(x0, y0), (x1, y0), (x0, y1), (x1, y1)]
  for name, pts in (("strip", strip), ("strip_reversed", strip[::-1])):
    s = frame(lambda pts=pts: draw_strip(pts, white))
    out[name] = [px(s, 80, 60), px(s, 160, 140)]  # one point in each triangle

  # a quad given as a loop, both ways round: drawn at once, and through a batch (as the roadside pass draws)
  loop = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], np.float32)
  scene = RenderedWorld()

  def batched(q):
    batch = TriBatch()
    batch.quad(q, white)
    batch.draw()

  for name, q in (("quad", loop), ("quad_reversed", loop[::-1].copy())):
    s = frame(lambda q=q: scene._quad(q, white))
    out[name] = [px(s, 80, 60), px(s, 160, 140)]
    s = frame(lambda q=q: batched(q))
    out[name + "_batched"] = [px(s, 80, 60), px(s, 160, 140)]

  # an ellipse 60 px wide and 100 px tall, half radii 30 and 50
  cx, cy = 400.0, 120.0
  s = frame(lambda: draw_ellipse(cx, cy, 30.0, 50.0, white))
  out["ellipse"] = {"center": px(s, cx, cy), "inside_y": px(s, cx, cy + 40), "outside_x": px(s, cx + 40, cy)}

  # red at a quarter of the way down, blue three quarters down
  rect = rl.Rectangle(0, 0, gui_app.width, gui_app.height)
  w, h = gui_app.width, gui_app.height
  full = np.array([[0, 0], [w, 0], [w, h], [0, h]], dtype=np.float32)
  red, blue = rl.Color(255, 0, 0, 255), rl.Color(0, 0, 255, 255)
  s = frame(lambda: draw_polygon(rect, full, gradient=vertical_gradient(rect, 0.25, 0.75, [red, blue], [0.0, 1.0])))
  out["gradient"] = {"top": px(s, w / 2, h * 0.25 + 2), "middle": px(s, w / 2, h * 0.5), "bottom": px(s, w / 2, h * 0.75 - 2)}
  print("RESULTS " + json.dumps(out))


class TestRenderedWorldDraw(unittest.TestCase):
  results: dict | None = None
  output = ""

  @classmethod
  def setUpClass(cls):
    proc = subprocess.run([sys.executable, os.path.abspath(__file__)], capture_output=True, text=True,
                          timeout=300, env={**os.environ, "SCALE": "1"})
    cls.output = proc.stdout + proc.stderr
    if proc.returncode == NO_WINDOW:
      if os.environ.get("CI"):  # CI always has a window (RAYLIB_BACKEND=headless): no window there is a failure
        raise AssertionError(f"no window in CI: {cls.output.strip().splitlines()[-1]}")
      raise unittest.SkipTest(cls.output.strip().splitlines()[-1])
    line = next((ln for ln in proc.stdout.splitlines() if ln.startswith("RESULTS ")), None)
    cls.results = json.loads(line[len("RESULTS "):]) if line else None

  def _r(self, key: str):
    self.assertIsNotNone(self.results, f"child crashed:\n{self.output[-6000:]}")
    assert self.results is not None
    return self.results[key]

  def test_strips_draw_whichever_way_they_wind(self):
    for name in ("strip", "strip_reversed"):
      for color in self._r(name):
        self.assertEqual(color, [255, 255, 255], name)

  def test_quads_draw_whichever_way_they_loop(self):
    for name in ("quad", "quad_reversed", "quad_batched", "quad_reversed_batched"):
      for color in self._r(name):
        self.assertEqual(color, [255, 255, 255], name)

  def test_ellipse_is_taller_than_wide(self):
    e = self._r("ellipse")
    self.assertEqual(e["center"], [255, 255, 255])
    self.assertEqual(e["inside_y"], [255, 255, 255])  # 40 px down: inside the 50 px half height
    self.assertEqual(e["outside_x"], [0, 0, 0])  # 40 px across: outside the 30 px half width

  def test_vertical_gradient_runs_from_top_to_bottom_where_placed(self):
    g = self._r("gradient")
    self.assertGreater(g["top"][0], 240)
    self.assertLess(g["top"][2], 15)
    self.assertGreater(g["bottom"][2], 240)
    self.assertLess(g["bottom"][0], 15)
    self.assertTrue(100 < g["middle"][0] < 155 and 100 < g["middle"][2] < 155, g["middle"])


if __name__ == "__main__":
  _child()
