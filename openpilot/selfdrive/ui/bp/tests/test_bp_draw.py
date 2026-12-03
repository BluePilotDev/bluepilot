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
  from openpilot.system.ui.lib.text_measure import measure_text_cached
  from openpilot.bluepilot.ui.lib.bp_draw import draw_text_pro, texture_from_rgba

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

  # a long run of text centered on (cx, cy): level at 0 degrees, upright at 90
  font = rl.get_font_default()
  cx, cy = gui_app.width / 2, gui_app.height / 2

  def ink(screen, x0: float, y0: float, x1: float, y1: float) -> int:
    """lit pixels in a box, in logical coordinates"""
    scale = screen.shape[1] / gui_app.width
    rows = screen[::-1][int(y0 * scale):int(y1 * scale), int(x0 * scale):int(x1 * scale), :3]
    return int((rows.max(axis=2) > 128).sum())

  size = measure_text_cached(font, "MMMMMMMM", 20)
  half = size.x / 2 + 4
  for rot in (0, 90):
    def text(rot=rot):
      draw_text_pro(font, "MMMMMMMM", rl.Vector2(cx, cy), rl.Vector2(size.x / 2, size.y / 2), rot, 20, 0, rl.WHITE)
    s = frame(text)
    out[f"text{rot}"] = {"level": ink(s, cx - half, cy - 10, cx + half, cy + 10), "upright": ink(s, cx - 10, cy - half, cx + 10, cy + half),
                         "center": ink(s, cx - 10, cy - 10, cx + 10, cy + 10), "all": ink(s, 0, 0, gui_app.width, gui_app.height)}

  # inside a scissor that leaves out where the glyphs are cached, with more distinct strings than the software
  # renderer has framebuffers (7); the scissor still clips what comes after
  def scissored():
    rl.begin_scissor_mode(int(cx - 100), int(cy - 30), 200, 60)
    for i in range(12):
      draw_text_pro(font, f"{i}V%", rl.Vector2(cx, cy), rl.Vector2(15, 10), 30, 20, 0, rl.WHITE)
    rl.draw_rectangle(0, 0, gui_app.width, gui_app.height, rl.Color(255, 0, 0, 40))
    rl.end_scissor_mode()
  s = frame(scissored)
  out["text_scissored"] = {"center": ink(s, cx - 20, cy - 20, cx + 20, cy + 20), "corner": px(s, 2, 2), "outside": px(s, cx, cy - 50)}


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

  def test_text_pro_rotates_about_its_origin(self):
    level, upright = self._r("text0"), self._r("text90")
    for t in (level, upright):
      self.assertGreater(t["center"], 0, t)  # the origin (the text's center) sits on (cx, cy)
    # unrotated, the ink runs along x; at 90 degrees the same ink runs along y
    self.assertGreater(level["level"], 0.8 * level["all"], level)
    self.assertLess(level["upright"], 0.4 * level["all"], level)
    self.assertGreater(upright["upright"], 0.8 * upright["all"], upright)
    self.assertLess(upright["level"], 0.4 * upright["all"], upright)

  def test_text_pro_draws_inside_a_scissor_and_keeps_it(self):
    t = self._r("text_scissored")
    self.assertGreater(t["center"], 0, t)
    self.assertEqual(t["corner"], [0, 0, 0])  # nothing leaked to where the glyphs are cached, nothing drawn unclipped
    self.assertEqual(t["outside"], [0, 0, 0])  # the red wash after the text stayed inside the scissor

if __name__ == "__main__":
  _child()
