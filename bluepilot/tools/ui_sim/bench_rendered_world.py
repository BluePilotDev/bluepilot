#!/usr/bin/env python3
"""Draw the rendered world headless through raylib_nb's CPU rasterizer, for timing it or saving a PNG. No device,
no window: a quick check on a computer before trying a change on the device.

Run from the repo root in its venv:
  python bluepilot/tools/ui_sim/bench_rendered_world.py time [--scenery] [--frames N]
  python bluepilot/tools/ui_sim/bench_rendered_world.py png --lane-change starting --progress 1.5 --out lc.png

Before and after a change, the same scene:
  git show HEAD:openpilot/selfdrive/ui/bp/onroad/rendered_world.py > /tmp/rw_head.py
  RW_FILE=/tmp/rw_head.py python bluepilot/tools/ui_sim/bench_rendered_world.py time

A computer is several times faster than the comma, so compare before against after here, and time the device with
sim.sh. The scene is synthetic: a gentle right curve, four lanes, no leads.
"""
import argparse
import importlib.util
import os
import sys
import time

os.environ.setdefault("SCALE", "1")
sys.path.insert(0, os.getcwd())

import numpy as np
import raylib_nb as rl

W, H = 2160, 1080
BUF = np.zeros((H, W, 4), dtype=np.uint8)


def _target():
  rl.cpu.target(BUF, W, H, W * 4)


def _rect(r, c):
  _target()
  rl.cpu.rect(r.x, r.y, r.x + r.width, r.y + r.height, c, c, c, c)


def _rect_grad(x, y, w, h, top, bottom):
  _target()
  rl.cpu.rect(x, y, x + w, y + h, top, top, bottom, bottom)


# draw into BUF instead of a window
rl.cpu.target_raylib = _target
rl.draw_rectangle_rec = _rect
rl.draw_rectangle_gradient_v = _rect_grad
rl.draw_line_ex = lambda *a, **k: None

from openpilot.cereal import log

if os.environ.get("RW_FILE"):  # another version of rendered_world.py, for a before and after
  _spec = importlib.util.spec_from_file_location("openpilot.selfdrive.ui.bp.onroad.rendered_world", os.environ["RW_FILE"])
  assert _spec is not None and _spec.loader is not None
  rw = importlib.util.module_from_spec(_spec)
  sys.modules[_spec.name] = rw
  _spec.loader.exec_module(rw)
else:
  from openpilot.selfdrive.ui.bp.onroad import rendered_world as rw
from openpilot.selfdrive.ui.bp.onroad.lane_change_bp import LaneChangeOverlay

LCS, LCD = log.LaneChangeState, log.LaneChangeDirection
PROBS = [0.7, 0.95, 0.95, 0.7]


def scene_model(shift: float = 0.0, curve: float = 0.0008, plan: bool = False):
  """A gentle right curve. shift: m the car has moved right of its lane's center (the lines move left). plan: the
  path moves over into the lane to the right over 45 m."""
  xs = np.linspace(0.0, 200.0, 33, dtype=np.float32)
  bend = curve * xs ** 2
  lines = [np.stack([xs, bend + y - shift], axis=-1) for y in (-5.4, -1.8, 1.8, 5.4)]
  edges = [np.stack([xs, bend + y - shift], axis=-1) for y in (-7.4, 7.4)]
  t = np.clip(xs / 45.0, 0.0, 1.0)
  over = (3.6 - shift) * t * t * (3 - 2 * t) if plan else 0.0
  path = np.stack([xs, bend * 0.98 + over, np.zeros_like(xs)], axis=-1).astype(np.float32)
  return rw.SceneModel(lane_lines=lines, lane_line_probs=np.array(PROBS, dtype=np.float32), road_edges=edges,
                       path=path, max_x=150.0, path_max_x=100.0)


def lines3(m) -> list[np.ndarray]:
  return [np.concatenate([ln, np.zeros((len(ln), 1), np.float32)], axis=1) for ln in m.lane_lines]


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("mode", choices=["time", "png"])
  ap.add_argument("--lane-change", choices=["none", "waiting", "starting"], default="none")
  ap.add_argument("--progress", type=float, default=0.0, help="m moved toward the new lane (starting)")
  ap.add_argument("--scenery", action="store_true")
  ap.add_argument("--blocked", action="store_true", help="a car in the blind spot")
  ap.add_argument("--frames", type=int, default=200)
  ap.add_argument("--out", default="rendered_world.png")
  a = ap.parse_args()

  world = rw.RenderedWorld()
  opts = rw.SceneOptions(scenery=a.scenery, ground=True, dashed_lines=True)
  rect = rl.Rectangle(0, 0, W, H)
  plan = a.lane_change == "starting"
  lc = None
  if a.lane_change != "none":
    lc = LaneChangeOverlay()
    state = LCS.preLaneChange if a.lane_change == "waiting" else LCS.laneChangeStarting
    steps = 20  # a second of frames, moving across by --progress over it
    for i in range(steps):
      m = scene_model(shift=a.progress * (i + 1) / steps, plan=plan)
      lc.update(state, LCD.right, a.blocked, a.blocked, lines3(m), PROBS, 0.05, path=m.path, v_ego=25.0)
  m = scene_model(shift=a.progress, plan=plan)

  times = []
  for _ in range(a.frames if a.mode == "time" else 30):
    world.advance(25.0, 1 / 20, True, 0.0)
    t0 = time.perf_counter()
    world.draw(rect, m, [], opts, None, 0.9, lane_change=lc if lc is not None and lc.visible else None)
    times.append(time.perf_counter() - t0)

  if a.mode == "time":
    t = np.array(times[10:]) * 1000
    print(f"draw: median {np.median(t):.2f} ms  p90 {np.percentile(t, 90):.2f} ms  max {t.max():.2f} ms")
  else:
    from PIL import Image
    Image.fromarray(BUF[:, :, :3].copy()).save(a.out)
    print("saved", a.out)


if __name__ == "__main__":
  main()
