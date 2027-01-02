"""Blendful moves its lane-center target by the nudge offset."""
import unittest
import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.modeld_v2.blendful import Blendful
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants

X = np.array(ModelConstants.X_IDXS)


def frame(y_car, width=3.6):
  """Model output seen from a car at lateral y_car (model frame, + right) in a straight lane centered on 0;
  the model plans back to lane center over ~40 m."""
  lines = np.zeros((1, 4, 33, 2))
  stds = np.full((1, 4, 33, 2), 0.1)
  for i, off in enumerate((-1.5 * width, -width / 2, width / 2, 1.5 * width)):
    lines[0, i, :, 0] = off - y_car
  probs = np.zeros((1, 8))
  probs[0, 3] = probs[0, 5] = 0.95
  path = np.zeros((1, 33, 3))
  path[0, :, 0] = X
  path[0, :, 1] = -y_car * np.clip(X / 40.0, 0, 1)
  return {'lane_lines': lines, 'lane_lines_stds': stds, 'lane_lines_prob': probs, 'plan': path}


def sim(nudges, v=29.0):
  """nudges: per-frame nudge (left-positive m). Returns lateral position history (left-positive m)."""
  bf = Blendful()
  y = psi = 0.0
  ys = []
  for n in nudges:
    md = frame(y)
    look = 1.5 * v
    k_model = 2 * (np.interp(look, X, md['plan'][0, :, 1]) - psi * look) / look ** 2
    k = k_model + bf.update(md, v, True, k_model, nudge=n)
    psi += k * v * DT_MDL
    y += psi * v * DT_MDL
    ys.append(-y)
  return np.array(ys)


class TestBlendfulNudge(unittest.TestCase):
  def test_nudge_moves_the_car_and_returns(self):
    n = 0.3
    on, off = int(8 / DT_MDL), int(8 / DT_MDL)
    ys = sim([n] * on + [0.0] * off)
    steady = ys[on - 20:on].mean()
    assert 0.2 < steady < 0.35, steady
    assert ys[:on].max() < n + 0.08
    assert abs(ys[-1]) < 0.06

  def test_negative_nudge_moves_right(self):
    ys = sim([-0.3] * int(8 / DT_MDL))
    assert ys[-20:].mean() < -0.2

  def test_zero_nudge_is_unchanged(self):
    assert np.abs(sim([0.0] * 100)).max() < 1e-9


if __name__ == "__main__":
  unittest.main()
