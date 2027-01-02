"""Unit tests for neural lateral action_t clamping before model runner dispatch."""
from __future__ import annotations

import unittest
from pathlib import Path

import numpy as np

from openpilot.bluepilot.jetlink_adapter.action_t import MODEL_LAT_ACTION_T_MAX, build_model_action_t

REPO_ROOT = Path(__file__).resolve().parents[3]
MODELDS = ("openpilot/selfdrive/modeld/modeld.py", "openpilot/sunnypilot/modeld_v2/modeld.py")


class TestModelActionTClamp(unittest.TestCase):
  def test_lateral_clamp_and_longitudinal_preservation(self):
    self.assertAlmostEqual(MODEL_LAT_ACTION_T_MAX, 0.4)
    for lat_in, expected_lat in ((0.200, 0.200), (0.399, 0.399), (0.400, 0.400), (0.435, 0.400), (0.495, 0.400)):
      with self.subTest(lat_in=lat_in):
        out = build_model_action_t(lat_in, 0.460)
        self.assertEqual(out.dtype, np.float32)
        self.assertEqual(out.shape, (2,))
        self.assertAlmostEqual(float(out[0]), expected_lat, places=5)
        self.assertAlmostEqual(float(out[1]), 0.460, places=5)

  def test_both_modelds_dispatch_clamped_action_t_and_preserve_raw_downstream(self):
    for rel_path in MODELDS:
      with self.subTest(modeld=rel_path):
        source = (REPO_ROOT / rel_path).read_text()
        self.assertIn("from openpilot.bluepilot.jetlink_adapter.action_t import build_model_action_t", source)
        built = source.find("inputs['action_t'] = build_model_action_t(lat_action_t, long_action_t)")
        run_call = source.find("model_output = model.run(bufs, transforms, inputs")
        self.assertNotEqual(built, -1)
        self.assertNotEqual(run_call, -1)
        self.assertLess(built, run_call)
        # Raw lat_action_t and long_action_t still flow unchanged to downstream plan interpolation
        self.assertIn("get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego", source)

  def test_runner_boundary_parity_and_handover(self):
    delivered: list[np.ndarray] = []

    class _JetLinkRunner:
      numpy_inputs: dict[str, np.ndarray] = {}

      def run(self, inputs: dict[str, np.ndarray]):
        delivered.append(inputs["action_t"].copy())

    class _SmallModelWithoutActionT:
      numpy_inputs = {"traffic_convention": np.zeros(2, dtype=np.float32)}

      def run(self, inputs: dict[str, np.ndarray]):
        return {k: inputs[k] for k in self.numpy_inputs if k in inputs}

    jl, small = _JetLinkRunner(), _SmallModelWithoutActionT()
    for lat_t, runner in ((0.435, jl), (0.435, small), (0.495, jl)):
      runner.run({
        "traffic_convention": np.zeros(2, dtype=np.float32),
        "action_t": build_model_action_t(lat_t, 0.325),
      })

    self.assertEqual(len(delivered), 2)
    for vec in delivered:
      self.assertEqual(vec.dtype, np.float32)
      self.assertAlmostEqual(float(vec[0]), 0.400, places=5)
      self.assertAlmostEqual(float(vec[1]), 0.325, places=5)


if __name__ == "__main__":
  unittest.main()
