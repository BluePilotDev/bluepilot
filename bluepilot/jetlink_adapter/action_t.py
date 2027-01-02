"""Neural action_t input builder for local and JetLink model runners."""
from __future__ import annotations

import numpy as np

# Training-range upper bound for neural lateral action_t (seconds), matching commaai/openpilot#39401.
MODEL_LAT_ACTION_T_MAX = 0.4


def build_model_action_t(lat_action_t: float, long_action_t: float) -> np.ndarray:
  """Build inputs['action_t'] before dispatching to local or JetLink runners.

  Caps the lateral neural horizon (index 0) at 0.400 s so JetLink (which copies inputs['action_t']
  verbatim in model_state.py) matches local runners' training-range clamp, while preserving raw
  longitudinal timing (index 1) and leaving downstream plan interpolation / controls timing untouched.
  """
  return np.array([min(float(lat_action_t), MODEL_LAT_ACTION_T_MAX), float(long_action_t)], dtype=np.float32)
