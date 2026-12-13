"""BluePilot helper for throttling stock modeld's per-frame lateral delay param reads."""
from collections.abc import Callable
from typing import Any

from openpilot.sunnypilot.livedelay.helpers import get_lat_delay

LAT_DELAY_REFRESH_FRAMES = 60  # 1/3 Hz at modeld's 20 Hz, matching modeld_v2


def update_modeld_lat_delay(
  model: Any,
  params: Any,
  lateral_delay: float,
  run_count: int,
  lat_smooth_seconds: float,
  get_lat_delay_fn: Callable[[Any, float], float] = get_lat_delay,
) -> float:
  """Refresh model.lat_delay from Params every 60 frames and return the active action delay."""
  if run_count % LAT_DELAY_REFRESH_FRAMES == 0:
    model.lat_delay = get_lat_delay_fn(params, lateral_delay)
  return float(model.lat_delay + lat_smooth_seconds)
