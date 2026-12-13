"""
Speed-dependent steering delay for Ford vehicles whose steering answers openpilot later at low speed than on the highway.

With BPSpeedDelay on:
- Vehicles with verified stock empirical curves use their stock speed-delay lookup table (linear between breakpoints,
  flat outside them):
  - FORD_EXPLORER_MK6: (12, 20, 28 km/h) -> (0.50, 0.40, 0.30 s)
  - FORD_F_150_MK14: (10, 20, 35, 60, 100 km/h) -> (0.46, 0.38, 0.31, 0.26, 0.22 s)
- All other Ford vehicles use a fleet-wide hybrid fallback: lagd's converged highway estimate (or a 0.26 s seed while
  unestimated instead of lagd's 0.40 s default) plus the stock Ford low-speed lag delta
  (10, 20, 35, 60 km/h) -> (+0.22, +0.14, +0.07, 0.00 s), clamped to [0.15, 0.65] s.
- Off (the default), or on a non-Ford vehicle, nothing changes.
"""
import math
from typing import Any

import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import CV

# Verified stock curves: carFingerprint -> (speeds in m/s converted from km/h, steering delays in s)
SPEED_DELAY: dict[str, tuple[tuple[float, ...], tuple[float, ...]]] = {
  "FORD_EXPLORER_MK6": ((12 * CV.KPH_TO_MS, 20 * CV.KPH_TO_MS, 28 * CV.KPH_TO_MS), (0.50, 0.40, 0.30)),
  "FORD_F_150_MK14": (
    (10 * CV.KPH_TO_MS, 20 * CV.KPH_TO_MS, 35 * CV.KPH_TO_MS, 60 * CV.KPH_TO_MS, 100 * CV.KPH_TO_MS),
    (0.46, 0.38, 0.31, 0.26, 0.22),
  ),
}

FORD_HYBRID_HIGHWAY_SEED = 0.26  # s, typical stock Ford highway steering delay before lagd converges
FORD_HYBRID_LOWSPEED_DELTA: tuple[tuple[float, ...], tuple[float, ...]] = (
  (10 * CV.KPH_TO_MS, 20 * CV.KPH_TO_MS, 35 * CV.KPH_TO_MS, 60 * CV.KPH_TO_MS),
  (0.22, 0.14, 0.07, 0.00),
)
MIN_SPEED_DELAY = 0.15
MAX_SPEED_DELAY = 0.65


def supports_speed_delay(fingerprint: str, brand: str = "") -> bool:
  """Return True for any vehicle with a verified stock curve or eligible for the Ford hybrid fallback."""
  return fingerprint in SPEED_DELAY or brand == "ford"


def speed_delay_table(fingerprint: str, enabled: bool) -> tuple[tuple[float, ...], tuple[float, ...]] | None:
  """Return the vehicle's verified stock curve while BPSpeedDelay is on; None if off or using fallback."""
  if not enabled:
    return None
  return SPEED_DELAY.get(fingerprint)


def lat_delay_for_speed(table: tuple[tuple[float, ...], tuple[float, ...]], v_ego: float) -> float:
  speeds, delays = table
  return float(np.interp(v_ego, speeds, delays))


def hybrid_ford_lat_delay(v_ego: float, lateral_delay_msg: Any = None) -> float:
  """Compute Ford hybrid fallback delay: highway anchor (lagd when estimated, else 0.26 s) + low-speed delta."""
  anchor = FORD_HYBRID_HIGHWAY_SEED
  if lateral_delay_msg is not None:
    status = getattr(lateral_delay_msg, "status", None)
    if status == log.LateralDelay.Status.estimated or status == "estimated":
      learned = float(getattr(lateral_delay_msg, "lateralDelay", 0.0))
      if math.isfinite(learned) and learned > 0.0:
        anchor = learned
  speeds, deltas = FORD_HYBRID_LOWSPEED_DELTA
  delta = float(np.interp(v_ego, speeds, deltas))
  return float(np.clip(anchor + delta, MIN_SPEED_DELAY, MAX_SPEED_DELAY))


def resolve_speed_delay(
  fingerprint: str,
  brand: str,
  enabled: bool,
  v_ego: float,
  lateral_delay_msg: Any = None,
) -> float | None:
  """Return active speed-dependent steering delay in seconds (before LAT_SMOOTH_SECONDS), or None."""
  if not enabled:
    return None
  table = SPEED_DELAY.get(fingerprint)
  if table is not None:
    return lat_delay_for_speed(table, v_ego)
  if brand == "ford":
    return hybrid_ford_lat_delay(v_ego, lateral_delay_msg)
  return None
