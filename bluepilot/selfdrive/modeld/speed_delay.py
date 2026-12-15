"""Optional Ford steering delay in seconds, interpolated by speed in km/h."""
import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import CV

SPEED_DELAY = {
  "FORD_EXPLORER_MK6": ((12., 20., 28.), (0.50, 0.40, 0.30)),
  "FORD_F_150_MK14": ((10., 20., 35., 60., 100.), (0.46, 0.38, 0.31, 0.26, 0.22)),
}
LOW_SPEED_OFFSET = ((10., 20., 35., 60.), (0.22, 0.14, 0.07, 0.))


def resolve_speed_delay(fingerprint: str, brand: str, enabled: bool, v_ego: float, lateral_delay_msg=None) -> float | None:
  if not enabled or brand != "ford":
    return None

  speed = v_ego * CV.MS_TO_KPH
  if fingerprint in SPEED_DELAY:
    return float(np.interp(speed, *SPEED_DELAY[fingerprint]))

  # For other Fords, add the low-speed delay to the learned value once available.
  highway = 0.26
  if lateral_delay_msg is not None and lateral_delay_msg.status == log.LateralDelay.Status.estimated:
    learned = lateral_delay_msg.lateralDelay
    if math.isfinite(learned) and learned > 0.:
      highway = learned
  return float(np.clip(highway + np.interp(speed, *LOW_SPEED_OFFSET), 0.15, 0.65))
