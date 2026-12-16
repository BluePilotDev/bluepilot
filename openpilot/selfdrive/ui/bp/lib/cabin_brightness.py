"""
BluePilot: at night a Ford's screen follows the dash brightness (BPCabinBrightness, on by default).

The body module's BodyInfo_3_FD1 carries the level the cluster and the switch backlights use (opendbc
sunnypilot/car/ford/bluepilot/carstate_ext.py fills carStateBP.illumination). With the lamps on it reads Night_1..12,
the dimmer wheel's setting; by day Day_1..6. At night the comma's auto level is replaced by one taken from Night_1..12,
from the auto floor up to NIGHT_MAX. By day, or with no data, the comma keeps its own camera-based auto level.

ui_state.py's _update_brightness calls this on the auto level before its filter, so changes fade in as auto ones do
and sunnypilot's onroad brightness setting (fixed levels, screen off, the alert floor) still applies after it.
"""
import time

import numpy as np

PARAM_KEY = "BPCabinBrightness"
PARAM_REFRESH_S = 2.0

DAY_NIGHT_NIGHT = 2  # Day_Night_Status
NIGHT_LEVELS = (1, 12)  # Dimming_Lvl Night_1..Night_12
NIGHT_MAX = 70.0  # screen brightness (%) at Night_12, the dimmer wheel at its brightest


def night_brightness(dimming_level: int, floor: float) -> float | None:
  """The screen brightness for a Night_1..12 dimming level, None for any other level (off, day, unknown)."""
  lo, hi = NIGHT_LEVELS
  if not lo <= dimming_level <= hi:
    return None
  return float(np.interp(dimming_level, NIGHT_LEVELS, [floor, max(floor, NIGHT_MAX)]))


class CabinBrightness:
  def __init__(self, params=None):
    self._params = params  # Params(), made on first use
    self._enabled = True
    self._param_checked = -PARAM_REFRESH_S

  def _refresh_param(self, now: float) -> None:
    if now - self._param_checked < PARAM_REFRESH_S:
      return
    self._param_checked = now
    if self._params is None:
      from openpilot.common.params import Params
      self._params = Params()
    try:
      self._enabled = bool(self._params.get_bool(PARAM_KEY))
    except Exception:
      self._enabled = False

  def apply(self, ui_state, auto_brightness: float, floor: float, now: float | None = None) -> float:
    """The auto brightness, replaced by the dash's night level on a Ford with the setting on."""
    self._refresh_param(time.monotonic() if now is None else now)
    if not self._enabled or ui_state.CP is None or str(ui_state.CP.brand) != "ford":
      return auto_brightness
    sm = ui_state.sm
    if "carStateBP" not in sm.data or not sm.alive["carStateBP"]:
      return auto_brightness
    lit = sm["carStateBP"].illumination
    if not lit.dataAvailable or lit.dayNight != DAY_NIGHT_NIGHT:
      return auto_brightness
    level = night_brightness(lit.dimmingLevel, floor)
    return auto_brightness if level is None else level


cabin_brightness = CabinBrightness()
