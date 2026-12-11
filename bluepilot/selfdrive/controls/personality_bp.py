"""BluePilot's five following-distance personalities (#572).

comma has three, with Aggressive (1.25 s) as the closest. That is nearly double a Ford's closest stock ACC gap, so
BluePilot adds YOLO (1.0 s) and Texas (0.75 s). The following times and jerk factors live where comma's do, in
long_mpc.py's get_T_FOLLOW and get_jerk_factor.

Cap'n Proto only appends enum values (yolo is 3, texas 4), so an enum value no longer sorts by gap. Everything that
needs the gap order (the distance button, the gap bars, the settings lists) takes it from here.
"""
from openpilot.cereal import log

_VALUE = log.LongitudinalPersonality.schema.enumerants  # name -> enum value

# widest gap first (since comma's late-2026 sync Relaxed follows at Standard's 1.45 s and differs only in a gentler
# accel boost; it stays the widest step here, so the button and the bars keep comma's order)
GAP_ORDER = tuple(_VALUE[name] for name in ('relaxed', 'standard', 'aggressive', 'yolo', 'texas'))

# settings lists, closest first like comma's Aggressive / Standard / Relaxed
SETTINGS_ORDER = tuple(reversed(GAP_ORDER))
SETTINGS_NAMES = tuple(name for value in SETTINGS_ORDER for name, v in _VALUE.items() if v == value)


def next_closer(personality: int) -> int:
  """The steering wheel's distance button: one step closer, from Texas back to Relaxed.

  comma's three keep their order (Relaxed, Standard, Aggressive); YOLO and Texas follow Aggressive.
  """
  if personality not in GAP_ORDER:
    return GAP_ORDER[0]
  return GAP_ORDER[(GAP_ORDER.index(personality) + 1) % len(GAP_ORDER)]


def lead_distance_bars(personality: int, five_bars: bool) -> int:
  """Gap bars for a personality: fewer bars for a closer gap.

  A Ford's cluster shows five (AccTGap_D_Dsply's Time_Gap_1..5): Texas 1, YOLO 2, Aggressive 3, Standard 4, Relaxed 5.
  Three-bar displays (other brands' clusters, the comma four's onroad arcs) keep comma's Aggressive 1, Standard 2,
  Relaxed 3, and YOLO and Texas show Aggressive's single bar.
  """
  if personality not in GAP_ORDER:
    personality = _VALUE['standard']
  index = GAP_ORDER.index(personality)
  return len(GAP_ORDER) - index if five_bars else max(1, 3 - index)
