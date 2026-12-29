"""BluePilot: when A-ICBM (ACBM) may manage the set speed, separately from stock ICBM.

Stock ICBM presses the cruise buttons through the panda. BP 8 keeps it off on the 16-byte (TRON) Fords, where those
presses have not been tried, and clears its param and the Smart Cruise Control params at every start. A-ICBM's hardware
transport presses them on the steering-column bus through its own USB CAN adapter, so it doesn't need stock ICBM. Its
panda transport can be tried on those cars too, but only by choosing it with Show Advanced Controls on. It does
need the planner's curve targets, which are published only when CP_SP.pcmCruiseSpeed is False.

That flag is also what lets stock ICBM press buttons, so whoever clears it here must keep stock ICBM's presses blocked
where stock ICBM is unavailable or switched off: card.py does that with stock_icbm_allowed().
"""
from __future__ import annotations

from typing import Any

ACBM_ENABLED_PARAM = "AcbmEnabled"
ICBM_PARAM = "IntelligentCruiseButtonManagement"


def acbm_available(CP: Any, has_longitudinal_control: bool) -> bool:
  """A Ford on its own ACC."""
  return CP is not None and CP.brand == "ford" and not has_longitudinal_control


def acbm_enabled(CP: Any, has_longitudinal_control: bool, params: Any) -> bool:
  return acbm_available(CP, has_longitudinal_control) and params.get_bool(ACBM_ENABLED_PARAM)


def stock_icbm_allowed(CP_SP: Any, params: Any) -> bool:
  """Stock ICBM may press buttons: the car supports it and the driver turned it on."""
  return bool(CP_SP.intelligentCruiseButtonManagementAvailable) and params.get_bool(ICBM_PARAM)


def initialize_acbm(CP: Any, CP_SP: Any, params: Any) -> None:
  """At car init, before unsupported params are cleaned up: have the planner publish curve targets for A-ICBM."""
  if acbm_enabled(CP, CP.openpilotLongitudinalControl, params):
    CP_SP.pcmCruiseSpeed = False
