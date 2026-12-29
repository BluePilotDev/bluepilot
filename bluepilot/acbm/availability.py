"""BluePilot: when A-ICBM (ACBM) may manage the set speed, separately from stock ICBM.

Stock ICBM presses the cruise buttons through the panda. BP 8 keeps it off on the 16-byte (TRON) Fords, where those
presses have not been tried, and clears the Smart Cruise Control params at every start there. A-ICBM's hardware
transport presses them on the steering-column bus through its own USB CAN adapter, so it doesn't need stock ICBM. Its
panda transport can be tried on those cars too, but only by choosing it with Show Advanced Controls on.

What it does need is the Smart Cruise Control params: the planner publishes the curve targets A-ICBM reads whenever they
are on and the car is engaged. So with A-ICBM on they are kept. CP_SP.pcmCruiseSpeed stays as it is: clearing it would
also turn on stock ICBM, Speed Limit Assist and openpilot's own set speed, which A-ICBM doesn't use.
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
