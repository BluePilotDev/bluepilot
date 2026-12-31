"""BluePilot: when A-ICBM may manage the set speed, separately from stock ICBM.

Stock ICBM presses the cruise buttons through the panda. BP 8 keeps it off on the 16-byte (TRON) Fords, where those
presses have not been tried, and clears the Smart Cruise Control params at every start there. A-ICBM's hardware
transport presses them on the steering-column bus through its own USB CAN adapter, so it doesn't need stock ICBM. Its
panda transport can be tried on those cars too, but may do nothing there.

The two are never on together, so they can't fight over the set speed. The settings gray each one out while the other is
on. If both are on anyway (a restored backup), A-ICBM wins and ICBM is turned off.

What A-ICBM does need is the Smart Cruise Control params: the planner publishes the curve targets A-ICBM reads whenever they
are on and the car is engaged. So with A-ICBM on they are kept. CP_SP.pcmCruiseSpeed stays as it is: clearing it would
also turn on stock ICBM, Speed Limit Assist and openpilot's own set speed, which A-ICBM doesn't use.
"""
from __future__ import annotations

from typing import Any

PROCESS = "bp_aicbm"
AICBM_ENABLED_PARAM = "AicbmEnabled"
ICBM_PARAM = "IntelligentCruiseButtonManagement"
VISION_PARAM = "SmartCruiseControlVision"
WAS_ON_PARAM = "AicbmWasOn"


def aicbm_available(CP: Any, has_longitudinal_control: bool) -> bool:
  """A Ford on its own ACC."""
  return CP is not None and CP.brand == "ford" and not has_longitudinal_control


def aicbm_enabled(CP: Any, has_longitudinal_control: bool, params: Any) -> bool:
  return aicbm_available(CP, has_longitudinal_control) and params.get_bool(AICBM_ENABLED_PARAM)


def should_run(started: bool, params: Any, CP: Any) -> bool:
  """For manager: while the car is on."""
  return started and aicbm_enabled(CP, CP.openpilotLongitudinalControl, params)


def settle_aicbm(CP: Any, has_longitudinal_control: bool, params: Any) -> bool:
  """True while A-ICBM is on. Settles the settings around it, at car start and in the UI:
  - Both can't be on: with A-ICBM on, stock ICBM is switched off.
  - Switching A-ICBM on switches on Vision (Smart Cruise Control) too, or it would not slow for curves: Vision is off by
    default, and cleared on many of these cars while A-ICBM is off. Switched off after that, Vision stays off."""
  enabled = aicbm_enabled(CP, has_longitudinal_control, params)
  if enabled and params.get_bool(ICBM_PARAM):
    params.remove(ICBM_PARAM)
  if enabled and not params.get_bool(WAS_ON_PARAM):
    params.put_bool(VISION_PARAM, True, block=True)
    params.put_bool(WAS_ON_PARAM, True, block=True)
  elif not params.get_bool(AICBM_ENABLED_PARAM) and params.get_bool(WAS_ON_PARAM):
    params.remove(WAS_ON_PARAM)
  return enabled


def stock_icbm_allowed(CP_SP: Any, params: Any) -> bool:
  """Stock ICBM may press buttons: the car supports it and the driver turned it on."""
  return bool(CP_SP.intelligentCruiseButtonManagementAvailable) and params.get_bool(ICBM_PARAM)
