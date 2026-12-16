"""
BluePilot: when bp_dc_charge runs, and the user's mode. Kept apart from the process so process_config and the settings
pages import nothing heavy.

CAN mode reads bus 0 while the device stays onroad. OBD mode also reads the charge module through the OBD-II port, which
needs the optional comma power and the device offroad (dc_charged.py). Which cars can use it: vehicle_support.py.
"""
from openpilot.selfdrive.ui.bp.lib.vehicle_support import dc_charge_supported

PROCESS = "bp_dc_charge"
SETTING = "BPDcChargeMode"       # the user's choice, off by default
MODE_OFF, MODE_CAN, MODE_OBD = 0, 1, 2   # off; bus 0 only; bus 0 and the OBD-II port (comma power)


def mode(params) -> int:
  """MODE_OFF, MODE_CAN or MODE_OBD; MODE_OFF for an unknown value."""
  try:
    m = int(params.get(SETTING, return_default=True) or 0)
  except (TypeError, ValueError):
    return MODE_OFF
  return m if m in (MODE_CAN, MODE_OBD) else MODE_OFF


def should_run(started: bool, params, CP) -> bool:
  """Onroad and offroad (an OBD session takes the device offroad, and the process must keep running), so `started` is
  not used."""
  return mode(params) != MODE_OFF and dc_charge_supported(CP)
