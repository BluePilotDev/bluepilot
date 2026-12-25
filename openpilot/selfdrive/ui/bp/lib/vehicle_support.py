"""Which car-dependent settings the car last fingerprinted can use; the settings menus explain when a control is unavailable.

With no car known yet, or with an empty opendbc_repo, everything counts as supported, so nothing is hidden.

- Hybrid/EV gauges: the car code sets a CarParams flag for each set of hybrid messages it saw at start-up
  (opendbc sunnypilot/car/ford/bluepilot/interfaces_ext.py) and fills carStateBP.hybridDrive / hybridBattery only
  with that flag.
- Regen coasting: a hybrid/EV (the cluster's hybrid data), the car's regen is what the setting uses. The deeper floor
  further needs a BEV with a pack limit, which the car code decides at start-up; the setting is harmless without it.
- The BlueCruise display on the cluster, and lane changes on it: CAN FD Fords, and not the 16-byte ones
  (FordFlags.TRON), where the car controller leaves the camera's cluster messages alone (car/ford/carcontroller.py).
- Matching the screen to the dash brightness: every Ford (BodyInfo_3_FD1, which Ford's CarState already reads).
- Ford Radar Leads: CAN FD Fords, 16-byte ones included; the car code also checks for the radar on bus 1 at car start
  (opendbc sunnypilot/car/ford/bluepilot/radar_canfd.py).
- Holding the blinker through a lane change, and one-tap lane changes with it: the 16-byte Fords (FordFlags.TRON), the
  only ones the camera's turn request was decoded on (bluepilot/selfdrive/controls/bp_desire_helper.py BPLaneChangeHold).
- The DC charge screen: the F-150 Lightning, the car its bus 0 signals and DIDs were found on
  (bluepilot/selfdrive/dc_charge).
- Turn Signal Views (the trailer side view on the turn signal): the car code's rule (opendbc sunnypilot/car/ford/bluepilot/
  trailer_light.py apply_trailer_light_safety_param): a CAN FD Ford that isn't a 16-byte one, among the ones whose logs show
  the frames the panda then checks (TRAILER_LIGHT_CARS), with an automatic.
"""

DC_CHARGE_CARS = ("FORD_F_150_LIGHTNING_MK1",)


def trailer_light_supported(CP) -> bool:
  """Turn Signal Views (the trailer side view on the turn signal): the car code's rule, so the setting is grayed where its
  bit would never be set. On a Ford that lacks one of the frames the panda checks with the bit, openpilot couldn't engage."""
  if CP is None:
    return True
  try:
    from opendbc.sunnypilot.car.ford.bluepilot.trailer_light import TRAILER_LIGHT_CARS
  except ImportError:  # an empty opendbc_repo, or a pin before the list
    return cluster_display_supported(CP)
  return (cluster_display_supported(CP) and str(CP.carFingerprint) in TRAILER_LIGHT_CARS
          and str(CP.transmissionType) == "automatic")


def _hybrid_flags() -> tuple[int, int] | None:
  """(power flow flag, battery flag), or None when the car code isn't there (an empty submodule on a device)."""
  try:
    from opendbc.sunnypilot.car.ford.bluepilot.carstate_ext import FORD_FLAG_BP_HEV_BATTERY_DATA, FORD_FLAG_BP_HEV_CLUSTER_DATA
  except ImportError:
    return None
  return FORD_FLAG_BP_HEV_CLUSTER_DATA, FORD_FLAG_BP_HEV_BATTERY_DATA


def _hybrid_supported(CP, index: int) -> bool:
  if CP is None:
    return True
  flags = _hybrid_flags()
  if flags is None:
    return True
  return str(CP.brand) == "ford" and bool(CP.flags & flags[index])


def power_flow_supported(CP) -> bool:
  """The car sends Cluster_HEV_Data2: the power flow gauge has data."""
  return _hybrid_supported(CP, 0)


def regen_supported(CP) -> bool:
  """A hybrid or EV: regen coasting has regen to use (an ICE Ford's negative propulsion request is engine braking)."""
  return _hybrid_supported(CP, 0)


def battery_supported(CP) -> bool:
  """The car sends Battery_Traction_1/3/4_FD1: the battery gauge has data."""
  return _hybrid_supported(CP, 1)


def cluster_display_supported(CP) -> bool:
  """BluePilot sends the cluster's BlueCruise display: a CAN FD Ford that isn't a 16-byte one."""
  if CP is None:
    return True
  try:
    from opendbc.car.ford.values import FordFlags
  except ImportError:
    return True
  tron_flag = getattr(FordFlags, "TRON", 0)  # absent on pins without the TRON platform
  return str(CP.brand) == "ford" and bool(CP.flags & FordFlags.CANFD) and not bool(CP.flags & tron_flag)


def blinker_hold_supported(CP) -> bool:
  """The car holds the blinker for openpilot's lane change: a 16-byte (TRON) Ford."""
  if CP is None:
    return True
  try:
    from opendbc.car.ford.values import FordFlags
  except ImportError:
    return True
  return str(CP.brand) == "ford" and bool(CP.flags & getattr(FordFlags, "TRON", 0))


def cabin_brightness_supported(CP) -> bool:
  """The screen can follow the dash brightness: a Ford (carStateBP.illumination)."""
  return CP is None or str(CP.brand) == "ford"


def dc_charge_supported(CP) -> bool:
  """The DC charge screen: the F-150 Lightning."""
  if CP is None or not CP.carFingerprint:
    return True
  return str(CP.carFingerprint) in DC_CHARGE_CARS


def canfd_radar_supported(CP) -> bool:
  """Ford Radar Leads can read the front radar: a CAN FD Ford."""
  if CP is None:
    return True
  try:
    from opendbc.car.ford.values import FordFlags
  except ImportError:
    return True
  return str(CP.brand) == "ford" and bool(CP.flags & FordFlags.CANFD)
