"""The paired Companion can hold the parked comma out of power save until the next drive.

hardwared puts the comma in power save while the car is off and its screen is dark (HARDWARE.set_power_save: the big
CPU cluster offline, the rest on the ondemand governor, the amplifier off). That slows what the phone asks of a parked
comma: downloads, logs, the console. FULL_POWER, set from the phone's Actions page
(bluepilot/system/bluetooth/device_actions.py), keeps it out. It clears when the car starts and when manager starts, so
a parked car is not left drawing full power for good.
"""
from pathlib import Path

from openpilot.common.params import UnknownKeyName

FULL_POWER = "BPCompanionFullPower"
# Power save takes the big cluster offline: its first core says whether it is on.
BIG_CLUSTER_ONLINE = Path("/sys/devices/system/cpu/cpu4/online")


def supported(params) -> bool:
  """Whether this build declares the key (an older params_keys.h raises UnknownKeyName)."""
  try:
    params.get(FULL_POWER)
  except UnknownKeyName:
    return False
  return True


def held(params) -> bool:
  try:
    return bool(params.get_bool(FULL_POWER))
  except UnknownKeyName:
    return False


def active(online: Path = BIG_CLUSTER_ONLINE) -> bool | None:
  """Whether the comma is in power save now; None where there is no such core to read."""
  try:
    return online.read_text().strip() == "0"
  except OSError:
    return None
