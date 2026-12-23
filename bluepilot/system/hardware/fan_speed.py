"""The least speed the comma's fan runs at, set with the slider under the fan icon (the comma 3X's sidebar, the comma
four's home row).

hardwared's FanController picks the fan speed from the device temperature. MIN_SPEED (0 to 100 percent, 0 for
automatic) raises the speed it asks for and never lowers it: the controller still speeds the fan up as the comma
heats, and hardwared still runs it at 100% when the comma is too hot to drive. A slower fan than the controller asks
for could let the comma throttle or overheat on a drive, so the slider has no way to set one.
"""
from openpilot.common.params import UnknownKeyName

MIN_SPEED = "BPFanMinSpeed"
STEP = 5  # the slider's steps, in percent


def clamp(percent: float) -> int:
  """A percent the fan can run at, on the slider's steps."""
  return int(max(0, min(100, round(percent / STEP) * STEP)))


def read(params) -> int:
  """The least speed set, 0 when none is (or this build has no such key)."""
  try:
    value = params.get(MIN_SPEED)
  except UnknownKeyName:
    return 0
  try:
    return clamp(int(value or 0))
  except (TypeError, ValueError):
    return 0


def write(params, percent: float) -> int:
  """Set the least speed; 0 hands the fan back to the controller. Returns the percent written."""
  value = clamp(percent)
  params.put(MIN_SPEED, value)
  return value


def at_least(params, desired: int) -> int:
  """The speed hardwared asks the panda for: the controller's, or the least speed set if that is faster."""
  return max(int(desired), read(params))
