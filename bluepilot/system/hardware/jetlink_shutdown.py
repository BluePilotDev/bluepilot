"""
hardwared's JetLink hooks: a host on the USB-C port (a Jetson that is always on) powers off with the comma, and the
offroad alert for a link the user turned on that cannot run. JetLink's docs/porting.md, "hardwared".
"""
import time

from openpilot.bluepilot import jetlink_adapter

# JetLink's SHUTDOWN_TIMEOUT (25 s) plus 5 s, written out so it holds without JetLink: the longest a wanted power-off
# waits for the host to go down first. BluePilot's own guarantee on top of shutdown_step(), which says yes on any
# failure itself
JETLINK_SHUTDOWN_CAP_S = 30.

# Matches openpilot/system/hardware/power_monitoring.py (VBATT_PAUSE_CHARGING, VOLTAGE_SHUTDOWN_MIN_OFFROAD_TIME_S)
# so this module stays importable without compiled native params/hardware extensions.
LOW_VOLTAGE_SHUTDOWN_MV = 11.8 * 1e3
LOW_VOLTAGE_MIN_OFFROAD_S = 60.

OFFROAD_ALERT = 'Offroad_JetlinkUnavailable'


def is_low_voltage_shutdown(car_voltage_mV: float, offroad_timestamp: float | None, now: float | None = None) -> bool:
  """True only when filtered car battery voltage is below the low-voltage threshold after the offroad dwell."""
  if offroad_timestamp is None:
    return False
  current = time.monotonic() if now is None else now
  return bool(car_voltage_mV < LOW_VOLTAGE_SHUTDOWN_MV and (current - offroad_timestamp) > LOW_VOLTAGE_MIN_OFFROAD_S)


class JetlinkShutdown:
  """Asked once per hardwared loop. Only the DoShutdown path calls step(), never a reboot: a host powered off at a
  comma reboot does not come back."""

  def __init__(self, clock=time.monotonic):
    self.clock = clock
    # when power_monitor first wanted the power-off; None until then
    self.since: float | None = None

  @property
  def waiting(self) -> bool:
    """A power-off is wanted and waits for the host: no drive starts meanwhile (startup_conditions)."""
    return self.since is not None

  def step(self, should_shutdown: bool, reason: str = '', power_off_host: bool = True) -> bool:
    """May the device power off now? should_shutdown is power_monitor's; when power_off_host is True (e.g. genuine
    low-voltage shutdown), JetLink holds power-off until the host has taken the request, at most
    JETLINK_SHUTDOWN_CAP_S. When power_off_host is False (routine 30 Wh budget or MaxTimeOffroad timeout on a healthy
    12 V battery), the comma shuts down immediately without waking an always-on host into S5 soft-off, so it stays in
    SC7 deep sleep and wakes over USB on the next drive."""
    if should_shutdown and not power_off_host and self.since is None:
      return True
    now = self.clock()
    if should_shutdown and self.since is None:
      self.since = now
    capped = self.since is not None and now - self.since > JETLINK_SHUTDOWN_CAP_S
    return bool(jetlink_adapter.shutdown_step(should_shutdown, reason) or capped)

  @staticmethod
  def update_alert(set_offroad_alert_if_changed) -> None:
    """Why the link the user turned on cannot run, as the offroad alert; None, and no alert, with it off."""
    reason = jetlink_adapter.reason()
    set_offroad_alert_if_changed(OFFROAD_ALERT, reason is not None, extra_text=reason)
