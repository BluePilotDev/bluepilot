"""
BluePilot: when bp_dc_charge runs, which cars can use it, and the session deadline that holds the device offroad.
Kept apart from the process so process_config, hardwared and the settings pages import nothing heavy.

A DC charge session (dc_charged.py) reads the charge module through the OBD-II port. That needs the device offroad
(onroad, the Ford safety mode blocks diagnostic frames and bus 1 is the radar bus) and the panda awake in ELM327 mode
with OBD multiplexing. The session writes a deadline on the boot clock to BPDcChargeSession and renews it at every poll;
hardwared keeps the device offroad and pandad keeps the OBD-II port on until it passes. A process that dies leaves a
deadline that runs out, so the device goes onroad again within SESSION_HOLD_S.
"""
import time

from openpilot.common.params import UnknownKeyName

PROCESS = "bp_dc_charge"
SETTING = "BPDcChargeScreen"     # the user's toggle, off by default
SESSION = "BPDcChargeSession"    # the boot-clock deadline (s) of a running session
SESSION_HOLD_S = 30.0            # each renewal holds the device offroad this long
CARS = ("FORD_F_150_LIGHTNING_MK1",)   # the DIDs and the CAN signals that start a session were found on this car


def boot_time() -> float:
  """The boot clock (CLOCK_BOOTTIME), the clock of nanos_since_boot() in pandad. macOS has none: the monotonic clock there."""
  return time.clock_gettime(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))


def dc_charge_supported(CP) -> bool:
  """The car last fingerprinted can use the DC charge screen. With no car known yet nothing is hidden."""
  if CP is None or not CP.carFingerprint:
    return True
  return str(CP.carFingerprint) in CARS


def should_run(started: bool, params, CP) -> bool:
  """Onroad and offroad: a session takes the device offroad, and the process must keep running through it."""
  try:
    return params.get_bool(SETTING) and dc_charge_supported(CP)
  except UnknownKeyName:
    return False


def session_active(params) -> bool:
  """A session holds the device offroad: its deadline has not passed."""
  try:
    deadline = params.get(SESSION)
  except UnknownKeyName:
    return False
  try:
    return deadline is not None and float(deadline) > boot_time()
  except (TypeError, ValueError):
    return False
