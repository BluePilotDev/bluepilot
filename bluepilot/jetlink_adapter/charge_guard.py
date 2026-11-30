"""
The Charge Phone guard (#327): JetLink asks an iPhone on the iOS link to charge from the comma when JetlinkChargePhone
is on, and a supply that can't carry both drops the comma about a second later. The setting persists and JetLink asks
again at every boot: a reboot loop. So jetlinkd counts the boots it starts in with the iOS link and Charge Phone on; a
boot that stays up LONG_BOOT_S clears the count, and the boot after SHORT_BOOTS short ones turns Charge Phone off with
an offroad alert instead of counting.

The count is a param (JetlinkChargeBoots), written with block=True: params.cc writes a temporary file, fsyncs it,
renames it over and fsyncs the directory, so it is on disk before JetLink's first step can swap the power. The boot
id it records counts a boot once, however often manager restarts the owner in it. Uptime, not the wall clock: the
comma boots with the wrong time. The PMIC's power-on reason can't tell these boots apart (it reads SMPL after a plain
reboot too).
"""
import threading
from pathlib import Path

from openpilot.bluepilot.jetlink_adapter import KEYS, MODES
from openpilot.common.swaglog import cloudlog

BOOTS = 'JetlinkChargeBoots'
ALERT = 'Offroad_JetlinkChargeOff'
IOS = MODES.index('ios')
# a boot up this long was not cut short by the swap
LONG_BOOT_S = 180.
# short boots in a row before the next one turns Charge Phone off
SHORT_BOOTS = 2


def _boot_id() -> str:
  return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def _uptime() -> float:
  return float(Path('/proc/uptime').read_text().split()[0])


def _count(params) -> tuple[int, str | None]:
  """The stored count and the boot it last counted; anything unreadable is 0 and none."""
  state = params.get(BOOTS)
  if not isinstance(state, dict):
    return 0, None
  count, boot = state.get('count'), state.get('boot')
  return (count if isinstance(count, int) and count > 0 else 0), (boot if isinstance(boot, str) else None)


def _write(params, count: int, boot: str | None) -> None:
  params.put(BOOTS, {'count': count, 'boot': boot}, block=True)


def on_owner_start(params, boot_id: str, uptime: float) -> float | None:
  """Count this boot, clear the count, or end the loop. Returns the seconds until this boot is long enough to clear
  the count, or None when there is no count to clear."""
  count, counted = _count(params)
  if uptime >= LONG_BOOT_S:
    if count:
      _write(params, 0, counted)
    return None

  armed = params.get(KEYS.link) == IOS and params.get_bool(KEYS.charge_phone)
  if armed and counted != boot_id:
    if count >= SHORT_BOOTS:
      # first, before JetLink's owner reads it; this boot is recorded so a restarted owner does not count it
      params.put_bool(KEYS.charge_phone, False, block=True)
      count = 0
      _write(params, count, boot_id)
      from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
      set_offroad_alert(ALERT, True)
      cloudlog.warning("jetlink: Charge Phone turned off after %d short boots in a row", SHORT_BOOTS)
    else:
      count += 1
      _write(params, count, boot_id)
  return LONG_BOOT_S - uptime if count else None


def clear(params) -> None:
  """This boot reached LONG_BOOT_S: the next one starts from 0."""
  try:
    count, counted = _count(params)
    if count:
      _write(params, 0, counted)
  except Exception:
    cloudlog.exception("jetlink: the Charge Phone guard could not clear its count")


def run(params=None, boot_id=_boot_id, uptime=_uptime, timer=threading.Timer) -> None:
  """At jetlinkd's start, before JetLink's owner: on_owner_start(), then clear() on a daemon timer once the boot is
  LONG_BOOT_S old. A restarted owner checks the uptime again and sets its own timer, so a restart never loses the
  clear. Never raises: on any failure JetLink starts as it did before the guard."""
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    wait = on_owner_start(params, boot_id(), uptime())
    if wait is not None:
      t = timer(wait, clear, (params,))
      t.daemon = True
      t.start()
  except Exception:
    cloudlog.exception("jetlink: the Charge Phone guard failed; JetLink starts without it")
