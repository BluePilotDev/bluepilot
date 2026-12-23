"""
BluePilot: move to a better saved Wi-Fi network while parked.

NetworkManager joins the best saved network in range on its own when it connects, but it never leaves a network it is
on for a better one. Every FAVORITE_CHECK_PERIOD_SECONDS this checks whether a saved network that ranks above the
current one is in range with a usable signal, and moves to it (bluepilot/system/wifi_networks.py switch_target): the
preferred network (WifiFavoriteSSID) above all, then the order the Companion app set. A comma with no preferred network
and no order set is never moved.

It runs once per process, though the UI makes a WifiManager for each settings screen, and only while parked: a drive's
phone hotspot is never dropped for the home network as the car pulls in. It leaves the comma alone while the comma's own
hotspot is on, while a network is joining, and on a network the Companion app joined on request.
"""

import threading
import time

from bluepilot.system.bluetooth.setup import network_held
from openpilot.bluepilot.system import wifi_networks
from openpilot.common.swaglog import cloudlog

try:
  from openpilot.common.params import Params
except Exception:
  Params = None

FAVORITE_CHECK_PERIOD_SECONDS = 30  # Wait 30 seconds between checks
INITIAL_CHECK_DELAY = 30.0  # Wait 30 seconds after startup before first check
SCAN_WAIT_SECONDS = 5.0  # Wait 5 seconds after requesting scan for results to populate

# The first manager started in this process owns the check
_OWNER = threading.Lock()


def _text(value) -> str:
  if isinstance(value, bytes):
    value = value.decode('utf-8', errors='replace')
  return (value or '').strip('\x00')


class WifiFavoriteManager:
  """Moves the parked comma to a better saved network in range."""

  def __init__(self, wifi_manager, manager_factory=wifi_networks.NetworkManager, sleep=time.sleep):
    self._wifi_manager = wifi_manager
    self._factory = manager_factory
    self._sleep = sleep
    self._exit = False
    self._owner = False
    self._thread = threading.Thread(target=self._run, daemon=True)

  def start(self):
    """Start the check, unless another manager in this process already runs it."""
    if not _OWNER.acquire(blocking=False):
      return
    self._owner = True
    self._thread.start()

  def stop(self):
    """Signal the thread to stop and wait for it."""
    self._exit = True
    if self._thread.is_alive():
      self._thread.join()
    if self._owner:
      self._owner = False
      _OWNER.release()

  def _run(self):
    startup_time = time.monotonic()
    last_check_time = 0.0

    while not self._exit:
      current_time = time.monotonic()
      if current_time - startup_time < INITIAL_CHECK_DELAY or current_time - last_check_time < FAVORITE_CHECK_PERIOD_SECONDS:
        time.sleep(1)
        continue
      last_check_time = current_time
      try:
        self.check()
      except Exception as e:
        cloudlog.exception(f"BluePilot: Error checking preferred Wi-Fi networks: {e}")

  def check(self, params=None):
    """One check. Returns the network it moved to, or None."""
    if params is None:
      if Params is None:
        return None
      params = Params()
    if not params.get_bool("IsOffroad") or network_held():
      return None
    preferred = _text(params.get("WifiFavoriteSSID"))

    with self._factory() as manager:
      device = manager.device()
      if manager.mode(device) == wifi_networks.MODE_AP:
        return None  # the comma's own hotspot is on
      saved = manager.saved()
      ranked = (preferred and any(network.ssid == preferred for network in saved)) or len({network.priority for network in saved}) > 1
      if not ranked:
        return None  # nothing ranks above anything else: NetworkManager's own choice stands
      path, state = manager.active(device)
      if state == wifi_networks.ACTIVATING:
        return None
      current = next((network.ssid for network in saved if network.path == path), None) if state == wifi_networks.ACTIVATED else None
      if current is not None and current == wifi_networks.held():
        return None  # joined on request from the Companion app
      manager.request_scan(device)
      self._sleep(SCAN_WAIT_SECONDS)
      visible = wifi_networks.in_range(manager.access_points(device))

    target = wifi_networks.switch_target(current, visible, saved, preferred)
    # The phone can connect or ignition can change during the scan.
    if target is None or not params.get_bool("IsOffroad") or network_held():
      return None
    cloudlog.info(f"BluePilot: moving from '{current}' to the better saved network '{target}' (signal {visible[target]}%)")
    self._wifi_manager.activate_connection(target, block=False)
    return target
