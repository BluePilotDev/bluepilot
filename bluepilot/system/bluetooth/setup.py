"""Companion Bluetooth: the comma screen's switch, and the process that runs the radio while it is on.

The radio is AGNOS's own. sunnypilot's AGNOS (20.8-sunnypilot.1 and later) has the Bluetooth kernel, BlueZ and
btattach.service, which attaches the Qualcomm controller with a per-device address; bluetooth.service then runs
bluetoothd on the system D-Bus and keeps its pairings in /data/bluetooth. An AGNOS without them has no Companion
Bluetooth. AGNOS's own switch (the BluetoothEnabled param watcher) is not used: BluePilot starts and stops the two units
itself while parked or driving with a paired phone. Live data and cameras have separate opt-ins.
"""
import logging
import os
from pathlib import Path
import subprocess
import sys
from threading import Lock
import time
from urllib.parse import urlsplit

logger = logging.getLogger(__name__)

BASE = Path(__file__).resolve().parents[3]
STATE = Path("/data/bluepilot-bluetooth")
ENABLED = STATE / "enabled"
LIVE_PREVIEW = STATE / "live-preview"
CAMERA_PREVIEW = STATE / "camera-preview"
DRIVE_PLACES = STATE / "drive-places"
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")
ERROR = STATE / "error"
# Left by the boot image installer BluePilot used before AGNOS had Bluetooth; removed when the radio starts
RETIRED = ("install-request", "installing", "attempt.json")
MODEL = Path("/sys/firmware/devicetree/base/model")
SUPPORTED = (b"comma tizi", b"comma mici")
ATTACH_SERVICE = Path("/usr/lib/systemd/system/btattach.service")
RADIO_UNITS = ("btattach.service", "bluetooth.service")
COMPANION_UNIT = "bluepilot-companion-ble.service"
ADAPTER = Path("/sys/class/bluetooth/hci0")
# seconds without hci0 before starting the radio again; btattach.sh gives up after five attempts of about 9 s
RADIO_RETRY = 30
# seconds between checks that the Companion service still runs; it is started again if it exited
COMPANION_CHECK = 10
# The App Store listing, once it is public: shown as a QR code until a phone is paired
APP_URL = ""


def read(path: Path, default: str = "") -> str:
  try:
    return path.read_text().strip()
  except OSError:
    return default


def put(path: Path, text: str) -> None:
  STATE.mkdir(parents=True, exist_ok=True)
  tmp = path.with_name(f"{path.name}.{os.getpid()}.tmp")
  tmp.write_text(text)
  tmp.replace(path)


def app_url(url: str = APP_URL) -> str:
  parts = urlsplit(url)
  return url if parts.scheme == "https" and parts.netloc == "apps.apple.com" and parts.path else ""


def available() -> bool:
  """A comma 3X or comma four on an AGNOS that ships the Bluetooth radio."""
  try:
    return MODEL.read_bytes().rstrip(b"\0") in SUPPORTED and ATTACH_SERVICE.is_file()
  except OSError:
    return False


def enabled() -> bool:
  return ENABLED.is_file()


def live_preview_enabled() -> bool:
  return read(LIVE_PREVIEW) == "1"


def camera_preview_enabled() -> bool:
  return live_preview_enabled() and read(CAMERA_PREVIEW) == "1"


def drive_places_enabled() -> bool:
  """Device-local permission, independent of pairing and the live view switches."""
  try:
    return DRIVE_PLACES.read_bytes() == b"1"
  except OSError:
    return False


def set_drive_places(allow: bool, parked: bool) -> None:
  if not parked:
    return
  if allow:
    put(DRIVE_PLACES, "1")
  else:
    DRIVE_PLACES.unlink(missing_ok=True)


def can_name_drives() -> bool:
  from bluepilot.system.bluetooth import bond, pairing
  return drive_places_enabled() and pairing.parked() and bond.paired()


def pairing_available() -> bool:
  return enabled() and ADAPTER.exists()


# Registration survives while the GATT loop is alive. hci0 alone can outlive the service.
RADIO_BEAT = Path('/dev/shm/bp_companion_radio')


def radio_beat() -> None:
  try:
    RADIO_BEAT.write_text(str(time.monotonic()))
  except OSError:
    pass


def radio_ready() -> bool:
  try:
    return 0 <= time.monotonic() - float(read(RADIO_BEAT)) < 10
  except ValueError:
    return False


def preview_status(radio: str, live: bool, cameras: bool) -> tuple[str, str]:
  if radio != "Bluetooth is on":
    inactive = "Bluetooth off" if radio == "Off" or radio.startswith("Off while") else "Starting" if radio.startswith("Starting") else "Unavailable"
    return inactive, inactive
  return ("Allowed" if live else "Off", ("Over Wi-Fi" if cameras else "Off") if live else "Needs live view")


def status() -> str:
  if error := read(ERROR):
    return error
  if not available():
    return "Bluetooth needs sunnypilot AGNOS"
  if enabled() and ADAPTER.exists():
    return "Bluetooth is on" if radio_ready() else "Waiting for Companion"
  if enabled():
    from bluepilot.system.bluetooth import bond, pairing

    # With the car on the radio runs only for a paired phone (should_run).
    if read(pairing.PARAMS / "IsOffroad") == "0" and not bond.paired():
      return "Off while the car is on. Pair a phone with the car off."
    return "Starting Bluetooth"
  return "Off"


def set_live_preview(enabled_value: bool, parked: bool) -> None:
  """Allow live data and driving settings. Turning this off clears the separate camera opt-in too."""
  if not parked:
    return
  if enabled_value:
    put(LIVE_PREVIEW, "1")
  else:
    LIVE_PREVIEW.unlink(missing_ok=True)
    CAMERA_PREVIEW.unlink(missing_ok=True)


def set_camera_preview(enabled_value: bool, parked: bool) -> None:
  if not parked:
    return
  if enabled_value and live_preview_enabled():
    put(CAMERA_PREVIEW, "1")
  elif not enabled_value:
    CAMERA_PREVIEW.unlink(missing_ok=True)


def request(enabled_value: bool, parked: bool) -> None:
  """The switch: bp_bluetooth starts the radio once it is on and stops it once it is off."""
  if not parked:
    return
  if not enabled_value:
    ENABLED.unlink(missing_ok=True)
    ERROR.unlink(missing_ok=True)
    return
  if not available():
    return
  put(ENABLED, "1")
  ERROR.unlink(missing_ok=True)


def radio(action: str) -> int:
  """Start or stop AGNOS's Bluetooth units. Stopping btattach blocks the radio again (its ExecStopPost)."""
  units = RADIO_UNITS if action == "start" else RADIO_UNITS[::-1]
  return subprocess.run(["sudo", "-n", "systemctl", action, *units], check=False).returncode


# The Wi-Fi picker runs in the UI process. Only the Companion service writes this boot-local heartbeat.
# A short expiry spans GATT re-registration at ignition and also releases the network if the service dies.
NETWORK_HOLD = Path("/run/bluepilot-companion-wifi")
NETWORK_HOLD_SECONDS = 15
_HOLD_LOCK = Lock()
_hold_until = 0.0


def network_held() -> bool:
  try:
    return 0 <= time.monotonic() - float(read(NETWORK_HOLD)) < NETWORK_HOLD_SECONDS
  except ValueError:
    return False


def hold_network() -> None:
  global _hold_until
  with _HOLD_LOCK:
    now = time.monotonic()
    if now < _hold_until:
      return
    try:
      temporary = NETWORK_HOLD.with_suffix(f".{os.getpid()}.tmp")
      temporary.write_text(str(now))
      temporary.replace(NETWORK_HOLD)
      _hold_until = now + 4
    except OSError:
      pass


def should_run(started, params, CP) -> bool:
  from bluepilot.system.bluetooth import bond

  return enabled() and available() and (not started or bond.paired())


def fail(message: str) -> None:
  if read(ERROR) != message:
    put(ERROR, message)


def companion_running() -> bool:
  return subprocess.run(["systemctl", "is-active", "--quiet", COMPANION_UNIT], check=False).returncode == 0


def start_companion() -> None:
  worker = str(Path(__file__).with_name("companion_gatt.py"))
  result = subprocess.run([
    "sudo", "-n", "systemd-run", f"--unit={COMPANION_UNIT}", "--collect",
    # stops with bluetoothd, which radio("stop") stops
    f"--property=BindsTo={RADIO_UNITS[1]}", f"--property=After={RADIO_UNITS[1]}",
    # Runs as root: no __pycache__ in the checkout from it or the Python it starts, or the updater's
    # git clean (as comma) fails on a root-owned folder
    "--setenv=PYTHONDONTWRITEBYTECODE=1",
    "--", sys.executable, worker,
  ], check=False)
  if result.returncode:
    fail("Could not start Companion Bluetooth pairing")


def main() -> None:
  """Runs until the manager stops it, and never returns before: the manager does not start a process again that
  exits while it should run. hci0 comes and goes on its own: btattach.sh power-cycles the controller to retry a failed
  firmware load, and its unit restarts on failure, so a missing radio is waited for, and started again every
  RADIO_RETRY seconds, while the process keeps running. The Companion service is started again too if it exits."""
  from bluepilot.system.bluetooth import bond, pairing

  def available_in_phase():
    # Reading the phase twice can miss the transition back to parked and stop the supervisor even
    # though manager still wants it running. GATT checks the phase separately before every operation.
    return pairing.parked() or (enabled() and bond.paired())

  if not available():
    return
  for name in RETIRED:
    (STATE / name).unlink(missing_ok=True)
  checked = -COMPANION_CHECK
  missing = 0
  try:
    while available_in_phase():
      if ADAPTER.exists():
        missing = 0
        ERROR.unlink(missing_ok=True)
        if time.monotonic() - checked >= COMPANION_CHECK and pairing_available():
          checked = time.monotonic()
          if not companion_running():
            start_companion()
      else:
        if missing % RADIO_RETRY == 0 and radio("start"):
          fail("Could not start Bluetooth service")
        elif missing >= RADIO_RETRY:
          fail("Bluetooth radio did not come up")
        missing += 1
      time.sleep(1)
  finally:
    radio("stop")
