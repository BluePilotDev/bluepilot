"""Keep WLAN awake for paired drives, parked cameras and active parked recording work.

NetworkManager reapplies Wi-Fi power save on association. hardwared's noncritical hardware poll owns the
policy: onroad only with Companion Bluetooth on and a phone paired (the drives a phone can follow), and parked
only while a camera or route hold is fresh. It reasserts the setting without cycling the interface, and is the only
process that restores power save. The Companion worker signals a camera hold in memory, separate from the BP
view display marker. The hold expires even if the worker dies.
"""
import os
from pathlib import Path
import shutil
import socket
import sys
import tempfile
import time
from threading import Lock, Thread

from bluepilot.system.bluetooth import route_power, wifi_readback
from bluepilot.system.bluetooth.bpview_streaming import StreamingBeat, bp_view_streaming

CAMERA_HOLD = "/dev/shm/bp_wifi_camera"
OFFROAD = Path("/data/params/d/IsOffroad")
WPA_SOCKET = "/run/wpa_supplicant/wlan0"
CHECK_SECONDS = 1.
REASSERT_SECONDS = 2.


def wpa_command(command, path=WPA_SOCKET, timeout=.2) -> bool:
  """One command to wpa_supplicant; True when it answers OK."""
  folder = None
  try:
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
      sock.settimeout(timeout)
      # the answer comes back to this socket's name: an abstract one on Linux, a file elsewhere (tests on a computer)
      if sys.platform.startswith("linux"):
        sock.bind(f"\0bluepilot-wifi-awake-{os.getpid()}-{time.monotonic_ns()}")
      else:
        folder = tempfile.mkdtemp()
        sock.bind(os.path.join(folder, "client"))
      sock.connect(path)
      sock.send(command.encode())
      deadline = time.monotonic() + timeout
      while time.monotonic() < deadline:
        sock.settimeout(max(.001, deadline - time.monotonic()))
        reply = sock.recv(4096).decode("utf-8", "replace")
        if not reply.startswith("<"):  # "<n>" lines are unsolicited events
          return reply.strip() == "OK"
      return False
  except OSError:
    return False
  finally:
    if folder is not None:
      shutil.rmtree(folder, ignore_errors=True)


def _active(holder) -> bool:
  try:
    return bool(holder())
  except Exception:  # a holder that can't say is done
    return False


class WifiPower:
  """Called on the noncritical hardware thread. Onroad needs no Bluetooth or camera session, only a paired phone
  (poll_wifi_power decides that)."""

  def __init__(self, send=wpa_command, clock=time.monotonic, note=None):
    self._send = send
    self._clock = clock
    self._note = note
    self._said_off_at = None
    self._restore = False
    self._was_off = False
    self._failed = False

  def update(self, onroad: bool, camera: bool, routes: bool = False) -> None:
    now = self._clock()
    if onroad or camera or routes:
      if self._said_off_at is not None and now - self._said_off_at < REASSERT_SECONDS:
        return
      if not self._restore:
        # Do not turn power save on after a transfer if the network already had it disabled.
        self._was_off = routes and wifi_readback.power_save() is False
      if self._send("SET ps 0"):
        if not self._restore or self._failed:
          reason = "onroad" if onroad else "for the camera" if camera else "for routes"
          self._log(f"Wi-Fi power save off {reason}")
        self._restore = True
        self._failed = False
        self._said_off_at = now
      elif not self._failed:
        self._failed = True
        self._log("Could not disable Wi-Fi power save, retrying")
    else:
      self._said_off_at = None
      if self._restore:
        if self._was_off:
          self._restore = False
        elif self._send("SET ps 1"):
          self._restore = False
          self._log("Wi-Fi power save back on")
        elif not self._failed:
          self._failed = True
          self._log("Could not restore Wi-Fi power save, retrying")
          return
      if not self._restore:
        self._failed = False

  def _log(self, text):
    if self._note is not None:
      self._note(text)


class CameraHolds:
  """Collect concurrent camera grants in the Companion worker, reporting one hold for all of them."""

  def __init__(self, report, background=True):
    self._report = report
    self._background = background
    self._holders = []
    self._lock = Lock()
    self._thread = None

  def hold(self, active) -> None:
    start = None
    with self._lock:
      self._holders.append(active)
      if self._background and self._thread is None:
        start = self._thread = Thread(target=self._run, name="companion-wifi-awake", daemon=True)
    self.check()
    if start is not None:
      start.start()

  def check(self) -> bool:
    """Refresh the hold while at least one camera grant remains valid."""
    with self._lock:
      self._holders = [holder for holder in self._holders if _active(holder)]
      held = bool(self._holders)
      self._report(held)
      return held

  def _run(self):
    while True:
      time.sleep(CHECK_SECONDS)
      if self.check():
        continue
      with self._lock:
        if not self._holders:  # a hold() since the check keeps this running
          self._thread = None
          return


_beat = StreamingBeat(CAMERA_HOLD)
_camera_holds = CameraHolds(lambda held: _beat.beat() if held else _beat.end())


def hold_for_camera(active) -> None:
  if sys.platform.startswith("linux") and os.path.isdir("/dev/shm"):
    _camera_holds.hold(active)


def companion_paired() -> bool:
  """Companion Bluetooth is on and at least one phone is paired: the only drives a phone can follow. Reads no
  credential, so hardwared needs no permission for it."""
  from bluepilot.system.bluetooth import bond, setup
  try:
    return setup.enabled() and bond.paired()
  except OSError:
    return False


def poll_wifi_power(power: WifiPower, paired=companion_paired) -> None:
  # IsOffroad is published by manager, even when Companion is disabled or no phone has ever paired. Without a paired
  # phone a drive leaves power save as NetworkManager set it.
  try:
    phase = OFFROAD.read_bytes().strip()
  except OSError:
    return
  if phase in (b"0", b"1"):
    power.update(phase == b"0" and paired(), bp_view_streaming(CAMERA_HOLD), phase == b"1" and route_power.active())
