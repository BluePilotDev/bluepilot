"""Wi-Fi power save off while the phone is about to connect to a camera or is watching one.

AGNOS's NetworkManager turns 802.11 power save on for every Wi-Fi connection (wifi.powersave = 3): the radio sleeps
between beacons, and a packet for the comma waits for the next one, up to about 100 ms. That is what the phone's camera
offer and its stream would wait on. While a camera grant is open (from the grant over Bluetooth, through the phone's
offer, to the end of its stream, or the grant's expiry unused) power save is off; once none is, it is on again, as
NetworkManager had it.

It is switched through wpa_supplicant's control socket: SET ps 0 or 1, which wpa_supplicant's nl80211 driver passes to
the kernel as the interface's power save. Nothing reconnects, unlike a change to NetworkManager's connection, which has
to be activated again. Off is said again every REASSERT_SECONDS while held, as joining a network (the phone's hotspot)
puts NetworkManager's setting back. A worker that dies while it holds leaves power save off until the next connection.
"""
import os
import shutil
import socket
import sys
import tempfile
import time
from threading import Lock, Thread

WPA_SOCKET = "/run/wpa_supplicant/wlan0"
CHECK_SECONDS = 1.
REASSERT_SECONDS = 10.


def wpa_command(command, path=WPA_SOCKET, timeout=1.) -> bool:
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
      while True:
        reply = sock.recv(4096).decode("utf-8", "replace")
        if not reply.startswith("<"):  # "<n>" lines are unsolicited events
          return reply.strip() == "OK"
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


class WifiAwake:
  """hold(active) for each camera grant: power save stays off while any holder's active() is true."""

  def __init__(self, send=wpa_command, clock=time.monotonic, note=None, background=True):
    self._send = send
    self._clock = clock
    self._note = note
    self._background = background
    self._holders = []
    self._lock = Lock()
    self._said_off_at = None
    self._off = False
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
    """Switches power save to what the holders want; True while any holds."""
    with self._lock:
      self._holders = [holder for holder in self._holders if _active(holder)]
      held = bool(self._holders)
      now = self._clock()
      if held and (self._said_off_at is None or now - self._said_off_at >= REASSERT_SECONDS):
        self._said_off_at = now  # a refusal is tried again at the next reassert
        if self._send("SET ps 0") and not self._off:
          self._off = True
          self._log("Wi-Fi power save off for the camera")
      elif not held and self._said_off_at is not None:
        self._said_off_at = None
        if self._off:
          self._off = False
          self._log("Wi-Fi power save back on" if self._send("SET ps 1") else "Wi-Fi power save could not be put back on")
      return held

  def _log(self, text):
    note = self._note
    if note is None:
      from bluepilot.system.bluetooth import link_log
      note = link_log.note
    note(text)

  def _run(self):
    while True:
      time.sleep(CHECK_SECONDS)
      if self.check():
        continue
      with self._lock:
        if not self._holders:  # a hold() since the check keeps this running
          self._thread = None
          return


WIFI_AWAKE = WifiAwake()


def hold_for_camera(active) -> None:
  """Called for each camera grant. Only on a comma: elsewhere (tests, a computer) there is no wpa_supplicant socket."""
  if os.path.exists(WPA_SOCKET):
    WIFI_AWAKE.hold(active)
