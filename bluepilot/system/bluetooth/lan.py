"""The paired phones' Companion sessions over the local Wi-Fi network, found with Bonjour.

While the comma is parked with a saved phone and on a private Wi-Fi network, it listens on its Wi-Fi address and
announces `_bpcompanion._tcp` once for each saved phone. Each announcement carries a random nonce and a tag only that
phone can check (HMAC of the nonce with its bond secret), so it names no phone or comma. A session opens with the same
challenge and proof as a Bluetooth reconnect, and every command after it is the same sealed command the Bluetooth link
carries. Bodies travel as base64 text, which the app's native HTTP client sends as is.

Remote access (bluepilot/system/companion_tailnet) runs the same sessions for a phone on the owner's tailnet. Its
userspace-mode node hands a peer's connection to the comma's tailnet address to loopback on the same port, so that
listener binds 127.0.0.1 on tailnet.PORT, is not announced, and gives the phone the tailnet address for media.
"""
import base64
import binascii
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import ip_address
import secrets
import shutil
import subprocess
from threading import BoundedSemaphore, Lock, Thread
import time

from bluepilot.system.bluetooth import bond, pairing, session, setup
from bluepilot.system.companion_tailnet import tailnet

SERVICE_TYPE = "_bpcompanion._tcp"
ANNOUNCE_TAG = b"BluePilot Companion v2 lan\0"
CHALLENGE_SECONDS = 10
MAX_BODY = 1024  # base64 of a 16-byte handle and a 512-byte command
OPEN_INTERVAL = 0.5


def announcement_tag(secret: bytes, nonce: bytes) -> str:
  return hmac.digest(secret, ANNOUNCE_TAG + nonce, "sha256")[:8].hex()


class SessionRequest(BaseHTTPRequestHandler):
  server: "SessionServer"

  def setup(self):
    self.request.settimeout(8)
    super().setup()

  def log_message(self, *args):
    pass

  def _send(self, payload: bytes, status=200):
    payload = base64.b64encode(payload)
    self.send_response(status)
    self.send_header("Content-Type", "text/plain")
    self.send_header("Cache-Control", "no-store")
    self.send_header("Content-Length", str(len(payload)))
    self.end_headers()
    self.wfile.write(payload)

  def _body(self):
    length = int(self.headers.get("Content-Length") or 0)
    if not 0 < length <= MAX_BODY:
      raise ValueError("Invalid request size")
    try:
      return base64.b64decode(self.rfile.read(length), validate=True)
    except binascii.Error as error:
      raise ValueError("Invalid request body") from error

  def do_GET(self):
    if self.path != "/api/companion/session/challenge":
      self._send(b"", 404)
      return
    handle, challenge = self.server.challenge()
    self._send(handle + challenge if challenge else b"", 200 if challenge else 403)

  def do_POST(self):
    try:
      if self.path == "/api/companion/session/open":
        body = self._body()
        reply = self.server.open(body[:16], body[16:])
      elif self.path == "/api/companion/session/command":
        body = self._body()
        reply = self.server.command(body[:16], body[16:])
      else:
        self._send(b"", 404)
        return
    except (PermissionError, ValueError, OSError):
      self._send(b"", 403)
      return
    self._send(reply)


class SessionServer(ThreadingHTTPServer):
  """One session at a time for each saved phone. A phone's new session closes its own before it, not another phone's."""

  daemon_threads = True

  def __init__(self, address, phones: tuple[bond.Bond, ...], media_host: str | None = None):
    self.phones = phones
    # The tailnet address a remote access listener's sessions give the phone; None on the shared Wi-Fi
    self.media_host = media_host
    self._lock = Lock()
    self._requests = BoundedSemaphore(4)
    self._challenges: dict[bytes, tuple[bytes, float]] = {}
    # The open session of each phone, with the handle its commands carry
    self._sessions: dict[bond.Bond, tuple[bytes, session.Session]] = {}
    self._last_open = 0.0
    # Every command runs on one thread, in order, as on the Bluetooth link: the session keeps cereal subscribers.
    self._worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="companion-lan")
    super().__init__(address, SessionRequest)
    Thread(target=self.serve_forever, kwargs={"poll_interval": 0.2}, daemon=True).start()

  def process_request(self, request, client_address):
    if not self._requests.acquire(blocking=False):
      self.shutdown_request(request)
      return
    try:
      super().process_request(request, client_address)
    except BaseException:
      self._requests.release()
      raise

  def process_request_thread(self, request, client_address):
    try:
      super().process_request_thread(request, client_address)
    finally:
      self._requests.release()

  def available(self):
    return pairing.parked() and bond.phones() == self.phones

  def challenge(self):
    if not self.available():
      return b"", b""
    now = time.monotonic()
    with self._lock:
      self._challenges = {key: value for key, value in self._challenges.items() if value[1] > now}
      if len(self._challenges) >= 8:
        return b"", b""
      handle, challenge = secrets.token_bytes(16), secrets.token_bytes(16)
      self._challenges[handle] = (challenge, now + CHALLENGE_SECONDS)
    return handle, challenge

  def open(self, handle: bytes, proof: bytes):
    with self._lock:
      stored = self._challenges.pop(handle, None)
      now = time.monotonic()
      if stored is None or stored[1] <= now or now - self._last_open < OPEN_INTERVAL or not self.available():
        raise PermissionError("Challenge unavailable")
      self._last_open = now
      opened, hello = self._worker.submit(session.reconnect, self.phones, stored[0], proof,
                                          over_wifi=True, tailnet_host=self.media_host).result()
      handle = secrets.token_bytes(16)
      previous = self._sessions.get(opened.phone)
      self._sessions[opened.phone] = handle, opened
    if previous is not None:
      self._worker.submit(previous[1].close)
    return handle + hello

  def command(self, handle: bytes, request: bytes):
    with self._lock:
      current = None
      for issued, opened in self._sessions.values():
        if hmac.compare_digest(handle, issued):
          current = opened
    if current is None:
      raise PermissionError("No session")
    return self._worker.submit(current.command, request).result()

  def maintain(self):
    with self._lock:
      current = list(self._sessions.items())
    for phone, (_, opened) in current:
      if time.monotonic() >= opened.expires or not opened.credential_valid() or not pairing.parked():
        self._end(phone, opened)
        continue
      setup.hold_network()
      self._worker.submit(opened.close_expired_networks).result()
      if opened.terminal_active():
        self._worker.submit(opened.maintain_terminal).result()

  def _end(self, phone: bond.Bond, opened: session.Session):
    with self._lock:
      if self._sessions.get(phone, (b"", None))[1] is not opened:
        return
      del self._sessions[phone]
    self._worker.submit(opened.close).result()

  def end_session(self):
    with self._lock:
      current, self._sessions = list(self._sessions.values()), {}
    for _, opened in current:
      self._worker.submit(opened.close).result()

  def close(self):
    self.end_session()
    self.shutdown()
    self.server_close()
    self._worker.shutdown(wait=True)


def wifi_address() -> str | None:
  from bluepilot.backend.network.utils import get_wifi_ip

  address = get_wifi_ip()
  return address if address and ip_address(address).is_private else None


def instance_name(index: int) -> str:
  """The Bonjour name of the announcement for the saved phone at this place; each needs its own name on the network."""
  return "BluePilot comma" if index == 0 else f"BluePilot comma {index + 1}"


class Announcer:
  """Runs the listener, and an announcement for each saved phone, while the comma is parked on Wi-Fi; and the remote
  access listener while the comma's tailnet node is connected. Each starts and stops on its own."""

  def __init__(self):
    self.server: SessionServer | None = None
    self.tailnet_server: SessionServer | None = None
    self._publishers: list[subprocess.Popen] = []

  def update(self):
    phones = bond.phones() if pairing.parked() else ()
    address = wifi_address() if phones else None
    if self.server is not None and (address is None or phones != self.server.phones
                                    or self.server.server_address[0] != address
                                    or any(publisher.poll() is not None for publisher in self._publishers)):
      self._stop_wifi()
    if self.server is None and phones and address is not None:
      self._start(phones, address)
    self._update_tailnet(phones)
    if self.server is not None:
      self.server.maintain()
    if self.tailnet_server is not None:
      self.tailnet_server.maintain()

  def _update_tailnet(self, phones: tuple[bond.Bond, ...]):
    host = tailnet.connected_address() if phones else None
    current = self.tailnet_server
    if current is not None and (host is None or phones != current.phones or current.media_host != host):
      self._stop_tailnet()
    if self.tailnet_server is None and phones and host is not None:
      with suppress(OSError):  # the port is taken: try again at the next update
        self.tailnet_server = SessionServer(("127.0.0.1", tailnet.PORT), phones, media_host=host)

  def _start(self, phones: tuple[bond.Bond, ...], address: str):
    avahi = shutil.which("avahi-publish")
    if avahi is None:
      return
    try:
      server = SessionServer((address, 0), phones)
    except OSError:
      return
    port = server.server_address[1]
    for index, phone in enumerate(phones):
      nonce = secrets.token_bytes(8)
      txt = ["v=1", f"n={nonce.hex()}", f"t={announcement_tag(phone.secret, nonce)}", f"a={address}:{port}"]
      try:
        self._publishers.append(subprocess.Popen([avahi, "-s", instance_name(index), SERVICE_TYPE, str(port), *txt],
                                                 stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
      except OSError:
        self.server = server
        self._stop_wifi()
        return
    self.server = server

  def stop(self):
    self._stop_wifi()
    self._stop_tailnet()

  def _stop_tailnet(self):
    if self.tailnet_server is not None:
      self.tailnet_server.close()
      self.tailnet_server = None

  def _stop_wifi(self):
    publishers, self._publishers = self._publishers, []
    for publisher in publishers:
      with suppress(ProcessLookupError):
        publisher.terminate()
    for publisher in publishers:
      with suppress(subprocess.TimeoutExpired):
        publisher.wait(timeout=2)
    if self.server is not None:
      self.server.close()
      self.server = None

