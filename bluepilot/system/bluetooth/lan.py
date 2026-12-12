"""The paired phone's Companion session over the local Wi-Fi network, found with Bonjour.

While the comma is parked with a saved phone and on a private Wi-Fi network, it listens on its Wi-Fi address and
announces `_bpcompanion._tcp`. The announcement carries a random nonce and a tag only the saved phone can check (HMAC
of the nonce with the bond secret), so it names no phone or comma. A session opens with the same challenge and proof
as a Bluetooth reconnect, and every command after it is the same sealed command the Bluetooth link carries. Bodies
travel as base64 text, which the app's native HTTP client sends as is.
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

from bluepilot.system.bluetooth import bond, pairing, session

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
  """One session at a time for the saved phone. A new session closes the one before it."""

  daemon_threads = True

  def __init__(self, address, identity: bond.Bond):
    self.identity = identity
    self._lock = Lock()
    self._requests = BoundedSemaphore(4)
    self._challenges: dict[bytes, tuple[bytes, float]] = {}
    self._session: session.Session | None = None
    self._handle = b""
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
    return pairing.parked() and bond.saved() == self.identity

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
      opened, hello = self._worker.submit(session.reconnect, self.identity, stored[0], proof).result()
      previous, self._session, self._handle = self._session, opened, secrets.token_bytes(16)
      handle = self._handle
    if previous is not None:
      self._worker.submit(previous.close)
    return handle + hello

  def command(self, handle: bytes, request: bytes):
    with self._lock:
      current = self._session if self._handle and hmac.compare_digest(handle, self._handle) else None
    if current is None:
      raise PermissionError("No session")
    return self._worker.submit(current.command, request).result()

  def maintain(self):
    with self._lock:
      current = self._session
    if current is None:
      return
    if time.monotonic() >= current.expires or not current.credential_valid() or not pairing.parked():
      self.end_session()
      return
    self._worker.submit(current.close_expired_networks).result()
    if current.terminal_active():
      self._worker.submit(current.maintain_terminal).result()

  def end_session(self):
    with self._lock:
      current, self._session, self._handle = self._session, None, b""
    if current is not None:
      self._worker.submit(current.close).result()

  def close(self):
    self.end_session()
    self.shutdown()
    self.server_close()
    self._worker.shutdown(wait=True)


def wifi_address() -> str | None:
  from bluepilot.backend.network.utils import get_wifi_ip

  address = get_wifi_ip()
  return address if address and ip_address(address).is_private else None


class Announcer:
  """Runs the listener and its Bonjour announcement while the comma is parked on Wi-Fi with a saved phone."""

  def __init__(self):
    self.server: SessionServer | None = None
    self._publisher: subprocess.Popen | None = None

  def update(self):
    identity = bond.saved() if pairing.parked() else None
    address = wifi_address() if identity is not None else None
    if self.server is not None and (address is None or identity != self.server.identity
                                    or self.server.server_address[0] != address
                                    or (self._publisher is not None and self._publisher.poll() is not None)):
      self.stop()
    if self.server is None and identity is not None and address is not None:
      self._start(identity, address)
    if self.server is not None:
      self.server.maintain()

  def _start(self, identity: bond.Bond, address: str):
    avahi = shutil.which("avahi-publish")
    if avahi is None:
      return
    try:
      server = SessionServer((address, 0), identity)
    except OSError:
      return
    nonce = secrets.token_bytes(8)
    port = server.server_address[1]
    txt = ["v=1", f"n={nonce.hex()}", f"t={announcement_tag(identity.secret, nonce)}", f"a={address}:{port}"]
    try:
      self._publisher = subprocess.Popen([avahi, "-s", "BluePilot comma", SERVICE_TYPE, str(port), *txt],
                                         stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError:
      server.close()
      return
    self.server = server

  def stop(self):
    if self._publisher is not None:
      with suppress(ProcessLookupError):
        self._publisher.terminate()
      with suppress(subprocess.TimeoutExpired):
        self._publisher.wait(timeout=2)
      self._publisher = None
    if self.server is not None:
      self.server.close()
      self.server = None

