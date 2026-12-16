"""Small Wi-Fi listener for the paired Companion media session."""
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import re
from threading import BoundedSemaphore, Thread
import time
from urllib.parse import parse_qs, urlsplit


class MediaRequest(BaseHTTPRequestHandler):
  server: "MediaServer"

  def setup(self):
    self.request.settimeout(8)
    super().setup()

  def log_message(self, *args):
    pass

  def send_json_response(self, data, status=200):
    payload = json.dumps(data).encode()
    self.send_response(status)
    self.send_header("Content-Type", "application/json")
    self.send_header("Cache-Control", "no-store")
    self.send_header("Content-Length", str(len(payload)))
    self.end_headers()
    self.wfile.write(payload)

  def do_GET(self):
    if self.server.origin is None:
      self.send_json_response({"error": "Companion media session ended"}, 403)
      return
    url = urlsplit(self.path)
    if url.path == "/api/companion/proof" and self.server.proof_key is not None:
      nonce = parse_qs(url.query).get("nonce", [""])[0]
      if re.fullmatch(r"[0-9a-f]{32}", nonce):
        proof = hmac.digest(self.server.proof_key, bytes.fromhex(nonce), "sha256")
        self.send_json_response({"proof": proof.hex()})
        return
    elif url.path == "/api/companion/screen":
      from bluepilot.system.bluetooth.screen import serve_http as serve_screen

      serve_screen(self)
      return
    elif self.server.screen_only:
      pass
    elif url.path == "/api/companion/download" and not url.query and self.server.camera is None:
      from bluepilot.backend.companion_download import send_companion_download

      send_companion_download(self)
      return
    elif url.path == "/api/companion/web/bundle.zip" and not url.query and self.server.camera is None:
      from bluepilot.backend.companion_web import send_bundle

      send_bundle(self)
      return
    elif url.path == "/api/companion/logs" and self.server.camera is None:
      from bluepilot.system.bluetooth.diagnostic_tools import serve_http

      serve_http(self)
      return
    self.send_json_response({"error": "Unavailable"}, 404)

  def do_POST(self):
    if self.path == "/api/companion/screen/touch":
      if self.server.origin is None:
        self.send_json_response({"error": "Companion media session ended"}, 403)
        return
      from bluepilot.system.bluetooth.screen import serve_touch

      serve_touch(self)
      return
    camera = self.server.camera
    if self.path != "/api/companion/camera" or camera is None:
      self.send_json_response({"error": "Unavailable"}, 404)
      return
    if self.server.origin is None:
      self.send_json_response({"error": "Camera grant expired"}, 403)
      return
    from bluepilot.system.bluetooth.camera import MAX_SIGNAL_BYTES

    try:
      length = int(self.headers.get("Content-Length", "0"))
      if not 0 < length <= MAX_SIGNAL_BYTES or self.headers.get_content_type() != "application/json":
        raise ValueError("Invalid camera request")
      response = camera.negotiate(json.loads(self.rfile.read(length)), self.client_address[0], self.server.server_address[0])
    except PermissionError:
      self.send_json_response({"error": "Unauthorized camera offer"}, 403)
    except ValueError:
      self.send_json_response({"error": "Invalid camera offer"}, 400)
    except OSError:
      self.send_json_response({"error": "Could not start the road camera"}, 503)
    else:
      self.send_json_response(response)


class MediaServer(ThreadingHTTPServer):
  def __init__(self, address, authorized, seconds, proof_key=None, camera=None, screen_only=False, host=None):
    self._authorized = authorized
    # The address the phone uses, when it is not the one bound: a remote access listener binds loopback and the phone
    # reaches it at the comma's tailnet address (bluepilot/system/companion_tailnet)
    self.host = host
    self.proof_key = proof_key
    self.camera = camera
    # A driving session's screen listener serves the proof and the screen, nothing parked.
    self.screen_only = screen_only
    self._camera_requests = BoundedSemaphore(3) if camera is not None else None
    self.renew(seconds)
    super().__init__(address, MediaRequest)
    try:
      Thread(target=self.serve_forever, kwargs={"poll_interval": 0.2}, daemon=True).start()
    except RuntimeError:
      self.server_close()
      raise

  def process_request(self, request, client_address):
    if self._camera_requests is not None and not self._camera_requests.acquire(blocking=False):
      self.shutdown_request(request)
      return
    try:
      super().process_request(request, client_address)
    except BaseException:
      if self._camera_requests is not None:
        self._camera_requests.release()
      raise

  def process_request_thread(self, request, client_address):
    try:
      super().process_request_thread(request, client_address)
    finally:
      if self._camera_requests is not None:
        self._camera_requests.release()

  @property
  def origin(self):
    if self.expires_at <= time.monotonic() or not self._authorized():
      return None
    host, port = self.server_address
    return f"http://{self.host or host}:{port}"

  def renew(self, seconds):
    self.expires_at = time.monotonic() + seconds

  def close(self):
    self.expires_at = 0
    if self.camera is not None:
      self.camera.close()
    self.shutdown()
    self.server_close()
