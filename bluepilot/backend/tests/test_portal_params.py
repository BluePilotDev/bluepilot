"""A param key from a request is one plain name: the portal never joins a path from the network onto the params folder.

Run against the real request handler on a local socket with the real Params class (the compiled params library), its
folder a temporary one laid out as on a device (<tmp>/params/d), and the client a network address.
"""
import http.client
import json
import os
import shutil
import tempfile
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest import mock

from openpilot.common.params import Params

from bluepilot.backend import bp_portal
from bluepilot.backend.params import params_manager

LAN_CLIENT = ("192.168.43.20", 50000)
OUTSIDE = b"a file outside the params folder"


class Server(ThreadingHTTPServer):
  """The portal's handler on 127.0.0.1; every request is seen as coming from a client on the network."""
  daemon_threads = True

  def finish_request(self, request, client_address):
    self.RequestHandlerClass(request, LAN_CLIENT, self)


class TestPortalParamKeysEndToEnd(unittest.TestCase):
  def setUp(self):
    self.tmp = Path(tempfile.mkdtemp()).resolve()
    self.addCleanup(shutil.rmtree, self.tmp, ignore_errors=True)
    self.params_dir = self.tmp / "params" / "d"
    self.params_dir.mkdir(parents=True)
    self.existing = self.tmp / "existing.json"
    self.existing.write_bytes(OUTSIDE)
    self.params = Params(str(self.tmp / "params"))

    for target, name, value in [
      (bp_portal, "should_server_run", lambda: True),
      (bp_portal, "is_onroad", lambda: False),
      (bp_portal, "params", self.params),
      (bp_portal, "broadcast_websocket_event", lambda *a, **k: None),
      (params_manager, "PARAMS_DIR", str(self.params_dir)),
    ]:
      patcher = mock.patch.object(target, name, value)
      patcher.start()
      self.addCleanup(patcher.stop)

    self.server = Server(("127.0.0.1", 0), bp_portal.WebRoutesHandler)
    threading.Thread(target=self.server.serve_forever, daemon=True).start()
    self.addCleanup(self.server.server_close)
    self.addCleanup(self.server.shutdown)

  def request(self, method, path, body=None):
    """`body` is sent as given when it is bytes (so an escaped key reaches the handler unchanged), else as JSON."""
    conn = http.client.HTTPConnection("127.0.0.1", self.server.server_address[1], timeout=10)
    try:
      if body is not None and not isinstance(body, bytes):
        body = json.dumps(body).encode()
      conn.request(method, path, body=body, headers={"Content-Type": "application/json"} if body is not None else {})
      resp = conn.getresponse()
      return resp.status, resp.read()
    finally:
      conn.close()

  def outside(self, name):
    """A key that leads from the params folder to `name` in the folder two above it, as `../../continue.sh` does on a device."""
    return os.path.relpath(self.tmp / name, self.params_dir)

  def eventually(self, check):
    """The portal writes with Params' non-blocking put, which lands on disk a moment after the answer."""
    deadline = time.monotonic() + 5
    while not check() and time.monotonic() < deadline:
      time.sleep(0.01)
    return check()

  def files_outside_the_params_folder(self):
    return sorted(str(p.relative_to(self.tmp)) for p in self.tmp.rglob("*")
                  if p.is_file() and not p.is_relative_to(self.tmp / "params"))

  # A key that is a path is refused, and nothing is written outside

  def test_set_with_a_dotdot_key_is_refused(self):
    status, body = self.request("POST", "/api/params/set", {"key": self.outside("written.sh"), "value": "#!/bin/sh\necho x\n"})
    self.assertFalse((self.tmp / "written.sh").exists(), "the network wrote a file two folders above the params folder")
    self.assertEqual(status, 400, body)

  def test_set_with_an_absolute_key_is_refused(self):
    status, body = self.request("POST", "/api/params/set", {"key": str(self.tmp / "written-absolute.sh"), "value": "x"})
    self.assertFalse((self.tmp / "written-absolute.sh").exists(), "the network wrote a file at an absolute path")
    self.assertEqual(status, 400, body)

  def test_set_does_not_overwrite_a_file_outside(self):
    status, body = self.request("POST", "/api/params/set", {"key": self.outside("existing.json"), "value": "overwritten"})
    self.assertEqual(self.existing.read_bytes(), OUTSIDE, "the network replaced a file outside the params folder")
    self.assertEqual(status, 400, body)

  def test_set_with_an_escaped_key_is_refused(self):
    # JSON's own escapes: the handler's json.loads turns this key into ../../written-escaped
    key = "".join(f"\\u{ord(c):04x}" for c in self.outside("written-escaped"))
    status, body = self.request("POST", "/api/params/set", f'{{"key": "{key}", "value": "x"}}'.encode())
    self.assertFalse((self.tmp / "written-escaped").exists(), "the network wrote a file through an escaped key")
    self.assertEqual(status, 400, body)

  def test_panel_command_set_param_with_a_dotdot_key_is_refused(self):
    status, body = self.request("POST", "/api/panel-command",
                                {"action": "set_param", "param": self.outside("written-by-panel"), "value": "x"})
    self.assertFalse((self.tmp / "written-by-panel").exists(), "the network wrote a file through the panel command")
    self.assertEqual(status, 400, body)

  def test_get_and_remove_refuse_a_key_that_is_a_path(self):
    for path in ("/api/params/get/../../existing.json", "/api/params/get//" + str(self.existing), "/api/params/get/..%2F..%2Fexisting.json"):
      with self.subTest(path=path):
        status, body = self.request("GET", path)
        self.assertEqual(status, 400, body)
    status, body = self.request("POST", "/api/panel-command", {"action": "remove_params", "params": [self.outside("existing.json")]})
    self.assertEqual(status, 400, body)
    self.assertEqual(self.existing.read_bytes(), OUTSIDE)

  def test_keys_that_are_not_one_plain_name(self):
    # the rule itself (new, so not a fail-first test); every absolute key here is inside the temporary folder
    for key in ("..", ".", "", "a/b", "a\\b", str(self.tmp / "abs"), "IsMetric\x00", "IsMetric\n", "Is Metric", "ÌsMetric", None, 7, ["IsMetric"]):
      with self.subTest(key=key):
        self.assertFalse(params_manager.is_param_name(key))
        self.assertFalse(params_manager.write_param_direct(key, "x")[0])  # ty: ignore[invalid-argument-type]  # what a bad request carries
    self.assertEqual(self.files_outside_the_params_folder(), ["existing.json"])

  # What the portal is for, still done

  def test_a_normal_key_is_still_set_read_and_removed(self):
    status, body = self.request("POST", "/api/params/set", {"key": "IsMetric", "value": True})
    self.assertEqual(status, 200, body)
    self.assertTrue(self.eventually(lambda: self.params.get_bool("IsMetric")))
    status, body = self.request("GET", "/api/params/get/IsMetric")
    self.assertEqual(status, 200, body)
    self.assertIs(json.loads(body)["value"], True)

    status, body = self.request("POST", "/api/panel-command", {"action": "set_param", "param": "IsMetric", "value": False})
    self.assertEqual(status, 200, body)
    self.assertTrue(self.eventually(lambda: not self.params.get_bool("IsMetric")))

    status, body = self.request("POST", "/api/panel-command", {"action": "remove_params", "params": ["IsMetric"]})
    self.assertEqual(status, 200, body)
    self.assertEqual(json.loads(body)["removed"], ["IsMetric"])
    self.assertTrue(self.eventually(lambda: not (self.params_dir / "IsMetric").exists()))

  def test_an_unknown_plain_name_is_still_written_inside_the_params_folder(self):
    # the portal's fallback for a name the compiled library does not know, kept as it was
    status, body = self.request("POST", "/api/params/set", {"key": "NoSuchParamOfOurs", "value": "x"})
    self.assertEqual(status, 200, body)
    self.assertEqual((self.params_dir / "NoSuchParamOfOurs").read_bytes(), b"x")
    self.assertEqual(self.files_outside_the_params_folder(), ["existing.json"])


# bp-dev's unit tests (#406, #417), beside the end-to-end ones above
class TestPortalParamKeys(unittest.TestCase):
  def test_names(self):
    for name in ("IsMetric", "Custom_Param_1", "NoSuchParamOfOurs"):
      with self.subTest(name=name):
        self.assertTrue(params_manager.is_param_name(name))
    for name in ("", "white space", "name!", "name\n", None, 42):
      with self.subTest(name=name):
        self.assertFalse(params_manager.is_param_name(name))

  def test_registered_param(self):
    with tempfile.TemporaryDirectory() as storage:
      params = Params(storage)
      self.assertTrue(params_manager.set_param_value("IsMetric", True, params)["success"])
      deadline = time.monotonic() + 2
      while time.monotonic() < deadline and not params.get_bool("IsMetric"):
        time.sleep(0.01)
      self.assertTrue(params.get_bool("IsMetric"))

  def test_unregistered_param(self):
    with tempfile.TemporaryDirectory() as storage, mock.patch.object(params_manager, "PARAMS_DIR", storage):
      self.assertEqual(params_manager.write_param_direct("NoSuchParamOfOurs", "value"), (True, None))
      self.assertEqual((Path(storage) / "NoSuchParamOfOurs").read_text(), "value")

  def test_invalid_name_does_not_touch_storage(self):
    with tempfile.TemporaryDirectory() as storage, mock.patch.object(params_manager, "PARAMS_DIR", storage):
      ok, _ = params_manager.write_param_direct("white space", "value")
      self.assertFalse(ok)
      self.assertEqual(list(Path(storage).iterdir()), [])

if __name__ == "__main__":
  unittest.main()
