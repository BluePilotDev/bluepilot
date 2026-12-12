from base64 import b64encode
from contextlib import closing
import hashlib
from http.client import HTTPConnection
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from bluepilot.backend import companion_web
from bluepilot.system.bluetooth.media import MediaServer

BUNDLE = b"PK\x03\x04 web bundle fixture"
SIGNATURE = b64encode(b"\x30" * 70).decode()


def ship(directory, bundle=BUNDLE, **changes):
  manifest = {"format": 1, "version": "1.2.0", "nativeApi": 1, "size": len(bundle), "sha256": hashlib.sha256(bundle).hexdigest()}
  manifest.update(changes)
  text = json.dumps(manifest, indent=1)
  (directory / "bundle.zip").write_bytes(bundle)
  (directory / "manifest.json").write_text(text)
  (directory / "manifest.sig").write_text(SIGNATURE + "\n")
  return text


class TestCompanionWeb(unittest.TestCase):
  def setUp(self):
    self.directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.object(companion_web, "WEB_DIR", self.directory))

  def test_no_bundle_shipped(self):
    self.assertIsNone(companion_web.current())
    self.assertEqual(companion_web.document(), {"manifest": None})
    self.assertEqual(companion_web.document(("http://192.168.1.21:22000", bytes(32))), {"manifest": None})

  def test_manifest_and_signature_pass_through_unchanged(self):
    text = ship(self.directory)
    # The app checks the signature over the manifest's exact bytes, so the comma must not re-encode it.
    self.assertEqual(companion_web.document(), {"manifest": text, "signature": SIGNATURE})
    self.assertEqual(companion_web.document(("http://192.168.1.21:22000", bytes(32))),
                     {"manifest": text, "signature": SIGNATURE, "address": "http://192.168.1.21:22000", "proofKey": "00" * 32})
    self.assertEqual(companion_web.document((None, None)), {"manifest": text, "signature": SIGNATURE, "address": None})

  def test_a_bundle_that_does_not_match_its_manifest_is_not_offered(self):
    for changes in ({"sha256": "0" * 64}, {"size": len(BUNDLE) + 1}, {"format": 2}, {"nativeApi": "1"}, {"version": 1},
                    {"sha256": "A" * 64}):
      with self.subTest(changes=changes):
        ship(self.directory, **changes)
        self.assertIsNone(companion_web.current())
    ship(self.directory)
    (self.directory / "manifest.sig").write_text("not base64!")
    self.assertIsNone(companion_web.current())
    ship(self.directory)
    (self.directory / "manifest.json").write_text("{")
    self.assertIsNone(companion_web.current())

  def test_a_replaced_bundle_is_checked_again(self):
    ship(self.directory)
    self.assertIsNotNone(companion_web.current())
    bundle = self.directory / "bundle.zip"
    bundle.write_bytes(BUNDLE[::-1])
    status = bundle.stat()
    os.utime(bundle, ns=(status.st_atime_ns, status.st_mtime_ns + 1_000_000))
    self.assertIsNone(companion_web.current())

  def test_media_listener_serves_the_bundle_parked_only(self):
    ship(self.directory)
    parked = MediaServer(("127.0.0.1", 0), lambda: True, 10, bytes(32))
    self.addCleanup(parked.close)
    with closing(HTTPConnection(*parked.server_address, timeout=2)) as client:
      client.request("GET", "/api/companion/web/bundle.zip")
      response = client.getresponse()
      self.assertEqual(response.status, 200)
      self.assertEqual(response.getheader("Content-Type"), "application/zip")
      self.assertEqual(response.getheader("ETag"), f'"{hashlib.sha256(BUNDLE).hexdigest()}"')
      self.assertEqual(response.read(), BUNDLE)

    driving = MediaServer(("127.0.0.1", 0), lambda: True, 10, bytes(32), screen_only=True)
    self.addCleanup(driving.close)
    ended = MediaServer(("127.0.0.1", 0), lambda: False, 10, bytes(32))
    self.addCleanup(ended.close)
    for server, status in ((driving, 404), (ended, 403)):
      with self.subTest(screen_only=server.screen_only), closing(HTTPConnection(*server.server_address, timeout=2)) as client:
        client.request("GET", "/api/companion/web/bundle.zip")
        self.assertEqual(client.getresponse().status, status)

  def test_listener_reports_a_missing_bundle(self):
    server = MediaServer(("127.0.0.1", 0), lambda: True, 10, bytes(32))
    self.addCleanup(server.close)
    with closing(HTTPConnection(*server.server_address, timeout=2)) as client:
      client.request("GET", "/api/companion/web/bundle.zip")
      self.assertEqual(client.getresponse().status, 404)


if __name__ == "__main__":
  unittest.main()
