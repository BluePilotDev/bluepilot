"""Directory and client-address policy for the Portal request handler."""
import tempfile
import unittest
from pathlib import Path

from bluepilot.backend.bp_portal import is_local_client, path_inside


class TestPortalPaths(unittest.TestCase):
  def test_containment_resolves_paths(self):
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp).resolve()
      public = root / "public"
      public.mkdir()
      index = public / "index.html"
      index.touch()
      separate = root / "public-other"
      separate.mkdir()
      (public / "asset.html").symlink_to(index)
      (public / "other").symlink_to(separate, target_is_directory=True)

      self.assertEqual(path_inside(public, "asset.html"), index)
      self.assertEqual(path_inside(public, index), index)
      self.assertIsNone(path_inside(public, separate))
      self.assertIsNone(path_inside(public, "other"))

  def test_only_loopback_addresses_are_local(self):
    for host, expected in (("127.0.0.1", True), ("::1", True), ("192.0.2.1", False), ("invalid", False)):
      with self.subTest(host=host):
        self.assertEqual(is_local_client(host), expected)
