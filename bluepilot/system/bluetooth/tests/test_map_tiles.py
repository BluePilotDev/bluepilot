import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth import map_tiles, maps
from bluepilot.system.bluetooth.tests.test_maps import FakeParams


class TestMapTiles(unittest.TestCase):
  def setUp(self):
    self.parent = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.root = self.parent / "offline"
    self.enterContext(patch.object(maps, "_offline", return_value=self.root))
    self.enterContext(patch.object(maps, "_memory", return_value=FakeParams()))
    self.enterContext(patch.object(maps, "_size", None))
    self.enterContext(patch.object(maps.pairing, "parked", return_value=True))
    self.params = FakeParams({"OsmLocationName": "AU", "OsmDownloadedDate": "10"})
    self.number = 359 * 1440 + 719
    self.path = self.root / "-2/-2/-0.250000_-0.250000_0.000000_0.000000"
    self.path.parent.mkdir(parents=True)
    self.path.write_bytes(b"a" * map_tiles.BLOCK + b"b")
    self.copy = map_tiles.Copy(self.params)

  def test_only_canonical_files_and_consecutive_blocks(self):
    (self.path.parent / "notes").write_bytes(b"ignore")
    manifest = json.loads(self.copy.read(0))
    self.assertEqual(manifest["bytes"], map_tiles.BLOCK + 1)
    self.assertEqual(manifest["tiles"], 1)
    size = map_tiles.BLOCK + 1
    self.assertEqual(self.copy.read(1), map_tiles.HEADER.pack(self.number, size, 0) + b"a" * map_tiles.BLOCK)
    self.assertEqual(self.copy.read(2), map_tiles.HEADER.pack(self.number, size, size - 1) + b"b")
    self.assertEqual(self.copy.read(3), b"\x01")
    self.assertEqual(self.copy.read(4), b"")

  def test_pending_change_and_gap_stop_the_copy(self):
    self.assertTrue(self.copy.read(0))
    self.params.values["OsmDbUpdatesCheck"] = True
    self.assertEqual(self.copy.read(1), b"")
    self.assertEqual(map_tiles.Copy(self.params).read(0), b"")
    self.params.values["OsmDbUpdatesCheck"] = False
    copy = map_tiles.Copy(self.params)
    self.assertTrue(copy.read(0))
    self.assertEqual(copy.read(2), b"")
    self.assertEqual(copy.read(1), b"")

  def test_changes_at_the_end_are_not_accepted(self):
    for i in range(3):
      self.assertTrue(self.copy.read(i))
    self.path.write_bytes(b"changed")
    self.assertEqual(self.copy.read(3), b"")

  def test_file_and_parent_replacement_and_hardlinks(self):
    self.assertTrue(self.copy.read(0))
    outside = self.parent / "other"
    self.path.rename(outside)
    self.path.symlink_to(outside)
    self.assertEqual(self.copy.read(1), b"")
    self.assertEqual(map_tiles.Copy(self.params).read(0), b"")
    self.path.unlink()
    os.link(outside, self.path)
    self.assertEqual(map_tiles.Copy(self.params).read(0), b"")
    outside.unlink()
    copy = map_tiles.Copy(self.params)
    self.assertTrue(copy.read(0))
    self.path.parent.rename(outside)
    self.path.parent.symlink_to(outside)
    self.assertEqual(copy.read(1), b"")
