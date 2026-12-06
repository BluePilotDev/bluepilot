"""BP_CHANGES.json has notes for the version in BPVERSION.

The Recent Changes dialog (bluepilot/ui/widgets/recent_changes.py) opens after every update and shows the entry for
BPVERSION; with no entry it opens empty, as 7.0.0 did.
"""
import json
from pathlib import Path
import unittest

from bluepilot.ui.widgets.recent_changes import CATEGORIES, DEVICE_BADGE_COLORS, _parse_item_tags

ROOT = Path(__file__).resolve().parents[2]


class TestBPChanges(unittest.TestCase):
  def setUp(self):
    self.version = (ROOT / "BPVERSION").read_text().strip()
    self.versions = json.loads((ROOT / "BP_CHANGES.json").read_text(encoding="utf-8"))["versions"]

  def test_the_current_version_has_notes(self):
    entry = self.versions.get(self.version)
    self.assertIsNotNone(entry, f"BP_CHANGES.json has no entry for BPVERSION {self.version}")
    self.assertTrue(any(entry.get(key) for key, _, _ in CATEGORIES), f"the {self.version} entry has no items")

  def test_every_entry_reads_as_the_dialog_reads_it(self):
    keys = {key for key, _, _ in CATEGORIES}
    for version, entry in self.versions.items():
      with self.subTest(version=version):
        self.assertIsInstance(entry.get("agnos_version", ""), str)
        for key in keys & entry.keys():
          self.assertIsInstance(entry[key], list)
          for item in entry[key]:
            self.assertIsInstance(item, str)
            text, tags = _parse_item_tags(item)
            self.assertTrue(text.strip())
            self.assertFalse(set(tags) - DEVICE_BADGE_COLORS.keys())


if __name__ == "__main__":
  unittest.main()
