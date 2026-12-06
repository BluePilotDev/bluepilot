"""Validate the release notes and device tags shown by the shared Changes view."""
import json
from pathlib import Path
import unittest

from openpilot.selfdrive.ui.bp.lib.update_notes import BP_CATEGORIES, bp_release, read_bp_release
from openpilot.selfdrive.ui.bp.widgets.update_alert_bp import TAG_COLORS

ROOT = Path(__file__).resolve().parents[2]


class TestBPChanges(unittest.TestCase):
  def setUp(self):
    self.version = (ROOT / "BPVERSION").read_text().strip()
    self.versions = json.loads((ROOT / "BP_CHANGES.json").read_text(encoding="utf-8"))["versions"]

  def test_the_current_version_has_notes(self):
    release = read_bp_release(str(ROOT), self.version)
    self.assertIsNotNone(release, f"BP_CHANGES.json has no entry for BPVERSION {self.version}")
    assert release is not None
    self.assertTrue(release.sections, f"the {self.version} entry has no items")

  def test_every_entry_reads_as_the_dialog_reads_it(self):
    for version, entry in self.versions.items():
      with self.subTest(version=version):
        self.assertIsInstance(entry.get("agnos_version", ""), str)
        expected_count = 0
        for key, _, _ in BP_CATEGORIES:
          items = entry.get(key, [])
          self.assertIsInstance(items, list)
          for item in items:
            self.assertIsInstance(item, str)
          expected_count += len(items)

        release = bp_release(version, entry)
        parsed = [item for section in release.sections for item in section.items]
        self.assertEqual(len(parsed), expected_count, "release notes dropped a changelog entry")
        for item in parsed:
          self.assertTrue(item.text.strip())
          self.assertFalse(set(item.tags) - TAG_COLORS.keys())


if __name__ == "__main__":
  unittest.main()
