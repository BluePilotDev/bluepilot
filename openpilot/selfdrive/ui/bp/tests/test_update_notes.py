"""The update view's notes (openpilot/selfdrive/ui/bp/lib/update_notes.py), read from a new build against the installed one."""
import json
import os
import tempfile
import unittest

from openpilot.common.markdown import parse_markdown
from openpilot.selfdrive.ui.bp.lib import update_notes as un

SP_NEW = """sunnypilot Version 2026.003.000 (2026-12-01)
========================
* What's Changed (sunnypilot/sunnypilot)
  * ui: faster settings by @dev in https://github.com/sunnypilot/sunnypilot/pull/1900
* New Contributors (sunnypilot/sunnypilot)
  * @new made their first contribution in https://github.com/sunnypilot/sunnypilot/pull/1901
* Full Changelog: https://github.com/sunnypilot/sunnypilot/compare/a...b
************************
* Synced with commaai's openpilot (v0.11.3)
* Autospeed

"""
SP_OLD = """sunnypilot Version 2026.002.000 (2026-06-28)
========================
* What's Changed (sunnypilot/sunnypilot)
  * ui: update gates by @a in https://github.com/sunnypilot/sunnypilot/pull/1830

"""
OP = """Version 0.11.3 (2026-XX-XX)
========================
* Autospeed
  * On supported cars
    * stopping at red lights
* Always-on sleep detection

Version 0.11.2 (2026-10-14)
=======================
* New driving model
"""
CHANGES = {"versions": {
  "8.1.0": {"changes": ["Future"]},
  "8.0.2": {"agnos_version": "21.0", "changes": ["Two"], "fixes": ["Fix|C3X|C4"]},
  "8.0.1": {"changes": ["One"], "known_issues": ["Slow start"]},
  "8.0.0": {"changes": ["Zero"]},
  "dev": {"changes": ["not a version"]},
}}


def write(root: str, files: dict[str, str]) -> None:
  os.makedirs(root, exist_ok=True)
  for name, text in files.items():
    with open(os.path.join(root, name), "w") as f:
      f.write(text)


class TestUpdateNotes(unittest.TestCase):
  def test_version_key(self):
    self.assertEqual(un.version_key("8.0.1"), (8, 0, 1))
    self.assertEqual(un.version_key("2026.002.000"), (2026, 2, 0))
    self.assertIsNone(un.version_key("dev"))
    self.assertEqual(un.version_key("v8.0.10"), (8, 0, 10))

  def test_bp_releases_between_installed_and_new(self):
    rels = un.bp_releases(CHANGES, "8.0.0", "8.0.2")
    self.assertEqual([r.version for r in rels], ["8.0.2", "8.0.1"])  # newest first; 8.1.0 is past the new build
    self.assertEqual(rels[0].agnos, "21.0")
    fix = next(s for s in rels[0].sections if s.tone == un.FIX)
    self.assertEqual(fix.items[0], un.Item("Fix", tags=("C3X", "C4")))
    self.assertEqual([s.title for s in rels[1].sections], ["New and changed", "Known issues"])

  def test_bp_same_version_is_marked_installed(self):
    rels = un.bp_releases(CHANGES, "8.0.2", "8.0.2")
    self.assertEqual(len(rels), 1)
    self.assertTrue(rels[0].installed)

  def test_bp_no_entry(self):
    self.assertEqual(un.bp_releases(CHANGES, "9.0.0", "9.0.1"), ())
    self.assertEqual(un.bp_releases({}, "8.0.0", "8.0.1"), ())

  def test_changelog_entry_cleaned(self):
    item = un.clean_entry("ui: fix x by @a-b in https://github.com/o/r/pull/12")
    self.assertEqual((item.text, item.meta), ("ui: fix x", "#12 @a-b"))
    item = un.clean_entry("@new made their first contribution in https://github.com/o/r/pull/3")
    self.assertEqual((item.text, item.meta), ("@new made their first contribution", "#3"))

  def test_parse_sunnypilot_changelog(self):
    rel = un.parse_changelog(SP_NEW, "sunnypilot")[0]
    self.assertEqual((rel.version, rel.date), ("2026.003.000", "2026-12-01"))
    titles = [s.title for s in rel.sections]
    self.assertEqual(titles, ["What's Changed (sunnypilot/sunnypilot)", "New Contributors (sunnypilot/sunnypilot)", "Highlights"])
    self.assertEqual(rel.sections[1].tone, un.INFO)
    self.assertEqual([i.text for i in rel.sections[2].items], ["Synced with commaai's openpilot (v0.11.3)", "Autospeed"])

  def test_parse_openpilot_releases(self):
    rels = un.parse_changelog(OP, "openpilot")
    self.assertEqual([r.version for r in rels], ["0.11.3", "0.11.2"])
    self.assertEqual(rels[0].date, "")  # 2026-XX-XX: unreleased
    autospeed = rels[0].sections[0]
    self.assertEqual([(i.text, i.depth) for i in autospeed.items], [("On supported cars", 0), ("stopping at red lights", 1)])

  def test_newer_releases(self):
    new = un.parse_changelog(SP_NEW + SP_OLD, "sunnypilot")
    old = un.parse_changelog(SP_OLD, "sunnypilot")
    self.assertEqual([r.version for r in un.newer_releases(new, old)], ["2026.003.000"])
    same = un.newer_releases(old, old)
    self.assertEqual([(r.version, r.installed) for r in same], [("2026.002.000", True)])
    self.assertEqual(un.newer_releases([], old), ())

  def test_load(self):
    with tempfile.TemporaryDirectory() as tmp:
      new, cur = os.path.join(tmp, "new"), os.path.join(tmp, "cur")
      write(new, {"BPVERSION": "8.0.2\n", "BP_CHANGES.json": json.dumps(CHANGES), "CHANGELOG.md": SP_NEW + SP_OLD,
                  "RELEASES.md": OP, "launch_env.sh": 'export AGNOS_VERSION="21.0"\n'})
      write(cur, {"BPVERSION": "8.0.0\n", "CHANGELOG.md": SP_OLD, "RELEASES.md": OP})
      n = un.load(new, cur, "", "20.6")
      self.assertEqual((n.bp_from, n.bp_to, n.agnos_from, n.agnos_to), ("8.0.0", "8.0.2", "20.6", "21.0"))
      self.assertEqual([r.version for r in n.bp], ["8.0.2", "8.0.1"])
      self.assertEqual([(r.version, r.installed) for r in n.sp], [("2026.003.000", False)])
      self.assertEqual([(r.version, r.installed) for r in n.op], [("0.11.3", True)])
      self.assertTrue(n.op[0].sections)  # the release that runs now still has its notes
      self.assertEqual(n.commits, ())  # not a git repo
      self.assertEqual(un.load(new, cur, "", "21.0").agnos_to, "")  # already running it
      self.assertEqual(un.load(new, cur, "", "").agnos_to, "")      # unknown: no flash claimed

  def test_read_installed_release_uses_the_exact_version(self):
    with tempfile.TemporaryDirectory() as root:
      self.assertIsNone(un.read_bp_release(root, "8.0.2"))
      write(root, {"BP_CHANGES.json": json.dumps(CHANGES)})
      release = un.read_bp_release(root, "8.0.2")
      self.assertIsNotNone(release)
      assert release is not None
      self.assertEqual((release.version, release.agnos), ("8.0.2", "21.0"))
      self.assertEqual(release.sections[0].items[0].text, "Two")
      self.assertIsNone(un.read_bp_release(root, "8.0.9"))

  def test_load_missing_build_uses_updateds_notes(self):
    stock = parse_markdown(SP_NEW.split("\n\n", 1)[0])  # what updated puts in UpdaterNewReleaseNotes
    n = un.load("/nonexistent/finalized", "/nonexistent/cur", "abc", "20.6", stock)
    self.assertEqual((n.bp, n.op, n.commits, n.bp_to), ((), (), (), ""))
    self.assertEqual(n.sp, tuple(un.parse_changelog(SP_NEW, "sunnypilot")))

  def test_stock_notes_read_as_the_changelog(self):
    for text in (SP_NEW, SP_OLD, OP):
      with self.subTest(text=text[:30]):
        source = "openpilot" if text is OP else "sunnypilot"
        first = text.split("\n\n")[0]
        self.assertEqual(un.stock_release(parse_markdown(first), source), tuple(un.parse_changelog(first, source)[:1]))

  def test_stock_notes_without_a_version(self):
    rel = un.stock_release("<ul><li>one</li><li>two &amp; three</li></ul>")[0]
    self.assertEqual([i.text for i in rel.sections[0].items], ["one", "two & three"])
    self.assertEqual(un.stock_release(""), ())


if __name__ == "__main__":
  unittest.main()
