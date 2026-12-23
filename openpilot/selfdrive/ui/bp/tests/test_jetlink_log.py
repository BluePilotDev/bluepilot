"""
The Big Model log view's reader (lib/jetlink_log.py): which swaglog records are JetLink's, and which files and lines
read_lines() keeps. The drawing is in layouts/settings/big_model_log.py and is checked on the device.
"""
import json
import os
import re
import tempfile
import unittest

from openpilot.selfdrive.ui.bp.lib import jetlink_log


def record(msg, level='WARNING', module='jetlink.owner', created=1_700_000_000.0, **extra) -> str:
  return json.dumps({'created': created, 'levelname': level, 'module': module, 'msg': msg, 'ctx': {'daemon': 'manager'},
                     **extra})


def formatted(raw: str) -> str:
  text = jetlink_log.format_record(raw)
  if text is None:
    raise AssertionError(f"not kept: {raw[:120]}")
  return text


class TestFormatRecord(unittest.TestCase):
  def test_keeps_jetlink_records_with_level_and_time(self):
    text = formatted(record("jetlink: provisioning failed", level='ERROR'))
    self.assertTrue(" ERROR jetlink: provisioning failed" in text)
    self.assertTrue(re.match(r"^\d{2}:\d{2}:\d{2} ", text))

  def test_skips_other_daemons_and_garbage(self):
    self.assertIsNone(jetlink_log.format_record(record("controls started", module='controlsd')))
    self.assertIsNone(jetlink_log.format_record("not json, but mentions jetlink"))
    self.assertIsNone(jetlink_log.format_record(json.dumps(["jetlink", 1])))
    self.assertIsNone(jetlink_log.format_record(""))

  def test_message_that_is_not_text_is_dumped(self):
    text = formatted(record({'jetlink': 'state'}))
    self.assertTrue('{"jetlink": "state"}' in text)

  def test_traceback_is_kept_under_the_line(self):
    text = formatted(record("jetlink: provisioning failed", exc_info="Traceback (most recent call last):\n  boom\n"))
    self.assertEqual(text.splitlines()[-2:], ["Traceback (most recent call last):", "  boom"])

  def test_reads_swaglog_type_suffixed_keys(self):
    # the shape the device writes: the message under "msg$s", the traceback under "exc_info"
    exc = ('Traceback (most recent call last):\n  File "provision.py", line 298\n'
           + 'jetlink.registry.index.RegistryError: the model index does not know x')
    raw = json.dumps({'created': 1_700_000_000.0, 'level': 'ERROR', 'levelnum': 40, 'module': 'provision',
                      'msg$s': 'jetlink: provisioning failed', 'exc_info': exc})
    text = formatted(raw)
    self.assertTrue(" ERROR jetlink: provisioning failed" in text)
    self.assertTrue(text.endswith("RegistryError: the model index does not know x"))

  def test_level_defaults_and_time_missing(self):
    data = json.dumps({'msg': 'jetlink: link not ready'})
    self.assertTrue(re.match(r"^--:--:-- INFO jetlink: link not ready$", formatted(data)))


class TestReadLines(unittest.TestCase):
  def setUp(self):
    self._dir = tempfile.TemporaryDirectory()
    self.root = self._dir.name

  def tearDown(self):
    self._dir.cleanup()

  def write(self, name, lines):
    with open(os.path.join(self.root, name), 'w', encoding='utf-8') as fh:
      fh.write("\n".join(lines) + "\n")

  def test_reads_newest_files_only_and_keeps_order(self):
    self.write("swaglog.0000000001", [record("jetlink: old one")])
    self.write("swaglog.0000000002", [record("jetlink: second")])
    self.write("swaglog.0000000003", [record("jetlink: third"), record("controls ok", module="controlsd")])
    lines, note = jetlink_log.read_lines(self.root, files=2, keep=10)
    self.assertEqual(note, "")
    self.assertEqual([line.split(" ", 2)[2] for line in lines], ["jetlink: second", "jetlink: third"])

  def test_keeps_only_the_newest_lines(self):
    self.write("swaglog.0000000001", [record(f"jetlink: {i}") for i in range(5)])
    lines, _ = jetlink_log.read_lines(self.root, files=4, keep=2)
    self.assertEqual([line.split(" ", 2)[2] for line in lines], ["jetlink: 3", "jetlink: 4"])

  def test_ignores_files_that_are_not_swaglog(self):
    self.write("jetlink-owner.log", [record("jetlink: owner's own file")])
    self.write("swaglog.0000000001", [])
    lines, note = jetlink_log.read_lines(self.root)
    self.assertEqual((lines, note), ([], jetlink_log.EMPTY))

  def test_missing_folder_says_so(self):
    lines, note = jetlink_log.read_lines(os.path.join(self.root, "nope"))
    self.assertEqual((lines, note), ([], jetlink_log.MISSING))


if __name__ == "__main__":
  unittest.main()
