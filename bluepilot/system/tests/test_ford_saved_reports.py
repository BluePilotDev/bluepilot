import contextlib
import io
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from openpilot.bluepilot.system.ford_reads import ford_reads


def report_module(addr: str, codes: str | None = None, **fields) -> dict:
  module = {"addr": addr, "dids": {}, "errors": {}} | fields
  if codes is not None:
    module["dtc_raw"] = codes
  return module


class TestFordSavedReports(unittest.TestCase):
  def setUp(self):
    self.directory = Path(self.enterContext(tempfile.TemporaryDirectory()))

  def _save(self, name: str, **modules) -> Path:
    path = self.directory / f"{name}.json"
    path.write_text(json.dumps({"time": "2026-01-01T12:00:00", "modules": modules}), encoding="utf-8")
    return path

  def _summarize(self, *args: str) -> str:
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      self.assertEqual(ford_reads.main(["--out", str(self.directory), *args]), 0)
    return out.getvalue()

  def test_summary_prints_identifiers_as_built_and_fault_codes(self):
    report = self._save("after", PSCM=report_module("0x730", "ff01020308", bus=0, dids={"F188": "5445535400", "DE00": "abcd"}),
                        SCCM=report_module("0x724", errors={"session": "timeout"}))
    result = subprocess.run([sys.executable, "-m", "openpilot.bluepilot.system.ford_reads.ford_reads", "--summary", str(report)],
                            check=True, capture_output=True, text=True)
    for entry in ("read 2026-01-01T12:00:00 (after.json)", "PSCM 0x730 (bus 0)", "F188 TEST", "As-Built DE00 ABCD",
                  "P0102:03 status 08", "SCCM 0x724: NO ANSWER"):
      self.assertTrue(entry in result.stdout, result.stdout)

  def test_compare_flags_new_codes_but_preserves_existing_code_identity(self):
    self._save("before", PCM=report_module("0x7e0", "ff01020308"), ABS=report_module("0x760", "ff"))
    self._save("after", PCM=report_module("0x7e0", "ff0102030a41060708"), ABS=report_module("0x760", "ff81080901"))
    output = self._summarize("--summary", "after", "--compare", "before")
    self.assertTrue("    P0102:03 status 0A\n" in output, output)
    self.assertTrue("C0106:07 status 08  NEW" in output, output)
    self.assertTrue("B0108:09 status 01  NEW" in output, output)
    self.assertTrue("new codes since before.json: 2\n  PCM C0106:07\n  ABS B0108:09" in output, output)

  def test_compare_skips_modules_without_a_valid_baseline_reading(self):
    self._save("before", ABS=report_module("0x760", "ff01"))
    self._save("after", ABS=report_module("0x760", "ff01020308"), PCM=report_module("0x7e0", "ff01020308"))
    output = self._summarize("--summary", "after", "--compare", "before")
    self.assertEqual(output.count("not read in before.json"), 2)
    self.assertTrue("new codes since before.json: 0" in output, output)

  def test_summary_requires_an_explicit_saved_report(self):
    error = io.StringIO()
    with contextlib.redirect_stderr(error), self.assertRaises(SystemExit) as raised:
      ford_reads.main(["--compare", "before"])
    self.assertEqual(raised.exception.code, 2)
    self.assertTrue("--summary" in error.getvalue(), error.getvalue())

  def test_summary_rejects_status_file(self):
    status = self.directory / "last.json"
    status.write_text('{"message":"Saved."}', encoding="utf-8")
    error = io.StringIO()
    with contextlib.redirect_stderr(error), self.assertRaises(SystemExit) as raised:
      ford_reads.main(["--summary", str(status)])
    self.assertEqual(raised.exception.code, 2)
    self.assertTrue("expected a saved Ford module report" in error.getvalue(), error.getvalue())
