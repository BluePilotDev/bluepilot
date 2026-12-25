"""The submodule pin check (.github/bp_pin_check.py, #520), with the GitHub API stubbed and a throwaway git repo."""
import contextlib
import importlib
import io
import os
import subprocess
import sys
import tempfile
import unittest
import urllib.error
from email.message import Message
from pathlib import Path
from unittest import mock

with mock.patch.object(sys, "path", [str(Path(__file__).resolve().parents[2] / ".github"), *sys.path]):
  pin_check = importlib.import_module("bp_pin_check")

ODBC_PIN = "1234567890abcdef1234567890abcdef12345678"
LIB_PIN = "abcdef1234567890abcdef1234567890abcdef12"
PANDA_PIN = "fedcba0987654321fedcba0987654321fedcba09"
JETLINK_PIN = "0fedcba987654321fedcba0987654321fedcba09"
FIX = "merge the car code / library PR first, then move the pin to its merge commit"
PANDA_FIX = "merge the panda PR into bp-panda first, then move the pin to its merge commit"
JETLINK_FIX = "merge the JetLink PR into bp-jetlink first, then move the pin to its merge commit"
ODBC_COMPARE = f"repos/BluePilotDev/opendbc/compare/bp-full...{ODBC_PIN}"
LIB_LOOKUP = f"repos/BluePilotDev/opendbc/contents/opendbc/bluepilot_lateral?ref={ODBC_PIN}"
LIB_COMPARE = f"repos/BluePilotDev/bluepilot-lateral/compare/main...{LIB_PIN}"
PANDA_COMPARE = f"repos/BluePilotDev/bluepilot-panda/compare/bp-panda...{PANDA_PIN}"
JETLINK_COMPARE = f"repos/BluePilotDev/jetlink/compare/bp-jetlink...{JETLINK_PIN}"
GIT_ENV = {"GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@t", "GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@t"}


def fake_api(answers):
  """Stand-in for the HTTP layer: each path maps to its JSON answer, or to an exception to raise."""
  def api(path):
    answer = answers[path]
    if isinstance(answer, Exception):
      raise answer
    return answer
  return mock.patch.object(pin_check, "api", side_effect=api)


def answers(odbc="behind", lib="identical", lookup=None, panda="behind", jetlink="behind"):
  return {ODBC_COMPARE: {"status": odbc}, LIB_COMPARE: {"status": lib},
          LIB_LOOKUP: {"type": "submodule", "sha": LIB_PIN} if lookup is None else lookup,
          PANDA_COMPARE: panda if isinstance(panda, Exception) else {"status": panda},
          JETLINK_COMPARE: jetlink if isinstance(jetlink, Exception) else {"status": jetlink}}


class TestCheck(unittest.TestCase):
  def test_behind_or_identical_passes(self):
    for status in ("behind", "identical"):
      with fake_api(answers(odbc=status)):
        self.assertIsNone(pin_check.check("opendbc_repo", ODBC_PIN, "BluePilotDev/opendbc", "bp-full"))

  def test_ahead_or_diverged_fails_naming_pin_branch_status_and_fix(self):
    for status in ("ahead", "diverged"):
      with fake_api(answers(odbc=status)):
        message = pin_check.check("opendbc_repo", ODBC_PIN, "BluePilotDev/opendbc", "bp-full")
      self.assertEqual(message, f"opendbc_repo pin 123456789 is not on BluePilotDev/opendbc bp-full (compare status: {status}): {FIX}")

  def test_api_failure_or_unexpected_json_fails(self):
    for answer in (urllib.error.HTTPError("u", 404, "Not Found", Message(), None), urllib.error.URLError("no route"),
                   TimeoutError(), {}, [], {"status": None}):
      with mock.patch.object(pin_check, "api", side_effect=[answer] if not isinstance(answer, Exception) else answer):
        message = pin_check.check("opendbc_repo", ODBC_PIN, "BluePilotDev/opendbc", "bp-full")
      self.assertRegex(str(message), rf"^opendbc_repo pin 123456789 is not on BluePilotDev/opendbc bp-full \(compare status: .+\): {FIX}$")

  def test_the_fix_hint_is_per_pin(self):
    with fake_api(answers(panda="diverged")):
      message = pin_check.check("panda", PANDA_PIN, "BluePilotDev/bluepilot-panda", "bp-panda", PANDA_FIX)
    self.assertEqual(message, f"panda pin fedcba098 is not on BluePilotDev/bluepilot-panda bp-panda (compare status: diverged): {PANDA_FIX}")


class TestLibraryPin(unittest.TestCase):
  def test_reads_the_nested_pointer_from_the_pinned_opendbc_commit(self):
    with fake_api(answers()):
      self.assertEqual(pin_check.library_pin(ODBC_PIN), LIB_PIN)

  def test_a_missing_or_odd_answer_raises(self):
    for lookup in ({"type": "file", "sha": LIB_PIN}, {}, urllib.error.URLError("no route")):
      with fake_api(answers(lookup=lookup)), self.assertRaises((ValueError, urllib.error.URLError)):
        pin_check.library_pin(ODBC_PIN)


class TestMain(unittest.TestCase):
  """main() reads opendbc_repo, panda and jetlink_repo from a commit's tree, so no submodule has to be checked out."""
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.repo = tmp.name
    for args in (("init", "-q"), ("update-index", "--add", "--cacheinfo", f"160000,{ODBC_PIN},opendbc_repo"),
                 ("update-index", "--add", "--cacheinfo", f"160000,{PANDA_PIN},panda"),
                 ("update-index", "--add", "--cacheinfo", f"160000,{JETLINK_PIN},jetlink_repo"), ("commit", "-q", "-m", "pin")):
      subprocess.run(["git", "-c", "commit.gpgsign=false", *args], cwd=self.repo, check=True, capture_output=True, env={**os.environ, **GIT_ENV})

  def run_main(self, argv, api_answers):
    out = io.StringIO()
    with fake_api(api_answers), contextlib.redirect_stdout(out), contextlib.chdir(self.repo):
      code = pin_check.main(argv)
    return code, out.getvalue().splitlines()

  def test_every_pin_on_its_branch_passes(self):
    code, out = self.run_main([], answers())
    self.assertEqual(code, 0)
    self.assertEqual(out, ["ok: opendbc_repo pin 123456789 is on BluePilotDev/opendbc bp-full",
                           "ok: library pin abcdef123 is on BluePilotDev/bluepilot-lateral main",
                           "ok: panda pin fedcba098 is on BluePilotDev/bluepilot-panda bp-panda",
                           "ok: jetlink_repo pin 0fedcba98 is on BluePilotDev/jetlink bp-jetlink"])

  def test_each_pin_off_its_branch_fails_with_an_error(self):
    code, out = self.run_main([], answers(odbc="ahead", lib="diverged"))
    self.assertEqual(code, 1)
    self.assertEqual(out, [f"::error file=opendbc_repo::opendbc_repo pin 123456789 is not on BluePilotDev/opendbc bp-full (compare status: ahead): {FIX}",
                           "::error file=opendbc_repo::library pin abcdef123 is not on BluePilotDev/bluepilot-lateral main " +
                           f"(compare status: diverged): {FIX}",
                           "ok: panda pin fedcba098 is on BluePilotDev/bluepilot-panda bp-panda",
                           "ok: jetlink_repo pin 0fedcba98 is on BluePilotDev/jetlink bp-jetlink"])

  def test_a_panda_pin_off_bp_panda_fails_on_its_own(self):
    for panda in ("ahead", urllib.error.URLError("no route")):
      code, out = self.run_main([], answers(panda=panda))
      self.assertEqual(code, 1)
      self.assertEqual(out[:2], ["ok: opendbc_repo pin 123456789 is on BluePilotDev/opendbc bp-full",
                                 "ok: library pin abcdef123 is on BluePilotDev/bluepilot-lateral main"])
      self.assertRegex(out[2], r"^::error file=panda::panda pin fedcba098 is not on BluePilotDev/bluepilot-panda bp-panda " +
                       rf"\(compare status: .+\): {PANDA_FIX}$")

  def test_a_jetlink_pin_off_bp_jetlink_fails_on_its_own(self):
    for jetlink in ("ahead", "diverged", urllib.error.URLError("no route")):
      code, out = self.run_main([], answers(jetlink=jetlink))
      self.assertEqual(code, 1)
      self.assertEqual(out[:3], ["ok: opendbc_repo pin 123456789 is on BluePilotDev/opendbc bp-full",
                                 "ok: library pin abcdef123 is on BluePilotDev/bluepilot-lateral main",
                                 "ok: panda pin fedcba098 is on BluePilotDev/bluepilot-panda bp-panda"])
      self.assertRegex(out[3], r"^::error file=jetlink_repo::jetlink_repo pin 0fedcba98 is not on BluePilotDev/jetlink bp-jetlink " +
                       rf"\(compare status: .+\): {JETLINK_FIX}$")

  def test_an_unreadable_library_pointer_fails(self):
    code, out = self.run_main([], answers(lookup=urllib.error.URLError("no route")))
    self.assertEqual(code, 1)
    self.assertEqual(out[0], "ok: opendbc_repo pin 123456789 is on BluePilotDev/opendbc bp-full")
    self.assertRegex(out[1], rf"^::error file=opendbc_repo::library pin in BluePilotDev/opendbc 123456789 could not be read \(.+\): {FIX}$")


if __name__ == "__main__":
  unittest.main()
