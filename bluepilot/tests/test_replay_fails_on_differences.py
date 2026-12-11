"""Process replay fails on a difference, not only on an error.

Upstream's test_processes.py reports differences and exits 0 unless a process errored. On full BluePilot a difference
fails the step again, so a PR that changes what a car's processes put out can't go green unseen; tests.yaml lets the
step through with the replay-accepted label (continue-on-error), once the difference is traced and written in the PR.
The script is a top-level program, so the test reads its exit expression from the file and evaluates it for each case.
"""
import re
import unittest
from pathlib import Path
from types import SimpleNamespace

SCRIPT = Path(__file__).parents[2] / "openpilot/selfdrive/test/process_replay/test_processes.py"


class TestReplayFailsOnDifferences(unittest.TestCase):
  def test_what_fails_the_step(self):
    exits = re.findall(r"^\s*sys\.exit\((.*)\)$", SCRIPT.read_text(), re.M)
    self.assertTrue(exits, "test_processes.py no longer ends in sys.exit(...)")
    cases = [  # a difference, an error, writing new references -> the step fails
      (False, False, False, False),
      (True, False, False, True),   # a difference fails
      (False, True, False, True),   # an error fails, as upstream
      (True, False, True, False),   # writing new references is not a comparison
      (False, True, True, True),
    ]
    for failed, errored, update_refs, fails in cases:
      with self.subTest(failed=failed, errored=errored, update_refs=update_refs):
        code = eval(exits[-1], {"errored": errored, "failed": failed, "args": SimpleNamespace(update_refs=update_refs)})
        self.assertEqual(bool(code), fails)


if __name__ == "__main__":
  unittest.main()
