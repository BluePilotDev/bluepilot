"""Non-blocking params writes are never lost, and freeing a Params object after them never aborts (#743).

Upstream's Params::putNonBlocking started a writer thread only when the last one had finished; a write that landed
after the writer's last look at the queue but before the thread ended was never saved, and ~Params() then aborted the
process on assert(queue.empty()). An abort kills the process, so the loop runs in child processes, several at once:
the race is timing-dependent and independent children make a miss on the old code very unlikely.
"""
import subprocess
import sys
import unittest

from openpilot.common.basedir import BASEDIR

CHILDREN = 4
ITERATIONS = 500

LOOP = f"""
import random, time
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix

with OpenpilotPrefix():
  for _ in range({ITERATIONS}):
    p = Params()
    p.put_bool("IsMetric", True)
    time.sleep(random.random() * 0.0015)
    p.put_bool("IsMetric", False)
    del p
  if Params().get_bool("IsMetric"):
    raise SystemExit("the last write was lost")
"""


class TestParamsNonBlocking(unittest.TestCase):
  def test_two_writes_then_free(self):
    children = [subprocess.Popen([sys.executable, "-c", LOOP], cwd=BASEDIR, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
                for _ in range(CHILDREN)]
    try:
      errors = [child.communicate(timeout=120)[1] for child in children]
    finally:
      for child in children:
        child.kill()
    for child, stderr in zip(children, errors, strict=True):
      self.assertEqual(child.returncode, 0, stderr[-2000:])


if __name__ == "__main__":
  unittest.main()
