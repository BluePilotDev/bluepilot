import time
import unittest
from unittest.mock import patch

from openpilot.bluepilot.system import software_history as sh
from openpilot.selfdrive.ui.bp.lib import history_reader as hr

A, B, C = "a" * 40, "b" * 40, "c" * 40


def snapshot(total=120, rollback=None, job=None, detached=False):
  def page(base=None, device=None, offset=0, limit=hr.PAGE):
    commits = [{"commit": f"{i:040x}", "date": 1_765_900_000 - 3600 * i, "subject": f"commit {i}", "merge": False,
                "submodules": [], "running": i == 0, "previous": False} for i in range(offset, min(total, offset + limit))]
    return {"revision": 1, "branch": "bp-8.0-tony-dev", "running": {"commit": A, "detached": detached}, "tip": A,
            "offset": offset, "limit": limit, "total": total, "commits": commits, "rollback": rollback, "job": job,
            "updatesDisabled": bool(rollback), "actions": {"refresh": None, "checkout": None, "return": None}}
  return page


class TestHistoryReader(unittest.TestCase):
  def read(self, reader):
    reader.poll()
    deadline = time.monotonic() + 5
    while reader._reading and time.monotonic() < deadline:
      time.sleep(0.01)

  def test_pages_accumulate(self):
    with patch.object(hr.sh, "snapshot", side_effect=snapshot()):
      reader = hr.HistoryReader()
      self.read(reader)
      self.assertEqual(len(reader.commits), hr.PAGE)
      reader.more()
      self.read(reader)
      self.assertEqual(len(reader.commits), 2 * hr.PAGE)
      reader.more()
      self.read(reader)
      self.assertEqual(len(reader.commits), 120)
      want = reader._want
      reader.more()  # nothing older: no change
      self.assertEqual(reader._want, want)

  def test_a_broken_checkout_keeps_the_last_listing(self):
    with patch.object(hr.sh, "snapshot", side_effect=snapshot()):
      reader = hr.HistoryReader()
      self.read(reader)
    with patch.object(hr.sh, "snapshot", side_effect=OSError("git failed")):
      reader.force()
      self.read(reader)
    self.assertEqual((len(reader.commits), reader.error), (hr.PAGE, "git failed"))

  def test_plan_reader(self):
    with patch.object(hr.sh, "plan", side_effect=sh.HistoryError("That commit needs AGNOS 12.3; this comma runs 12.4.")):
      p = hr.PlanReader(B)
      deadline = time.monotonic() + 5
      while not p.done and time.monotonic() < deadline:
        time.sleep(0.01)
    self.assertIsNone(p.plan)
    self.assertTrue("AGNOS" in p.error, p.error)


class TestWords(unittest.TestCase):
  def test_status(self):
    data = snapshot()()
    self.assertEqual(hr.status_line(data), ("aaaaaaa on bp-8.0-tony-dev.", ""))
    rolled = snapshot(rollback={"target": B, "previous": A, "started": 0, "confirmed": False, "boots": 1,
                                "updatesWereOff": False}, detached=True)()
    text, tone = hr.status_line(rolled)
    self.assertTrue("bbbbbbb" in text, text)
    self.assertTrue("waiting for its first start" in text, text)
    self.assertEqual(tone, "work")
    self.assertEqual(hr.status_line(None)[0], "Reading the history...")

  def test_job(self):
    job = {"action": sh.CHECKOUT, "state": sh.RUNNING, "phase": sh.SUBMODULES, "step": "Fetching the submodules' commits",
           "target": B, "started": 0, "finished": None, "error": ""}
    self.assertEqual(hr.job_line(job), ("Checkout: Fetching submodules. Fetching the submodules' commits", "work"))
    self.assertEqual(hr.job_line({**job, "state": sh.FAILED, "phase": sh.FAILED, "error": "Couldn't fetch panda"}),
                     ("Checkout failed: Couldn't fetch panda", "bad"))
    self.assertEqual(hr.job_line(None), ("", ""))

  def test_marks_and_days(self):
    commit = {"commit": A, "date": 1_765_900_000, "subject": "s", "merge": True, "submodules": ["panda", "opendbc_repo"],
              "running": True, "previous": False}
    self.assertEqual(hr.marks(commit), [("Running", "good"), ("Merge", ""), ("panda", "work"), ("opendbc", "work")])
    from openpilot.selfdrive.ui.bp.layouts.settings import history_dialog as hd
    commits = snapshot(total=30)()["commits"]
    kinds = [k for k, _ in hd.items(commits)]
    self.assertEqual(kinds.count("commit"), 30)
    self.assertGreaterEqual(kinds.count("day"), 2)
    self.assertEqual(kinds[0], "day")

  def test_plan_lines(self):
    plan = {"from": {"commit": A, "subject": "now", "date": 1_765_900_000},
            "to": {"commit": B, "subject": "then", "date": 1_765_600_000}, "direction": "older", "commits": 94,
            "submodules": [{"path": "opendbc_repo", "from": A, "to": ""}], "panda": "reflash",
            "pandaReason": "opendbc's safety code changes", "fetch": True, "notes": ["Updates stay off."]}
    lines = hr.plan_lines(plan)
    self.assertTrue(lines[0][0].startswith("bbbbbbb from "))
    self.assertTrue("94 commits older" in lines[1][0], lines[1][0])
    self.assertEqual(lines[2], ("The panda firmware will be reflashed (opendbc's safety code changes)", "bad"))
    self.assertEqual(lines[3], ("opendbc_repo moves aaaaaaa to -", "work"))
    self.assertEqual([t for t, _ in lines[4:]], ["Downloads what it needs first", "Updates stay off."])

  def test_comma_four_rows(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings import history_mici as hm
    commit = {"commit": A, "date": 1_765_900_000, "subject": "the subject", "merge": False, "submodules": ["panda"],
              "running": False, "previous": True}
    self.assertTrue(hm.commit_title(commit).endswith(" aaaaaaa"))
    self.assertEqual(hm.commit_value(commit), "before history, panda, the subject")


if __name__ == "__main__":
  unittest.main()
