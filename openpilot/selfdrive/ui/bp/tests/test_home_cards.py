"""What the comma 3X home's Software card shows (home_cards: pure, no window); Drive Stats: test_drive_stats."""
import datetime
import unittest

from openpilot.selfdrive.ui.bp.lib import home_cards as hc


class TestSoftwareView(unittest.TestCase):
  DESC = "8.0 / bp-8.0-tony-dev / bc11453 / Dec 05"
  CHECKED = datetime.datetime(2026, 12, 5, 12, 0)

  def view(self, waiting=False, **kw):
    kw.setdefault("last_update", self.CHECKED)
    return hc.software_view(hc.UpdaterParams(current_description=self.DESC, target_branch="bp-8.0-tony-dev", **kw),
                            "12 minutes ago", waiting)

  def facts(self, v):
    return {f.label: f.value for f in v.facts}

  def test_up_to_date(self):
    v = self.view()
    self.assertEqual((v.status, v.tone, v.action, v.action_enabled), ("Up to date", hc.GOOD, hc.CHECK, True))
    self.assertEqual(self.facts(v), {"Branch": "bp-8.0-tony-dev", "Installed": "8.0, bc11453, Dec 05",
                                     "Checked": "12 minutes ago"})

  def test_a_press_waits_for_updated(self):
    v = self.view(waiting=True)
    self.assertEqual((v.action_text, v.action_enabled), ("Waiting...", False))

  def test_busy_updater_disables_the_button(self):
    for state, label in (("checking...", "Checking"), ("downloading...", "Downloading"),
                         ("finalizing update...", "Finalizing")):
      with self.subTest(state=state):
        v = self.view(updater_state=state)
        self.assertEqual((v.status, v.tone, v.action, v.action_enabled), (label, hc.WORK, hc.NO_ACTION, False))
        self.assertEqual(v.action_text, label + "...")

  def test_fetch_available_downloads(self):
    v = self.view(fetch_available=True)
    self.assertEqual((v.status, v.action, v.action_text), ("Update available", hc.DOWNLOAD, "Download"))

  def test_ready_reviews_and_names_the_new_version(self):
    v = self.view(update_available=True, fetch_available=True, new_description="8.0 / bp-8.0-tony-dev / d41e2a9 / Dec 06")
    self.assertEqual((v.status, v.action), ("Update ready", hc.REVIEW))
    self.assertEqual(self.facts(v)["Ready"], "d41e2a9, Dec 06")

  def test_failed_check(self):
    v = self.view(failed_count=1)
    self.assertEqual((v.status, v.tone, v.action, v.action_text), ("Check failed", hc.BAD, hc.CHECK, "Check again"))

  def test_branch_switch_pending(self):
    v = hc.software_view(hc.UpdaterParams(current_description=self.DESC, target_branch="bp-dev"), "now", False)
    self.assertEqual(v.facts[0], hc.Fact("Branch", "bp-dev on next update", hc.INFO))

  def test_updates_off(self):
    v = self.view(disabled=True, fetch_available=True)
    self.assertEqual((v.status, v.action, v.action_text), ("Updates off", hc.NO_ACTION, ""))

  def test_short_description(self):
    v = hc.software_view(hc.UpdaterParams(current_description="8.0", git_branch="bp-dev"), "never", False)
    self.assertEqual(self.facts(v)["Branch"], "bp-dev")
    self.assertEqual(self.facts(v)["Installed"], "8.0")

  def test_no_description_falls_back_to_git(self):
    """updated writes the description at its start; one that can't start leaves it empty: the git params fill in."""
    p = hc.UpdaterParams(git_branch="bp-8.0-tony-dev", git_commit="d32d2af9f2723f3a5c5b237d4999895e6c9d8282",
                         git_commit_date="'1796492062 2026-12-05 12:34:22 -0500'")
    v = hc.software_view(p, "never", False)
    self.assertEqual(self.facts(v)["Branch"], "bp-8.0-tony-dev")
    self.assertEqual(self.facts(v)["Installed"], "d32d2af, Dec 05")

  def test_description_wins_over_git(self):
    p = hc.UpdaterParams(current_description=self.DESC, git_commit="ffffffffff", git_commit_date="2030-01-01")
    self.assertEqual(self.facts(hc.software_view(p, "never", False))["Installed"], "8.0, bc11453, Dec 05")

  def test_never_checked_is_not_up_to_date(self):
    """First boot offline: updated hasn't checked, so the card can't say it is up to date."""
    v = self.view(last_update=None)
    self.assertEqual((v.status, v.tone, v.action, v.action_enabled), ("Not checked yet", hc.IDLE, hc.CHECK, True))
    self.assertEqual(self.facts(self.view(last_update=None))["Checked"], "12 minutes ago")

  def test_a_branch_picked_since_the_check_is_not_up_to_date(self):
    v = hc.software_view(hc.UpdaterParams(current_description=self.DESC, target_branch="bp-dev", last_update=self.CHECKED),
                         "now", False)
    self.assertEqual((v.status, v.action), ("Not checked yet", hc.CHECK))
    v = hc.software_view(hc.UpdaterParams(current_description=self.DESC, target_branch="bp-dev", last_update=self.CHECKED,
                                          fetch_available=True), "now", False)
    self.assertEqual(v.status, "Update available")

  def test_a_failed_first_check_says_so(self):
    self.assertEqual(self.view(last_update=None, failed_count=1).status, "Check failed")

  def test_the_version_is_bluepilot_s(self):
    """updated's description carries the sunnypilot version underneath; the card shows BPVERSION, as the header does."""
    p = hc.UpdaterParams(current_description="2026.003.000 / bp-8.0-tony-dev / bc11453 / Dec 05", bp_version="8.0.0")
    self.assertEqual(self.facts(hc.software_view(p, "now", False))["Installed"], "8.0.0, bc11453, Dec 05")
    p = hc.UpdaterParams(git_branch="bp-dev", git_commit="d32d2af9f2", bp_version="8.0.0")
    self.assertEqual(self.facts(hc.software_view(p, "now", False))["Installed"], "8.0.0, d32d2af")

  def test_bpversion_is_read(self):
    from openpilot.common.basedir import BASEDIR
    with open(f"{BASEDIR}/BPVERSION") as f:
      self.assertEqual(hc.bp_version(), f.read().strip())

  def test_commit_date(self):
    self.assertEqual(hc.commit_date("'1796492062 2026-12-05 12:34:22 -0500'"), "Dec 05")
    self.assertEqual(hc.commit_date("2026-01-09 08:00:00 +0000"), "Jan 09")
    for bad in ("", "garbage", "'1796492062'"):
      self.assertEqual(hc.commit_date(bad), "")


if __name__ == "__main__":
  unittest.main()
