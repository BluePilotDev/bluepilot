"""What the Software panels and the home's Software card say about the updater (updater_view), and what the reader
takes from the params and managerState (updater_reader)."""
import dataclasses
import datetime
import unittest
from unittest import mock

from openpilot.bluepilot.system.updated import status as st
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import updater_reader as ur
from openpilot.selfdrive.ui.bp.lib import updater_view as uv

NOW = 1_796_500_000.0
BASE = hc.UpdaterParams(current_description="8.0 / bp-8.0-tony-dev / bc11453 / Dec 05",
                        last_update=datetime.datetime(2026, 12, 5, 12, 0), bp_version="8.0.0")


def params(**kw) -> hc.UpdaterParams:
  return dataclasses.replace(BASE, **kw)


def status(**kw) -> st.Status:
  kw.setdefault("phase_since", NOW - 40)
  return st.Status(pid=1, started=NOW - 900, **kw)


def relation(check: dict) -> str:
  fact = uv.relation(check)
  assert fact is not None, check
  return fact.value


def view(p=BASE, s=None, events=(), running=True, waiting=False, onroad=False, notes="", os_version="16.1") -> uv.PanelView:
  return uv.panel_view(p, s, list(events), running, waiting, NOW, "5 min ago", notes, os_version, onroad)


def facts(v) -> dict[str, hc.Fact]:
  return {f.label: f for f in v.facts}


class TestFormat(unittest.TestCase):
  def test_bytes(self):
    self.assertEqual(uv.fmt_bytes(None), "")
    self.assertEqual(uv.fmt_bytes(512), "512 B")
    self.assertEqual(uv.fmt_bytes(182_000_000), "182.0 MB")
    self.assertEqual(uv.fmt_bytes(2_500_000_000), "2.5 GB")

  def test_duration(self):
    self.assertEqual(uv.fmt_duration(-5), "0 s")
    self.assertEqual(uv.fmt_duration(40), "40 s")
    self.assertEqual(uv.fmt_duration(600), "10 min")
    self.assertEqual(uv.fmt_duration(3600), "1 h")
    self.assertEqual(uv.fmt_duration(3900), "1 h 5 min")

  def test_ago(self):
    self.assertEqual(uv.ago(NOW - 30, NOW), "now")
    self.assertEqual(uv.ago(NOW - 600, NOW), "10 min ago")
    self.assertEqual(uv.ago(NOW - 7200, NOW), "2 h ago")
    self.assertEqual(uv.ago(NOW - 3 * 86400, NOW), "3 d ago")
    # a time from before the clock was set says so rather than "56 years ago"
    self.assertEqual(uv.ago(100, NOW), "time unknown")
    self.assertEqual(uv.ago(NOW - 600, 100), "time unknown")

  def test_last_check_uses_the_same_format_and_reads_naive_params_as_utc(self):
    check = datetime.datetime.fromtimestamp(NOW - 180, datetime.UTC)
    self.assertEqual(uv.last_check(check, NOW), "3 min ago")
    self.assertEqual(uv.last_check(check.replace(tzinfo=None), NOW), "3 min ago")
    self.assertEqual(uv.last_check(None, NOW), "Never")

  def test_progress_text_uses_only_font_glyphs(self):
    p = uv.progress(status(phase=st.DOWNLOADING, detail="Receiving objects", percent=45.0, done_bytes=182_000_000,
                           rate=4_200_000))
    self.assertEqual(p.text, "Receiving objects, 45%, 182.0 MB, 4.2 MB/s")
    self.assertAlmostEqual(p.fraction or 0.0, 0.45)
    self.assertTrue(p.text.isascii())

  def test_progress_without_percent_sweeps(self):
    self.assertIsNone(uv.progress(status(phase=st.LFS, detail="Large files")).fraction)

  def test_agnos_percent_is_the_bar_not_the_text(self):
    p = uv.progress(status(phase=st.AGNOS, detail="Writing system", percent=30.0))
    self.assertEqual(p.text, "Writing system")
    self.assertAlmostEqual(p.fraction or 0.0, 0.3)


class TestRelation(unittest.TestCase):
  def test_each_result(self):
    self.assertIsNone(uv.relation({"result": st.UP_TO_DATE, "remote": "bc11453aa"}))
    self.assertEqual(relation({"result": st.KEPT_LOCAL, "ahead": 3}), "3 commits behind")
    self.assertEqual(relation({"result": st.DIVERGED, "ahead": 1, "behind": 5}), "5 new / 1 local")
    self.assertEqual(relation({"result": st.AVAILABLE, "behind": 1}), "1 commit ahead")
    self.assertEqual(relation({"result": st.AVAILABLE, "behind": 4}), "4 commits ahead")
    self.assertIsNone(uv.relation({}))
    self.assertIsNone(uv.relation({"result": st.FAILED}))


class TestPanelView(unittest.TestCase):
  def test_stock_states_keep_the_stock_titles(self):
    self.assertEqual(view().title, "Up to date")
    self.assertEqual(view(params(fetch_available=True)).action, hc.DOWNLOAD)
    self.assertEqual(view(params(last_update=None)).title, "Not checked yet")

  def test_current_build_is_listed_once(self):
    v = view(s=status(check={"result": st.UP_TO_DATE, "remote": "bc11453"}))
    self.assertEqual(v.detail, "")
    self.assertEqual(facts(v)["Installed build"].value, "8.0.0 / bc11453")
    self.assertEqual(facts(v)["Branch"].value, "bp-8.0-tony-dev")
    self.assertNotIn("Origin", facts(v))

  def test_device_diagnostics_are_visible(self):
    self.assertEqual(facts(view())["AGNOS"].value, "16.1")
    self.assertEqual(facts(view(os_version=""))["AGNOS"].value, "Unavailable")
    self.assertEqual(facts(view())["Updater"], hc.Fact("Updater", "Running", hc.GOOD))

  def test_update_ready_installs(self):
    v = view(params(update_available=True, new_description="8.0 / bp-dev / d41e2a9 / Dec 06"), notes="Fixes")
    self.assertEqual((v.title, v.action, v.action_text, v.action_enabled), ("Update ready", uv.INSTALL, "Install", True))
    self.assertEqual(v.detail, "d41e2a9 / Dec 06")
    self.assertEqual(v.notes, "Fixes")

  def test_onroad_disables_install(self):
    self.assertFalse(view(params(update_available=True), onroad=True).action_enabled)

  def test_install_confirmation_rechecks_offroad(self):
    from openpilot.selfdrive.ui.bp.layouts.settings import software_bp as sb

    panel = sb.SoftwareLayoutBP.__new__(sb.SoftwareLayoutBP)
    panel._view = view(params(update_available=True))
    state = mock.Mock()
    state.is_offroad.return_value = True
    with mock.patch.object(sb, "ui_state", state), mock.patch.object(sb.kj, "ConfirmDialogBP") as dialog, \
         mock.patch.object(sb.kj, "pending_agnos", return_value=""), mock.patch.object(sb.kj.gui_app, "push_widget"):
      panel._main_action()
      confirm = dialog.call_args.kwargs["callback"]
      state.is_offroad.return_value = False
      confirm(sb.DialogResult.CONFIRM)
      state.params.put_bool.assert_not_called()
      state.is_offroad.return_value = True
      confirm(sb.DialogResult.CONFIRM)
      state.params.put_bool.assert_called_once_with("DoReboot", True, block=True)

  def test_toggling_updates_does_not_reboot_after_heading_onroad(self):
    from openpilot.selfdrive.ui.bp.layouts.settings import software_bp as sb

    panel = sb.SoftwareLayoutBP.__new__(sb.SoftwareLayoutBP)
    panel.disable_updates_toggle = mock.Mock()
    state = mock.Mock()
    state.is_offroad.return_value = False
    with mock.patch.object(sb, "ui_state", state), mock.patch.object(
      sb.SoftwareLayoutSP, "_handle_reboot", autospec=True,
    ) as handle_reboot:
      panel._handle_reboot(sb.DialogResult.CONFIRM)
      handle_reboot.assert_called_once_with(panel, sb.DialogResult.CANCEL)

  def test_work_phase_shows_progress_and_nothing_to_press(self):
    v = view(s=status(phase=st.DOWNLOADING, percent=45.0))
    self.assertEqual((v.title, v.tone, v.action_enabled), ("Downloading", hc.WORK, False))
    self.assertEqual(v.action_text, "Downloading 45%")
    self.assertEqual(v.detail, "for 40 s")
    self.assertIsNotNone(v.progress)

  def test_agnos_phase_names_the_versions(self):
    v = view(s=status(phase=st.AGNOS, percent=10.0, agnos={"from": "16.1", "to": "17"}))
    self.assertEqual(v.detail, "AGNOS 16.1 to 17")
    self.assertEqual(v.action_text, "AGNOS update...")

  def test_not_running(self):
    v = view(running=False)
    self.assertEqual((v.title, v.tone, v.action_enabled), ("Updater not running", hc.BAD, False))
    self.assertEqual(v.detail, "Use Restart if it stays down")
    self.assertEqual(facts(v)["Updater"], hc.Fact("Updater", "Not running", hc.BAD))

  def test_not_running_onroad_is_paused(self):
    # the updater only works parked: onroad its absence isn't a fault
    v = view(running=False, onroad=True)
    self.assertNotEqual(v.title, "Updater not running")
    self.assertEqual(facts(v)["Updater"], hc.Fact("Updater", "Paused on-road"))
    self.assertEqual(v.detail, "Turn the car off to download updates")

  def test_unknown_manager_status_stays_unknown(self):
    self.assertEqual(facts(view(running=None))["Updater"], hc.Fact("Updater", "Unknown"))

  def test_failure_shows_gits_reason(self):
    s = status(failures=2, error={"text": "Cloning into x\nfatal: unable to access: Could not resolve host\nmore"})
    v = view(s=s)
    self.assertEqual((v.title, v.tone, v.action_text), ("Check failed", hc.BAD, "Check again"))
    self.assertEqual(v.detail, "fatal: unable to access: Could not resolve host")
    self.assertTrue("Cloning into x" in v.error, v.error)
    self.assertEqual(facts(v)["Failures"].value, "2 in a row")

  def test_failure_shows_the_named_reason(self):
    s = status(failures=76, error={"text": "git@github.com: Permission denied (publickey).\nfatal: Could not read from remote",
                                   "reason": "Origin refused this device's SSH key"})
    v = view(s=s)
    self.assertEqual((v.title, v.detail), ("Check failed", "Origin refused this device's SSH key"))
    self.assertTrue("Permission denied" in v.error, v.error)  # the full text, a tap away
    card, _ = uv.card_view(v, "5 min ago")
    self.assertEqual(card.facts[0], hc.Fact("Reason", "Origin refused this device's SSH key", hc.BAD))

  def test_a_long_check_says_how_long(self):
    v = view(s=status(phase=st.CHECKING, detail="Asking origin", phase_since=NOW - 75))
    self.assertEqual((v.title, v.detail), ("Checking", "for 1 min"))

  def test_offline_is_not_a_failure(self):
    s = status(failures=0, check={"result": st.OFFLINE, "online": False, "reason": "Can't look up origin's address"})
    v = view(params(failed_count=12), s=s)
    self.assertEqual((v.title, v.tone, v.action, v.action_text, v.action_enabled),
                     ("Offline", hc.IDLE, hc.CHECK, "Check again", True))
    self.assertEqual(v.detail, "Can't reach origin. Checks again when online")
    self.assertNotIn("Failures", facts(v))
    self.assertEqual(facts(v)["Last try"], hc.Fact("Last try", "Can't look up origin's address"))
    card, _ = uv.card_view(v, "5 min ago")
    self.assertEqual((card.status, card.tone, card.facts), ("Offline", hc.IDLE, (hc.Fact("Checked", "5 min ago"),)))

  def test_a_branch_origin_lacks_is_not_a_failure(self):
    s = status(failures=152, check={"result": st.NOT_ON_ORIGIN, "branch": "bp-8.0-tony-dev", "remote": ""})
    v = view(params(failed_count=3), s=s)
    self.assertEqual((v.title, v.tone, v.action, v.action_enabled), (uv.NOT_ON_ORIGIN, hc.INFO, hc.CHECK, True))
    self.assertEqual(v.detail, "Origin has no bp-8.0-tony-dev: nothing to update from")
    self.assertNotIn("Failures", facts(v))

  def test_offline_still_offers_a_ready_update(self):
    v = view(params(update_available=True, new_description="8.0 / bp-dev / abc1234 / Dec 06"),
             s=status(check={"result": st.OFFLINE}))
    self.assertEqual((v.title, v.action), ("Update ready", uv.INSTALL))

  def test_stock_failure_count_counts_too(self):
    self.assertEqual(view(params(failed_count=1)).title, "Check failed")

  def test_local_build_kept(self):
    v = view(s=status(check={"result": st.KEPT_LOCAL, "ahead": 3}))
    self.assertEqual((v.title, v.tone), ("Local build ahead", hc.INFO))
    self.assertEqual(facts(v)["Origin"].value, "3 commits behind")

  def test_diverged_warns_before_download(self):
    v = view(params(fetch_available=True), s=status(check={"result": st.DIVERGED, "ahead": 2, "behind": 5}))
    self.assertEqual(v.action, hc.DOWNLOAD)
    self.assertEqual(v.detail, "Installing it replaces this build's local commits")

  def test_disabled_wins(self):
    v = view(params(disabled=True), s=status(failures=3), running=False)
    self.assertEqual(v.title, "Updates off")
    self.assertEqual(facts(v)["Updater"], hc.Fact("Updater", "Disabled"))

  def test_next_check_only_while_idle_and_running(self):
    self.assertEqual(facts(view(s=status(next_check=NOW + 600)))["Next check"].value, "in 10 min")
    self.assertEqual(facts(view(s=status(next_check=NOW - 1)))["Next check"].value, "soon")
    self.assertNotIn("Next check", facts(view(s=status(next_check=NOW + 600), running=False)))
    self.assertNotIn("Next check", facts(view(s=status(phase=st.CHECKING, next_check=NOW + 600))))

  def test_next_branch(self):
    v = view(params(target_branch="bp-dev"))
    self.assertEqual(facts(v)["Next branch"].value, "bp-dev")

  def test_history_newest_first(self):
    events = [st.Event(NOW - 7200, st.FAILURE, "Check failed", "x"), st.Event(NOW - 600, st.FOUND, "Update found")]
    rows = view(events=events).history
    self.assertEqual([r.title for r in rows], ["Update found", "Check failed"])
    self.assertEqual([r.tone for r in rows], [hc.INFO, hc.BAD])
    self.assertEqual(rows[0].when, "10 min ago")

  def test_refresh_beside_download_and_install(self):
    ready = params(update_available=True, new_description="8.0 / bp-dev / d41e2a9 / Dec 06")
    for p in (params(fetch_available=True), ready):
      with self.subTest(action=view(p).action):
        self.assertEqual((view(p).check_text, view(p).check_enabled), ("Refresh", True))
        self.assertEqual((view(p, waiting=True).check_text, view(p, waiting=True).check_enabled), ("Waiting...", False))
        self.assertFalse(view(p, onroad=True).check_enabled)  # the updater doesn't run onroad
    # where the main button already checks, or nothing can: no second button
    for v in (view(), view(params(failed_count=2)), view(ready, running=False), view(params(disabled=True)),
              view(ready, s=status(phase=st.DOWNLOADING, percent=40.0))):
      with self.subTest(title=v.title):
        self.assertEqual((v.check_text, v.check_enabled), ("", False))


class TestHistory(unittest.TestCase):
  EVENTS = [st.Event(NOW - 86400 * 3, st.INSTALLED, "Installed", "bp-dev bc11453"),
            st.Event(NOW - 7200, st.FAILURE, "Update failed", "Could not resolve host: github.com"),
            st.Event(NOW - 3600, st.RECOVERED, "Working again", "after 1 failed attempt"),
            st.Event(NOW - 1800, st.FAILURE, "Update failed", "timed out"),
            st.Event(100, st.ORPHAN, "Stopped a leftover updater", "pid 41"),
            st.Event(NOW - 600, "future_kind", "Something new")]

  def test_entries_all_of_them_last_kept_first_with_exact_times(self):
    entries = uv.history_rows(self.EVENTS, NOW)
    self.assertEqual([e.title for e in entries][:2], ["Something new", "Leftover stopped"])
    self.assertEqual(len(entries), len(self.EVENTS))  # all of them, not the card's few
    self.assertEqual(entries[-1].stamp, uv.stamp(NOW - 86400 * 3))
    self.assertTrue(entries[-1].stamp.endswith(" UTC"))
    self.assertEqual((entries[1].when, entries[1].stamp), ("time unknown", ""))  # before the clock was set
    self.assertEqual((entries[3].title, entries[3].detail), ("Working again", "after 1 failed attempt"))

  def test_stamp(self):
    self.assertEqual(uv.stamp(1_796_500_000.0), "Dec 05 19:46 UTC")
    self.assertEqual(uv.stamp(100), "")

  def test_older_events_keep_details_with_commit_first(self):
    events = [st.Event(NOW, st.FOUND, "Update found, replaces local commits", "bp-dev bc11453"),
              st.Event(NOW, st.DOWNLOADED, "Ready to install", "bp-dev bc11453"),
              st.Event(NOW, st.INSTALLED, "Installed", "bp-dev bc11453, was d41e2a9"),
              st.Event(NOW, st.FOUND, "Update found", "legacy detail")]
    unknown, installed, downloaded, found = uv.history_rows(events, NOW)
    self.assertEqual((unknown.commit, unknown.detail), ("", "legacy detail"))
    self.assertEqual((installed.commit, installed.detail), ("bc11453", "bc11453 / bp-dev, was d41e2a9"))
    self.assertEqual((downloaded.title, downloaded.detail), ("Downloaded", "bc11453 / bp-dev"))
    self.assertEqual((found.title, found.detail), ("Update found", "bc11453 / bp-dev\nUpdate found, replaces local commits"))
    self.assertEqual(uv.history_rows([], NOW), ())


class TestCardView(unittest.TestCase):
  def rows(self, v) -> dict[str, hc.Fact]:
    card, _ = uv.card_view(v, "5 min ago")
    return {f.label: f for f in card.facts}

  def test_current_home_card_only_repeats_the_check_time(self):
    card, progress = uv.card_view(view(), "5 min ago")
    self.assertEqual(card.facts, (hc.Fact("Checked", "5 min ago"),))
    self.assertIsNone(progress)

  def test_step_while_working(self):
    card, progress = uv.card_view(view(s=status(phase=st.LFS, detail="Large files")), "5 min ago")
    self.assertEqual(card.facts, (hc.Fact("Checked", "5 min ago"),))
    self.assertEqual(card.action_text, "Large files")
    self.assertFalse(card.action_enabled)
    self.assertIsNotNone(progress)

  def test_step_without_detail_keeps_the_phase_label(self):
    card, _ = uv.card_view(view(s=status(phase=st.CHECKING)), "5 min ago")
    self.assertEqual(card.action_text, "Checking...")

  def test_reason_when_failed(self):
    self.assertEqual(self.rows(view(s=status(failures=1, error={"text": "fatal: x"})))["Reason"].value, "fatal: x")

  def test_origin_for_a_local_build(self):
    rows = self.rows(view(s=status(check={"result": st.KEPT_LOCAL, "ahead": 2})))
    self.assertTrue("Origin" in rows, rows)

  def test_ready_reviews_through_the_home(self):
    card, _ = uv.card_view(view(params(update_available=True, new_description="8.0 / bp-dev / d41e2a9 / Dec 06")),
                           "5 min ago")
    self.assertEqual((card.action, card.action_text), (hc.REVIEW, "Review and install"))
    self.assertEqual(card.facts[0], hc.Fact("Ready", "d41e2a9 / Dec 06", hc.INFO))

  def test_home_card_shows_pending_branch(self):
    self.assertEqual(self.rows(view(params(target_branch="bp-dev")))["Next branch"].value, "bp-dev")


class FakeProc:
  def __init__(self, name, running):
    self.name, self.running = name, running


class FakeSM:
  def __init__(self, procs, received=True):
    self.recv_frame = {"managerState": 1 if received else 0}
    self._procs = procs

  def __getitem__(self, key):
    return type("M", (), {"processes": self._procs})()


class TestReader(unittest.TestCase):
  def test_updater_running(self):
    self.assertTrue(ur.updater_running(FakeSM([FakeProc("ui", True), FakeProc("updated", True)])))
    self.assertFalse(ur.updater_running(FakeSM([FakeProc("updated", False)])))
    self.assertIsNone(ur.updater_running(FakeSM([FakeProc("updated", True)], received=False)))
    self.assertIsNone(ur.updater_running(FakeSM([])))
    self.assertIsNone(ur.updater_running(None))

  def test_plain_notes(self):
    raw = b"<h1>8.0</h1><ul><li>Software panel</li><li>Fix</li></ul><p>Thanks</p>"
    self.assertEqual(ur.plain_notes(raw), "8.0\n- Software panel\n- Fix\nThanks")
    self.assertEqual(ur.plain_notes(None), "")

  def test_due_and_force(self):
    r = ur.UpdaterReader(None, period=1.0)
    self.assertTrue(r.due(10.0))
    r._at = 10.0
    self.assertFalse(r.due(10.5))
    self.assertTrue(r.due(11.0))
    r.force()
    self.assertTrue(r.due(10.1))


if __name__ == "__main__":
  unittest.main()
