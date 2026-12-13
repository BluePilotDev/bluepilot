import unittest
from unittest.mock import MagicMock, patch

from openpilot.bluepilot.system.remote_support import session as rs
from openpilot.selfdrive.ui.bp.mici.layouts.settings import remote_support_mici as rm

NOW = 1_800_000_000.0
LINK = "https://login.tailscale.com/a/1a2b3c4d5e6f"
NAME = "bp-support-c03ca86d6583d536"
ONE_LINE = 19  # a value's characters on one line of the comma four's card


def record(state, **fields):
  return {"state": state, "heartbeat": NOW, "deadline": NOW + 7 * 3600 + 42 * 60, "hostname": NAME, **fields}


WAITING_SENT = record(rs.WAITING, auth_url=LINK, report=rs.REPORT_SENT)
WAITING_FAILED = record(rs.WAITING, auth_url=LINK, report=rs.REPORT_FAILED)
WAITING_NO_REPORT = record(rs.WAITING, auth_url=LINK)
CONNECTED = record(rs.CONNECTED, tailnet="example.ts.net", ssh_sessions=1)


class TestScreenState(unittest.TestCase):
  def test_what_is_drawn(self):
    stale = record(rs.CONNECTED, heartbeat=NOW - rs.STALE_S - 1)
    cases = (
      (True, True, CONNECTED, rm.ONROAD),            # driving: nothing else matters
      (False, False, {}, rm.IDLE),
      (False, False, CONNECTED, rm.IDLE),            # ended or dying: over for the user
      (False, True, {}, rs.STARTING),                # asked, no record yet
      (False, True, record(rs.ENDED, reason="user"), rs.STARTING),  # the last session's record, before the new one's
      (False, True, record(rs.PREPARING, progress=0.4), rs.PREPARING),
      (False, True, WAITING_SENT, rs.WAITING),
      (False, True, CONNECTED, rs.CONNECTED),
      (False, True, stale, rm.STALLED),
    )
    for started, requested, rec, want in cases:
      with self.subTest(want=want, state=rec.get("state")):
        self.assertEqual(rm.screen_state(started, requested, rec, NOW), want)


class TestWords(unittest.TestCase):
  def test_one_short_line_per_state(self):
    stale = record(rs.CONNECTED, heartbeat=NOW - rs.STALE_S - 1)
    cases = (
      (rm.ONROAD, CONNECTED, "parked only"),
      (rm.IDLE, {}, "off"),
      (rm.IDLE, record(rs.ERROR, error="Couldn't download Tailscale"), "last one failed"),
      (rm.IDLE, record(rs.ENDED, reason="user"), "ended by you"),
      (rm.IDLE, record(rs.ENDED, reason="drive"), "ended by a drive"),
      (rm.IDLE, record(rs.ENDED, reason="time"), "ended after 8 h"),
      (rm.IDLE, record(rs.ENDED, reason="stopped"), "ended at restart"),
      (rm.IDLE, stale, "stopped early"),
      (rm.STALLED, stale, "stopped early"),
      (rs.PREPARING, record(rs.PREPARING, progress=1.0), "downloading 100%"),
      (rs.STARTING, record(rs.STARTING), "starting..."),
      (rs.WAITING, record(rs.WAITING), "starting..."),  # no link yet
      (rs.WAITING, record(rs.WAITING, auth_url=LINK, report=rs.REPORT_SENDING), "sending link..."),
      (rs.WAITING, WAITING_SENT, "awaiting approval"),
      (rs.WAITING, WAITING_FAILED, "send the link"),
      (rs.WAITING, WAITING_NO_REPORT, "send the link"),
      (rs.CONNECTED, CONNECTED, "connected 7h 42m"),
    )
    for state, rec, want in cases:
      with self.subTest(want=want):
        self.assertEqual(rm.status_value(state, rec, NOW), want)
        self.assertLessEqual(len(want), ONE_LINE)

  def test_every_value_fits_one_line(self):
    for state, rec in ((rm.IDLE, {}), (rm.IDLE, record(rs.ERROR, error="x" * 80)), (rs.WAITING, WAITING_SENT),
                       (rs.WAITING, WAITING_FAILED), (rs.WAITING, WAITING_NO_REPORT), (rs.CONNECTED, CONNECTED),
                       (rs.CONNECTED, record(rs.CONNECTED, ssh_sessions=12))):
      for title, value, scroll in rm.rows(state, rec):
        with self.subTest(title=title):
          self.assertLessEqual(len(value), ONE_LINE)
          self.assertTrue(scroll or len(title) <= 26, title)  # a long title scrolls

  def test_logged_in(self):
    for sessions, want in ((0, "nobody"), (None, "nobody"), (1, "1 developer"), (3, "3 developers")):
      self.assertEqual(rm.logged_in({"ssh_sessions": sessions}), want)


class TestRows(unittest.TestCase):
  def test_idle_says_what_a_session_gives_and_when_it_ends(self):
    titles = [title for title, _, _ in rm.rows(rm.IDLE, {})]
    self.assertEqual(titles, ["developer gets full access", "ends by itself"])

  def test_a_failure_shows_its_reason_first(self):
    first = rm.rows(rm.IDLE, record(rs.ERROR, error="Couldn't download Tailscale"))[0]
    self.assertEqual(first, ("Couldn't download Tailscale", "why it failed", True))

  def test_a_sent_link_is_not_shown(self):
    """The link went to BluePilot support: the user has nothing to pass on, only the device's name if asked."""
    self.assertFalse(rm.link_by_hand(WAITING_SENT))
    self.assertEqual(rm.rows(rs.WAITING, WAITING_SENT), [(NAME, "this device", True)])

  def test_a_link_that_was_not_sent_is_shown_with_its_warning(self):
    for rec, failed in ((WAITING_FAILED, True), (WAITING_NO_REPORT, False)):
      with self.subTest(failed=failed):
        self.assertTrue(rm.link_by_hand(rec))
        got = rm.rows(rs.WAITING, rec)
        self.assertEqual(("couldn't send the link", "send it yourself", False) in got, failed)
        self.assertTrue(("login.tailscale.com/a/1a2b3c4d5e6f", "send to developer", True) in got)
        self.assertTrue(("only to someone you trust", "don't open it", False) in got)

  def test_connected_says_who_is_in_and_where_it_joined(self):
    self.assertEqual(rm.rows(rs.CONNECTED, CONNECTED),
                     [("logged in now", "1 developer", False), ("example.ts.net", "joined", True), (NAME, "this device", True)])

  def test_nothing_more_while_starting_or_driving(self):
    for state in (rm.ONROAD, rm.STALLED, rs.PREPARING, rs.STARTING):
      self.assertEqual(rm.rows(state, record(state)), [])


class TestActions(unittest.TestCase):
  """Start and end set BPRemoteSupport; the page itself is drawn in test_ui_frames."""

  def setUp(self):
    self.ui_state = MagicMock()
    self.ui_state.started = False
    self.page = rm.RemoteSupportMici.__new__(rm.RemoteSupportMici)
    self.page._record, self.page._requested, self.page._read_at = {}, False, 0.0
    self.page._started = lambda: self.ui_state.started
    for p in (patch.object(rm, "ui_state", self.ui_state), patch.object(rm.rs, "read_record", return_value={}),
              patch.object(rm.rs, "record_path")):
      p.start()
      self.addCleanup(p.stop)

  def test_start_sets_the_request(self):
    self.page._start_session()
    self.ui_state.params.put_bool.assert_called_once_with(rs.PARAM, True)

  def test_start_does_nothing_once_driving(self):
    self.ui_state.started = True
    self.page._start_session()
    self.ui_state.params.put_bool.assert_not_called()

  def test_end_clears_the_request(self):
    self.page._end_session()
    self.ui_state.params.put_bool.assert_called_once_with(rs.PARAM, False)


if __name__ == "__main__":
  unittest.main()
