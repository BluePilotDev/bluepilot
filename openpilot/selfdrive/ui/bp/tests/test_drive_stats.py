"""Formatting and availability of the comma 3X Drive Stats card."""
import unittest

from openpilot.selfdrive.ui.bp.lib import drive_stats

STATS = {"all": {"routes": 1284, "distance": 23817.6, "minutes": 41220},
         "week": {"routes": 23, "distance": 412.3, "minutes": 618}}


class TestDriveStatsView(unittest.TestCase):
  def test_imperial(self):
    v = drive_stats.drive_stats_view(STATS, metric=False)
    self.assertEqual(v.columns, ("Drives", "Miles", "Hours"))
    self.assertEqual([(r.label, r.values) for r in v.rows],
                     [("Total", ("1,284", "23,817", "687")), ("Week", ("23", "412", "10"))])
    self.assertTrue(v.has_data)

  def test_metric_converts_miles(self):
    v = drive_stats.drive_stats_view(STATS, metric=True)
    self.assertEqual(v.columns[1], "km")
    self.assertEqual(v.rows[0].values[1], "38,330")

  def test_no_stats_shows_dashes(self):
    for stats in (None, {}, "garbage"):
      with self.subTest(stats=stats):
        v = drive_stats.drive_stats_view(stats, metric=False)  # ty: ignore[invalid-argument-type]  # what a bad cache holds
        self.assertFalse(v.has_data)
        self.assertEqual(v.rows[0].values, ("-", "-", "-"))

  def test_big_numbers_keep_to_their_column(self):
    self.assertEqual(drive_stats.fmt_count(99_999), "99,999")
    self.assertEqual(drive_stats.fmt_count(123_456), "123,456")
    self.assertEqual(drive_stats.fmt_count(999_999), "999,999")
    self.assertEqual(drive_stats.fmt_count(1_234_567), "1.2M")
