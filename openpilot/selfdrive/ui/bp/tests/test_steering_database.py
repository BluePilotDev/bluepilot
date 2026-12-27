"""
The Steering Database card's view (lib/steering_database.py): what it shows for each way a start can go, from the
FordLateralSupport record. The drawing is in test_ui_frames.py.
"""
import unittest
from dataclasses import replace
from unittest import mock

from opendbc.bluepilot_lateral.core import module_tables
from opendbc.bluepilot_lateral.core.strategy import NO_ANSWER, OLDER_SOFTWARE, STRATEGY_TABLE, UNKNOWN_DATA_FILE, \
  UNKNOWN_STRATEGY, match_strategy
from opendbc.bluepilot_lateral.host_types import LateralController, SupportLevel
from openpilot.selfdrive.ui.bp.lib import steering_database as sdb


def first_row(level: SupportLevel, limit: bool | None = None):
  return next(r for r in STRATEGY_TABLE if r.level == level and r.modules and r.modules[0][1] != "*" and
              (limit is None or (r.lat_accel_limit is not None) == limit))


def record(row=None, **fields) -> dict:
  strategy, data_file = row.modules[0] if row is not None else ("", "")
  calibration = row.calibrations[0] if row is not None and row.calibrations else ""
  base = {"vin": "VIN", "fingerprint": "FORD", "matchedBy": "fw", "fuzzy": False, "active": True,
          "controller": int(LateralController.firmware), "firmwareSetting": True,
          "level": int(row.level if row is not None else SupportLevel.fallback), "reason": "", "pathAngle": False,
          "strategy": strategy, "dataFile": data_file, "calibration": calibration, "otaCounter": "", "fromLastAnswer": False,
          "degradedReason": "", "dashcamOnly": False, "passive": False}
  return {**base, **fields}


def states(v: sdb.View) -> list[str]:
  return [s.state for s in v.steps]


class TestSteeringDatabaseView(unittest.TestCase):
  def test_database_steered(self):
    row = first_row(SupportLevel.full, limit=True)
    v = sdb.view(record(row), True)
    self.assertEqual(states(v), [sdb.DONE] * 3)
    self.assertEqual((v.level, v.steers), ("Full", "Database"))
    self.assertTrue(row.vehicle in v.subline, v.subline)
    self.assertIsNotNone(v.module_limit)
    self.assertEqual(len(v.tiles), 4)
    self.assertEqual(v.tiles[2].value, f"{max(row.lat_accel_limit.lat_accel) / sdb.GRAVITY:.2f} g")

  def test_evidence_is_named_for_every_row(self):
    # the library's words (core/strategy.py StrategyRow.evidence): a row confirmed against the module shows as proven
    for row in STRATEGY_TABLE:
      with self.subTest(row=row.vehicle):
        tile = sdb.view(record(row), True).tiles[3]
        expected = {'confirmed': ("Confirmed", sdb.GOOD), 'read': ("Calibration", sdb.IDLE), 'unread': ("Not read", sdb.IDLE)}
        self.assertEqual((tile.value, tile.tone), expected[row.evidence])

  def test_no_limit_means_no_chart(self):
    v = sdb.view(record(first_row(SupportLevel.full, limit=False)), True)
    self.assertIsNone(v.module_limit)
    self.assertEqual(v.tiles[2].value, "Not read")

  def test_not_read_yet(self):
    v = sdb.view(None, True)
    self.assertEqual(states(v), [sdb.WAIT, sdb.TODO, sdb.TODO])
    self.assertEqual(v.steers, sdb.NO_VALUE)
    self.assertTrue(all(t.value == sdb.NO_VALUE for t in v.tiles))

  def test_turned_on_since_the_last_start(self):
    row = first_row(SupportLevel.full)
    v = sdb.view(record(row, firmwareSetting=False, controller=int(LateralController.classic)), True)
    self.assertEqual(states(v), [sdb.WAIT, sdb.DONE, sdb.DONE])
    self.assertEqual(v.steers, "BP lateral")
    self.assertTrue("next car start" in v.subline, v.subline)

  def test_module_did_not_answer(self):
    v = sdb.view(record(None, controller=int(LateralController.classic), reason=NO_ANSWER), True)
    self.assertEqual(states(v), [sdb.DONE, sdb.FAIL, sdb.TODO])
    self.assertEqual((v.level, v.steers), ("No answer", "BP lateral"))

  def test_not_in_database(self):
    v = sdb.view(record(None, strategy="ZZ9Z-14D003-AA", dataFile="ZZ9Z-14D004-AA", reason=UNKNOWN_STRATEGY,
                        controller=int(LateralController.classic)), True)
    self.assertEqual(states(v), [sdb.DONE, sdb.DONE, sdb.FAIL])
    self.assertEqual(v.steps[2].label, "Unknown")
    self.assertEqual(v.level, "Not in database")
    self.assertIsNone(v.module_limit)

  def test_known_and_kept_on_bp_lateral(self):
    v = sdb.view(record(first_row(SupportLevel.fallback), controller=int(LateralController.classic)), True)
    self.assertEqual(v.steps[2], sdb.Step("Not yet", sdb.FAIL))
    self.assertEqual(v.level, "Not yet supported")

  def test_not_supported_runs_dashcam(self):
    v = sdb.view(record(first_row(SupportLevel.not_supported), passive=True, dashcamOnly=True), True)
    self.assertEqual(v.steps[2].label, "No centering")
    self.assertEqual((v.level, v.steers), ("Unsupported", "Dashcam"))

  def test_bp_lateral_disabled(self):
    v = sdb.view(record(first_row(SupportLevel.full), active=False, controller=int(LateralController.stock)), True)
    self.assertEqual(v.steps[0], sdb.Step("BP lateral off", sdb.FAIL))
    self.assertEqual(v.steers, "Stock")

  def test_degraded_is_told(self):
    v = sdb.view(record(first_row(SupportLevel.full), degradedReason="Steering module inputs faulty"), True)
    self.assertEqual(v.subline_tone, sdb.WARN)
    self.assertTrue("Steering module inputs faulty" in v.subline, v.subline)

  def test_last_answer_is_marked(self):
    v = sdb.view(record(first_row(SupportLevel.full), fromLastAnswer=True), True)
    self.assertEqual(v.steps[1], sdb.Step("Last answer", sdb.WAIT))

  def test_a_module_with_a_row_has_no_table(self):
    for row in (first_row(SupportLevel.full, limit=True), first_row(SupportLevel.fallback), first_row(SupportLevel.not_supported)):
      with self.subTest(vehicle=row.vehicle):
        self.assertEqual(sdb.view(record(row), True).detected, ())
    self.assertEqual(sdb.view(None, True).detected, ())

  def test_unknown_software_shows_what_the_module_answered(self):
    v = sdb.view(record(None, strategy="ZZ9Z-14D003-AA", dataFile="ZZ9Z-14D004-AA", calibration="ZZ9Z-14D005-AA",
                        otaCounter="0a1b", reason=UNKNOWN_STRATEGY, fingerprint="FORD_F_150_MK14",
                        controller=int(LateralController.classic)), True)
    self.assertEqual(v.detected, (
      sdb.Part("Strategy (F188)", "ZZ9Z-14D003-AA", "Unknown", sdb.WARN),
      sdb.Part("Data file (F10A)", "ZZ9Z-14D004-AA", "Unknown", sdb.WARN),
      sdb.Part("Calibration (F124)", "ZZ9Z-14D005-AA", "Not checked"),
      sdb.Part("OTA counter (D02B)", "0A1B", "Not used"),
    ))
    self.assertEqual(v.detected_car, "FORD_F_150_MK14")

  def test_a_known_strategy_with_another_data_file(self):
    strategy = next(s for s, d in first_row(SupportLevel.full).modules if d != "*")
    v = sdb.view(record(None, strategy=strategy, dataFile="ZZ9Z-14D004-AA", reason=UNKNOWN_DATA_FILE,
                        controller=int(LateralController.classic)), True)
    self.assertEqual(v.level, "Not in database")
    self.assertEqual(v.detected[0], sdb.Part("Strategy (F188)", strategy, "Known", sdb.GOOD))
    self.assertEqual(v.detected[1], sdb.Part("Data file (F10A)", "ZZ9Z-14D004-AA", "Unknown", sdb.WARN))

  def test_a_calibration_is_checked_where_the_row_lists_them(self):
    row = first_row(SupportLevel.full)
    strategy, data_file = row.modules[0]
    listed = (replace(row, calibrations=("ZZ9Z-14D005-AA",)),)
    with mock.patch.object(sdb, "STRATEGY_TABLE", listed), mock.patch.object(sdb, "match_strategy", lambda identity: match_strategy(identity, listed)):
      v = sdb.view(record(None, strategy=strategy, dataFile=data_file, calibration="ZZ9Z-14D005-BB", reason=UNKNOWN_DATA_FILE), True)
    self.assertEqual(v.detected[1], sdb.Part("Data file (F10A)", data_file, "Known", sdb.GOOD))
    self.assertEqual(v.detected[2], sdb.Part("Calibration (F124)", "ZZ9Z-14D005-BB", "Unknown", sdb.WARN))

  def test_no_answer_is_said_read_by_read(self):
    v = sdb.view(record(None, controller=int(LateralController.classic), reason=NO_ANSWER), True)
    self.assertEqual([(p.value, p.database) for p in v.detected], [(sdb.NOT_ANSWERED, sdb.NO_VALUE)] * 3 + [(sdb.NOT_ANSWERED, "Not used")])

  def test_an_older_level_is_named(self):
    strategy = module_tables.SUPERSEDED[0][0]  # (strategy, calibration, message)
    v = sdb.view(record(None, strategy=strategy, dataFile="ZZ9Z-14D004-AA", reason=OLDER_SOFTWARE), True)
    self.assertEqual(v.detected[0], sdb.Part("Strategy (F188)", strategy, "Older level", sdb.WARN))

  def test_limit_reads_straight_between_points(self):
    limit = sdb.Limit((0., 100.), (3., 1.))
    self.assertAlmostEqual(sdb.at(limit, 50.), 2.)
    self.assertEqual(sdb.at(limit, 500.), 1.)

  def test_text_is_in_the_ui_fonts(self):
    from openpilot.system.ui.lib.application import EXTRA_FONT_CHARS
    allowed = set(map(chr, range(32, 127))) | set(EXTRA_FONT_CHARS)
    rows = [first_row(level) for level in SupportLevel if level != SupportLevel.curvature] + [first_row(SupportLevel.curvature)]
    unknown = [record(None, strategy="ZZ9Z-14D003-AA", dataFile="ZZ9Z-14D004-AA", reason=UNKNOWN_STRATEGY), record(None, reason=NO_ANSWER)]
    for v in [sdb.view(None, True)] + [sdb.view(record(r), True) for r in rows] + [sdb.view(r, True) for r in unknown]:
      texts = [v.level, v.subline, v.steers] + [s.label for s in v.steps] + [t.label for t in v.tiles] + [t.value for t in v.tiles]
      texts += [text for p in v.detected for text in (p.read, p.value, p.database)]
      for text in texts:
        self.assertLessEqual(set(text), allowed, text)



class TestWhichDatabase(unittest.TestCase):
  """The UI process never runs car init: the card looks rows up in the database the record says car start used, the
  file kept for a downloaded one, as card's process did (#807)."""

  def test_rows_come_from_the_database_car_start_used(self):
    import tempfile
    from pathlib import Path
    from opendbc.bluepilot_lateral.core import database
    from openpilot.bluepilot.system import database_update
    row = first_row(SupportLevel.full, limit=True)
    built_in = database.BUILT_IN_DATABASE
    with tempfile.TemporaryDirectory() as out:
      # newer than the build, without this row's module
      database.export(out, "0123456789abcdef0123456789abcdef01234567", "2026-12-20T23:30:00-05:00", [built_in.hash],
                      tuple(r for r in built_in.rows if r.vehicle != row.vehicle))
      kept = Path(out) / database.file_name()
      downloaded = {"source": "downloaded", "commit": "0123456789abcdef0123456789abcdef01234567",
                    "date": "2026-12-20T23:30:00-05:00", "reason": ""}
      with mock.patch.object(database_update, "PATH", kept):
        ran_downloaded = sdb.view(record(row, level=int(SupportLevel.fallback), reason=UNKNOWN_STRATEGY,
                                         controller=int(LateralController.classic), database=downloaded), True)
        ran_built_in = sdb.view(record(row), True)
    self.assertEqual(ran_downloaded.level, "Not in database")
    self.assertIsNone(ran_downloaded.module_limit)
    self.assertEqual(ran_built_in.level, "Full")
    self.assertIsNotNone(ran_built_in.module_limit)

  def test_a_row_only_the_downloaded_database_has(self):
    import tempfile
    from pathlib import Path
    from opendbc.bluepilot_lateral.core import database
    from openpilot.bluepilot.system import database_update
    built_in = database.BUILT_IN_DATABASE
    row = first_row(SupportLevel.full, limit=True)
    source = next(r for r in built_in.rows if r.vehicle == row.vehicle)
    unknown = ("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA")
    added = replace(source, vehicle="A module added by download", pairs=(unknown,))
    downloaded = {"source": database.DOWNLOADED, "commit": "0123456789abcdef0123456789abcdef01234567",
                  "date": "2026-12-20T23:30:00-05:00", "reason": ""}
    with tempfile.TemporaryDirectory() as out:
      database.export(out, downloaded["commit"], downloaded["date"], [built_in.hash], (*built_in.rows, added))
      with mock.patch.object(database_update, "PATH", Path(out) / database.file_name()):
        v = sdb.view(record(None, strategy=unknown[0], dataFile=unknown[1], level=int(SupportLevel.full), database=downloaded), True)
        sdb.view(record(row), True)  # back to the build's own for the tests after this one
    self.assertEqual(v.level, "Full")
    self.assertIn("A module added by download", v.subline)
    self.assertIsNotNone(v.module_limit)


if __name__ == "__main__":
  unittest.main()
