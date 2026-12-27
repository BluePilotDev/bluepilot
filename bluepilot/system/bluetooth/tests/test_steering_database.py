"""Companion's Steering database document (steering_database.py): the Steering Database card's view as plain data."""
import json
import unittest
from unittest.mock import Mock

from opendbc.bluepilot_lateral.core.strategy import NO_ANSWER, STRATEGY_TABLE, UNKNOWN_DATA_FILE
from opendbc.bluepilot_lateral.host_types import LateralController, SupportLevel
from openpilot.bluepilot.selfdrive.car.ford_lateral_support import FIRMWARE_SETTING, SUPPORT_PARAM
from openpilot.selfdrive.ui.bp.lib import steering_database as card

from bluepilot.system.bluetooth import steering_database

VIN = "1FTEST00000000000"
FINGERPRINT = "FORD_TEST_CAR"


def first_row(level: SupportLevel, limit: bool | None = None):
  return next(r for r in STRATEGY_TABLE if r.level == level and r.modules and r.modules[0][1] != "*" and
              (limit is None or (r.lat_accel_limit is not None) == limit))


def record(row=None, **fields) -> dict:
  strategy, data_file = row.modules[0] if row is not None else ("", "")
  calibration = row.calibrations[0] if row is not None and row.calibrations else ""
  base = {"vin": VIN, "fingerprint": FINGERPRINT, "matchedBy": "fw", "fuzzy": False, "active": True,
          "controller": int(LateralController.firmware), "firmwareSetting": True,
          "level": int(row.level if row is not None else SupportLevel.fallback), "reason": "", "pathAngle": False,
          "strategy": strategy, "dataFile": data_file, "calibration": calibration, "otaCounter": "", "fromLastAnswer": False,
          "degradedReason": "", "dashcamOnly": False, "passive": False}
  return {**base, **fields}


def params(saved: dict | None, tuning: bool = True, metric: bool = False) -> Mock:
  store = Mock()
  store.get.side_effect = lambda key: saved if key == SUPPORT_PARAM else None
  store.get_bool.side_effect = lambda key: {FIRMWARE_SETTING: tuning, "IsMetric": metric}.get(key, False)
  return store


class TestSteeringDatabaseDocument(unittest.TestCase):
  def test_a_module_in_the_database(self):
    row = first_row(SupportLevel.full, limit=True)
    saved = record(row)
    document = steering_database.snapshot(params(saved))
    shown = card.view(saved, True)
    self.assertEqual(document["revision"], 1)
    self.assertTrue(document["recorded"] and document["tuning"])
    self.assertEqual((document["level"], document["levelTone"]), ("Full", card.GOOD))
    self.assertEqual((document["steers"], document["steersTone"]), ("Database", card.GOOD))
    # the card's line under its title, as its two halves
    self.assertIsNone(document["note"])
    self.assertEqual((document["vehicle"], document["module"]), (row.vehicle, saved["strategy"]))
    self.assertEqual(shown.subline, f"{document['vehicle']}   {document['module']}")
    self.assertEqual(document["steps"], [{"label": step.label, "state": step.state} for step in shown.steps])
    self.assertEqual([step["state"] for step in document["steps"]], [card.DONE] * 3)
    self.assertEqual(document["tiles"], [{"label": tile.label, "value": tile.value, "tone": tile.tone} for tile in shown.tiles])
    self.assertEqual(document["moduleLimit"], {"speedsKph": list(row.lat_accel_limit.speeds_kph),
                                               "latAccel": list(row.lat_accel_limit.lat_accel)})
    self.assertEqual(document["noRowLimit"], {"speedsKph": list(shown.no_row_limit.speeds_kph),
                                              "latAccel": list(shown.no_row_limit.lat_accel)})
    self.assertEqual(document["chartMaxKph"], card.CHART_MAX_KPH)
    self.assertEqual((document["detected"], document["detectedCar"]), ([], FINGERPRINT))
    # the chart's speed axis follows the comma's units
    self.assertFalse(document["metric"])
    self.assertTrue(steering_database.snapshot(params(saved, metric=True))["metric"])

  def test_a_module_without_a_limit_has_no_chart(self):
    document = steering_database.snapshot(params(record(first_row(SupportLevel.full, limit=False))))
    self.assertIsNone(document["moduleLimit"])
    self.assertIsNotNone(document["noRowLimit"])

  def test_a_module_the_database_has_no_row_for_lists_what_it_answered(self):
    row = first_row(SupportLevel.full)
    saved = record(None, strategy=row.modules[0][0], dataFile="NOT-A-DATA-FILE", calibration="NOT-A-CALIBRATION",
                   otaCounter="0a01", reason=UNKNOWN_DATA_FILE, controller=int(LateralController.classic))
    document = steering_database.snapshot(params(saved))
    self.assertEqual((document["level"], document["levelTone"]), ("Not in database", card.WARN))
    self.assertEqual((document["vehicle"], document["module"]), ("", saved["strategy"]))
    self.assertIsNone(document["note"])
    self.assertIsNone(document["moduleLimit"])
    self.assertEqual([part["read"] for part in document["detected"]],
                     ["Strategy (F188)", "Data file (F10A)", "Calibration (F124)", "OTA counter (D02B)"])
    self.assertEqual([part["value"] for part in document["detected"]],
                     [saved["strategy"], "NOT-A-DATA-FILE", "NOT-A-CALIBRATION", "0A01"])
    self.assertEqual([(part["database"], part["tone"]) for part in document["detected"][:2]],
                     [("Known", card.GOOD), ("Unknown", card.WARN)])
    self.assertEqual(document["detectedCar"], FINGERPRINT)

  def test_before_the_first_start_there_is_a_note_and_no_car(self):
    for saved in (None, {}, "not a record"):
      with self.subTest(saved=saved):
        document = steering_database.snapshot(params(saved, tuning=False))
        self.assertFalse(document["recorded"] or document["tuning"])
        self.assertEqual(document["level"], "Not read")
        self.assertEqual(document["note"], {"text": "Shown after the car starts with this software", "tone": card.IDLE})
        self.assertEqual((document["vehicle"], document["module"], document["detectedCar"], document["detected"]), ("", "", "", []))

  def test_a_notice_replaces_the_vehicle_line(self):
    row = first_row(SupportLevel.full)
    cases = {
      "Degraded on the last drive: lost the module": record(row, degradedReason="lost the module"),
      "Database Tuning applies at the next car start": record(row, firmwareSetting=False, controller=int(LateralController.classic)),
      "The steering module is read again at the next start": record(None, reason=NO_ANSWER),
    }
    for text, saved in cases.items():
      with self.subTest(text=text):
        document = steering_database.snapshot(params(saved))
        self.assertEqual(document["note"], {"text": text, "tone": card.WARN})

  def test_the_saved_setting_is_read_now(self):
    row = first_row(SupportLevel.full)
    saved = record(row, firmwareSetting=False, controller=int(LateralController.classic))
    self.assertEqual(steering_database.snapshot(params(saved, tuning=False))["steps"][0], {"label": "Tuning off", "state": card.WAIT})
    self.assertEqual(steering_database.snapshot(params(saved, tuning=True))["steps"][0], {"label": "Next start", "state": card.WAIT})

  def test_the_vin_never_leaves_and_the_document_is_plain_json(self):
    for row in STRATEGY_TABLE:
      if not row.modules or row.modules[0][1] == "*":
        continue
      with self.subTest(vehicle=row.vehicle):
        text = json.dumps(steering_database.snapshot(params(record(row))), allow_nan=False)
        self.assertNotIn(VIN, text)
        self.assertLess(len(text), 8_000)

  def test_it_only_reads(self):
    store = params(record(first_row(SupportLevel.full)))
    steering_database.snapshot(store)
    self.assertEqual({name for name, _, _ in store.method_calls}, {"get", "get_bool"})


if __name__ == "__main__":
  unittest.main()
