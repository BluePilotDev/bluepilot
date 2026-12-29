"""Companion's Steering database page: what the comma 3X's Steering Database card shows, as plain data.

Read only. It reads the FordLateralSupport record that car start wrote and the saved "Database Tuning" setting, and
passes both through the card's own view (openpilot/selfdrive/ui/bp/lib/steering_database.py), so the phone and the
comma's screen say the same thing. The comma's unit setting goes along for the chart's speed axis. Nothing is written
and nothing is asked of the car.

The record holds the car's VIN. The view does not, and only the view's fields are sent: the level, the checks, who
steered, the database's numbers and limit for the module, and the module's part numbers with the car's fingerprint.
"""
from dataclasses import asdict

REVISION = 1


def _limit(limit) -> dict | None:
  return None if limit is None else {"speedsKph": list(limit.speeds_kph), "latAccel": list(limit.lat_accel)}


def snapshot(params) -> dict:
  """The document command session.STEERING_DATABASE returns.

  recorded: a start has been recorded with this software. tuning: "Database Tuning" as saved now, which can differ
  from the record's until the next start. note: what the card writes under its title when that line is not the
  vehicle and part number (before the first start, a degraded drive, a setting that waits for the next start).
  vehicle and module: that line's two halves, empty where the database has no row or the module gave no answer.
  metric: the comma shows km/h, so the card's chart does.
  """
  from opendbc.bluepilot_lateral.core.strategy import PscmIdentity, match_strategy
  from openpilot.bluepilot.selfdrive.car.ford_lateral_support import FIRMWARE_SETTING, SUPPORT_PARAM
  from openpilot.selfdrive.ui.bp.lib import steering_database as card

  record = params.get(SUPPORT_PARAM)
  record = record if isinstance(record, dict) and record else None
  tuning = bool(params.get_bool(FIRMWARE_SETTING))
  shown = card.view(record, tuning)  # first: it decides which database the row below is looked up in

  vehicle = module = ""
  if record is not None:
    module = str(record.get("strategy") or "")
    row = match_strategy(PscmIdentity(strategy=module, data_file=str(record.get("dataFile") or ""),
                                      calibration=str(record.get("calibration") or ""))).row
    vehicle = row.vehicle if row is not None else ""
  # the card's line under its title is the vehicle and part number only on a recorded start with nothing to say
  plain = record is not None and shown.subline_tone == card.IDLE
  return {
    "revision": REVISION,
    "recorded": record is not None,
    "tuning": tuning,
    "level": shown.level,
    "levelTone": shown.level_tone,
    "note": None if plain else {"text": shown.subline, "tone": shown.subline_tone},
    "vehicle": vehicle,
    "module": module,
    "steers": shown.steers,
    "steersTone": shown.steers_tone,
    "steps": [asdict(step) for step in shown.steps],
    "tiles": [asdict(tile) for tile in shown.tiles],
    "moduleLimit": _limit(shown.module_limit),
    "noRowLimit": _limit(shown.no_row_limit),
    "chartMaxKph": card.CHART_MAX_KPH,
    "metric": bool(params.get_bool("IsMetric")),
    "detected": [asdict(part) for part in shown.detected],
    "detectedCar": shown.detected_car,
  }
