"""
BluePilot: what the comma 3X's Steering Database card shows (selfdrive/ui/bp/widgets/steering_database_card.py draws
it), at the bottom of the BluePilot panel while "Database Tuning" is on: how this car was steered at its last start,
the checks that decided it, and the numbers BluePilot's database holds for its steering module. For software the
database has no row for, what the module answered instead, read by read, and which of its part numbers the database
knows.

From the FordLateralSupport record that card writes at each start (bluepilot/selfdrive/car/ford_lateral_support.py)
and the database row for the part numbers in it (the lateral library's match_strategy), looked up in the database that
start used: the UI process never runs car init, so view() points the library at it (_follow; the UI process only).

The UI fonts carry ASCII and a few symbols (application.EXTRA_FONT_CHARS): no middle dot, superscript or ellipsis.
"""
from dataclasses import dataclass

from opendbc.bluepilot_lateral.core import module_tables
from opendbc.bluepilot_lateral.core.database import DOWNLOADED
from opendbc.bluepilot_lateral.core.strategy import ANY_DATA_FILE, NO_ANSWER, STRATEGY_TABLE, PscmIdentity, StrategyRow, \
  match_strategy, use_database
from opendbc.bluepilot_lateral.host_types import LateralController, SupportLevel
from openpilot.bluepilot.system import database_update

NO_VALUE = "–"
NOT_ANSWERED = "No answer"
GRAVITY = 9.81

# a step's state, and the tones the card colors by
DONE, FAIL, WAIT, TODO = 'done', 'fail', 'wait', 'todo'
GOOD, INFO, WARN, BAD, IDLE = 'good', 'info', 'warn', 'bad', 'idle'
STEP_TONES = {DONE: GOOD, FAIL: BAD, WAIT: WARN, TODO: IDLE}

# what a row's numbers rest on (the library's core/strategy.py StrategyRow.evidence)
EVIDENCE = {'confirmed': "Confirmed", 'read': "Calibration", 'unread': "Not read"}
# the speed the chart runs to, km/h (100 mph): the modules' limits all hold to here or fall within it
CHART_MAX_KPH = 160.


@dataclass(frozen=True)
class Step:
  label: str                      # short: a step has about a third of the row at 40 px
  state: str


@dataclass(frozen=True)
class Tile:
  label: str
  value: str
  tone: str = IDLE


@dataclass(frozen=True)
class Limit:
  """A lateral acceleration limit by speed: km/h and m/s^2, read straight between the points."""
  speeds_kph: tuple[float, ...]
  lat_accel: tuple[float, ...]


@dataclass(frozen=True)
class Part:
  """A row of the detected module's table: one read, what the module answered to it, and what the database knows of
  the answer."""
  read: str                       # the read and its identifier
  value: str                      # the part number, or NOT_ANSWERED
  database: str
  tone: str = IDLE


@dataclass(frozen=True)
class View:
  level: str                      # the pill: the module's place in the database
  level_tone: str
  subline: str                    # the vehicle and part number, or what to do
  subline_tone: str
  steps: tuple[Step, ...]         # the three checks, in order
  steers: str                     # who steered at the last start
  steers_tone: str
  tiles: tuple[Tile, ...]         # four
  module_limit: Limit | None      # the module's own limit; None: no chart
  no_row_limit: Limit             # what the planner uses for a module without a row
  detected: tuple[Part, ...] = ()  # the module's answers, for software without a row; empty: no table
  detected_car: str = ""          # the car's fingerprint, over that table


_followed: tuple | None = None  # the database this process looks rows up in: (downloaded, commit) of the record's


def _follow(record: dict | None) -> None:
  """The UI process never runs car init: look rows up in the database the record says car start used (the file kept,
  for a downloaded one), as card's process did."""
  global _followed
  database = (record or {}).get("database") or {}
  key = (database.get("source") == DOWNLOADED, database.get("commit"))
  if key != _followed:
    _followed = key
    # ponytail: after Update Database and before the next start, the file kept is newer than the one that start read
    use_database(database_update.kept_path() if key[0] else None)


def _row(record: dict) -> StrategyRow | None:
  identity = PscmIdentity(strategy=str(record.get("strategy") or ""), data_file=str(record.get("dataFile") or ""),
                          calibration=str(record.get("calibration") or ""))
  return match_strategy(identity).row


def _level(record: dict | None, row: StrategyRow | None) -> tuple[str, str]:
  if record is None:
    return "Not read", IDLE
  level = record.get("level", SupportLevel.fallback)
  if level == SupportLevel.full:
    return "Full", GOOD
  if level == SupportLevel.curvature:
    return "Curvature", INFO
  if level == SupportLevel.not_supported:
    return "Unsupported", BAD
  if record.get("reason") == NO_ANSWER:
    return "No answer", BAD
  return ("Not yet supported", WARN) if row is not None else ("Not in database", WARN)


def _steps(record: dict | None, setting_on: bool) -> tuple[Step, ...]:
  if record is None:
    return Step("Next start", WAIT), Step("Module read", TODO), Step("In database", TODO)
  if not record.get("active", True):
    first = Step("BP lateral off", FAIL)
  elif record.get("firmwareSetting"):
    first = Step("Tuning on", DONE)
  else:
    first = Step("Next start" if setting_on else "Tuning off", WAIT)

  if not (record.get("strategy") and record.get("dataFile")):
    return first, Step("No answer", FAIL), Step("In database", TODO)
  second = Step("Last answer", WAIT) if record.get("fromLastAnswer") else Step("Module read", DONE)

  level = record.get("level", SupportLevel.fallback)
  if level in (SupportLevel.full, SupportLevel.curvature):
    third = Step("In database", DONE)
  elif level == SupportLevel.not_supported:
    third = Step("No centering", FAIL)
  else:
    third = Step("Not yet" if _row(record) is not None else "Unknown", FAIL)
  return first, second, third


def _steers(record: dict | None) -> tuple[str, str]:
  if record is None:
    return NO_VALUE, IDLE
  if record.get("passive"):
    return ("Dashcam" if record.get("dashcamOnly") else "Not steered"), IDLE
  controller = record.get("controller", LateralController.classic)
  if controller == LateralController.firmware:
    return "Database", GOOD
  if controller == LateralController.stock:
    return "Stock", IDLE
  return "BP lateral", INFO


def _subline(record: dict | None, row: StrategyRow | None, setting_on: bool) -> tuple[str, str]:
  if record is None:
    return "Shown after the car starts with this software", IDLE
  if record.get("degradedReason"):
    return "Degraded on the last drive: " + str(record["degradedReason"]), WARN
  if setting_on and not record.get("firmwareSetting") and record.get("active", True):
    return "Database Tuning applies at the next car start", WARN
  if not record.get("strategy"):
    return "The steering module is read again at the next start", WARN
  vehicle = row.vehicle if row is not None else "Unknown module"
  return f"{vehicle}   {record['strategy']}", IDLE


def _tiles(row: StrategyRow | None) -> tuple[Tile, ...]:
  if row is None:
    return Tile("Path angle", NO_VALUE), Tile("Quick engage", NO_VALUE), Tile("Peak limit", NO_VALUE), Tile("Evidence", NO_VALUE)
  limit = row.lat_accel_limit
  peak = f"{max(limit.lat_accel) / GRAVITY:.2f} g" if limit is not None else "Not read"
  evidence = EVIDENCE.get(row.evidence, row.evidence)
  return (
    Tile("Path angle", "On" if row.path_angle else "Off", GOOD if row.path_angle else IDLE),
    Tile("Quick engage", "Yes" if row.takes_frame_at_once else "No", GOOD if row.takes_frame_at_once else IDLE),
    Tile("Peak limit", peak, INFO if limit is not None else IDLE),
    Tile("Evidence", evidence, GOOD if row.evidence == 'confirmed' else IDLE),
  )


def _detected(record: dict | None, row: StrategyRow | None) -> tuple[Part, ...]:
  """What the steering module answered, for software the database has no row for (none with a row, or before the first
  read): each read, its part number, and whether the database knows it, so the part that misses can be read off the
  screen. The database is keyed on the strategy and data file together; the calibration is checked only where a row
  of that pair lists calibrations, and the OTA counter isn't used."""
  if record is None or row is not None:
    return ()
  strategy, data_file, calibration = (str(record.get(k) or "") for k in ("strategy", "dataFile", "calibration"))
  ota_counter = str(record.get("otaCounter") or "").upper()
  # ponytail: the build's own table, a downloaded database's when it lacks the module too: Known / Unknown can differ
  with_strategy = [r for r in STRATEGY_TABLE if strategy and strategy in r.strategies]
  with_pair = [r for r in with_strategy if data_file and ((strategy, data_file) in r.modules or (strategy, ANY_DATA_FILE) in r.modules)]
  listed = [c for r in with_pair for c in r.calibrations]

  if not strategy:
    strategy_part = Part("Strategy (F188)", NOT_ANSWERED, NO_VALUE)
  elif strategy in {s for s, _, _ in match_strategy(PscmIdentity(strategy=strategy)).database.superseded}:
    strategy_part = Part("Strategy (F188)", strategy, "Older level", WARN)
  else:
    strategy_part = Part("Strategy (F188)", strategy, *(("Known", GOOD) if with_strategy else ("Unknown", WARN)))

  if not data_file:
    data_file_part = Part("Data file (F10A)", NOT_ANSWERED, NO_VALUE)
  else:
    data_file_part = Part("Data file (F10A)", data_file, *(("Known", GOOD) if with_pair else ("Unknown", WARN)))

  if not calibration:
    calibration_part = Part("Calibration (F124)", NOT_ANSWERED, NO_VALUE)
  elif not listed:
    calibration_part = Part("Calibration (F124)", calibration, "Not checked")
  else:
    calibration_part = Part("Calibration (F124)", calibration, *(("Known", GOOD) if calibration in listed else ("Unknown", WARN)))

  return strategy_part, data_file_part, calibration_part, Part("OTA counter (D02B)", ota_counter or NOT_ANSWERED, "Not used")


def view(record: dict | None, setting_on: bool) -> View:
  """record: the FordLateralSupport param (None before the first start with this software). setting_on: "Database
  Tuning" as saved now, which can differ from the record's until the next start. Not pure: it points this process's
  library at the database the record says that start used (_follow)."""
  record = record if isinstance(record, dict) and record else None
  _follow(record)
  row = _row(record) if record is not None else None
  level, level_tone = _level(record, row)
  subline, subline_tone = _subline(record, row, setting_on)
  steers, steers_tone = _steers(record)
  module_limit = None
  if row is not None and row.lat_accel_limit is not None:
    module_limit = Limit(tuple(row.lat_accel_limit.speeds_kph), tuple(row.lat_accel_limit.lat_accel))
  fallback = module_tables.LIMIT_FALLBACK_CURVE_SPEED
  return View(level=level, level_tone=level_tone, subline=subline, subline_tone=subline_tone,
              steps=_steps(record, setting_on), steers=steers, steers_tone=steers_tone, tiles=_tiles(row),
              module_limit=module_limit, no_row_limit=Limit(tuple(fallback.speeds_kph), tuple(fallback.lat_accel)),
              detected=_detected(record, row), detected_car=str(record.get("fingerprint") or "") if record is not None else "")


def at(limit: Limit, kph: float) -> float:
  """The limit at a speed, m/s^2."""
  xs, ys = limit.speeds_kph, limit.lat_accel
  if kph <= xs[0]:
    return ys[0]
  for i in range(1, len(xs)):
    if kph <= xs[i]:
      return ys[i - 1] + (ys[i] - ys[i - 1]) * (kph - xs[i - 1]) / (xs[i] - xs[i - 1])
  return ys[-1]
