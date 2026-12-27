"""
BluePilot: how this Ford is steered, kept for the settings pages and for the next start.

The lateral library decides at car start how it steers a Ford, from the part numbers its steering
module answers (opendbc/bluepilot_lateral/core/strategy.py). This module keeps that decision in one
param, FordLateralSupport, so that:
  - the settings pages can show it, parked or driving (support_row);
  - the next start can tell that the module's software changed since this one: Ford changes it over
    the air and at the dealer. The old and new part numbers are logged;
  - the driver is told, in an offroad alert, when the module's software changed or when the car is on
    the fallback, and is asked for a route when the software isn't in the table yet. The alert is gone
    at the next start, seen or not, so the fallback is told on its first FALLBACK_NOTICE_STARTS
    starts; the settings row says it for as long as it applies.

The record also gives back what the module last answered: a module that misses the start-up read (one that wakes late
after the engine is cranked) is steered by the part numbers it last answered on this car (the library's
fill_from_last_answer, at car init, by VIN).

card calls record_start once per start. During a drive the publisher calls record_degraded when the
library's health check changes its mind.
"""
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from opendbc.bluepilot_lateral.layer.health import NOT_CONFIGURED_REASON
from opendbc.bluepilot_lateral.core.strategy import NO_ANSWER, PscmIdentity, UNKNOWN_DATA_FILE, UNKNOWN_STRATEGY
from opendbc.bluepilot_lateral.host_types import LateralController, SupportLevel
from opendbc.bluepilot_lateral.params.manifest import SETTINGS, STARTUP_KEYS
from openpilot.bluepilot.system.database_update import day, remove_kept
try:
  # NOT_NEWER: a kept file the build has caught up with (after a BluePilot update): the build's own is used, as designed
  from opendbc.bluepilot_lateral.core.database import BUILT_IN, DOWNLOADED, NOT_NEWER
except ImportError:  # a library that downloads nothing
  BUILT_IN, DOWNLOADED, NOT_NEWER = "built-in", "downloaded", None

SUPPORT_PARAM = "FordLateralSupport"
FIRMWARE_SETTING = "FordPrefFirmwareLateral"
# firmware control steered this car at its last start: the settings pages and sunnylink grey the lateral tuning out
FIRMWARE_ACTIVE_PARAM = "FordLateralFirmwareActive"
NOTICE_ALERT = "Offroad_FordLateralSupport"  # cleared by the next onroad transition (params_keys.h)

PART_NUMBERS = ("strategy", "dataFile", "calibration")
LEVEL_NAMES = {SupportLevel.fallback: "Fallback", SupportLevel.curvature: "Curvature", SupportLevel.full: "Full",
               SupportLevel.not_supported: "Not supported"}
MATCHED_BY = {"can": "CAN messages", "fw": "module software", "fixed": "your selection"}
FALLBACK_NOTICE_STARTS = 3  # starts on which one fallback notice is shown
READ_AGAIN_HINT = "The steering module is read again at the next start"

# the database car start read (the library's match.database, bluepilot_lateral core/database.py): "built-in" or
# "downloaded", a downloaded one's library commit and date, and why a downloaded file was refused
DATABASE_FIELDS = ("source", "commit", "date", "reason")
BUILT_IN_DATABASE = {"source": BUILT_IN, "commit": "", "date": "", "reason": ""}  # a library that downloads nothing
NOT_IN_DATABASE_VALUE = "Not in the database yet: report, then update"
NOT_IN_DATABASE = ("This steering module is not in the database yet: report it with Report Firmware Status, then use " +
                   "Update Database once it has been added. The new database applies at the next car start.")

_stored: dict | None = None  # this start's record as record_start stored it, for record_degraded


def _parts(record: dict) -> str:
  """The part numbers of a record, for people."""
  if not record.get("strategy"):
    return "no answer"
  named = [record["strategy"], record.get("dataFile") or "no data file"]
  if record.get("calibration"):
    named.append(record["calibration"])
  return " / ".join(named)


def start_record(CP, status, firmware_setting: bool = False, database=None) -> dict:
  """This start, from CarParams and the library's status (BluePilotLateral.status()). firmware_setting: "Firmware
  Lateral Control" was on at car init. database: the library's match.database (None: a library without it)."""
  identity = PscmIdentity.from_car_fw(CP.carFw)
  return {
    "vin": str(CP.carVin),
    "fingerprint": str(CP.carFingerprint),
    "matchedBy": str(CP.fingerprintSource),
    "fuzzy": bool(CP.fuzzyFingerprint),
    "active": bool(status.active),
    # who steers (LateralController): comma's stock code, BluePilot's own lateral, or firmware control
    "controller": int(getattr(status, "controller", LateralController.firmware if status.active else LateralController.stock)),
    "firmwareSetting": bool(firmware_setting),
    "level": int(status.supportLevel),
    "reason": str(status.supportReason),
    "pathAngle": bool(status.pathAngleEnabled),
    "strategy": identity.strategy,
    "dataFile": identity.data_file,
    "calibration": identity.calibration,
    "otaCounter": identity.ota_counter,
    # the module didn't answer at this start: its part numbers are the ones it last answered (fill_from_last_answer)
    "fromLastAnswer": identity.from_last_answer,
    "degradedReason": "",
    # what the car gets, whatever its row: card makes a car passive (no steering, safety noOutput) when openpilot runs it
    # as a dashcam (CP.dashcamOnly, set by the car interface) or when openpilot isn't enabled, before record_start
    "dashcamOnly": bool(CP.dashcamOnly),
    "passive": bool(CP.passive),
    "database": BUILT_IN_DATABASE if database is None else {k: str(getattr(database, k)) for k in DATABASE_FIELDS},
  }


def compare_with_last(record: dict, last: dict | None) -> tuple[dict, str]:
  """What to store for this start, and the notice to show ("" for none).

  The part numbers kept are the last ones the module answered: a start without an answer isn't a
  change of software. A change is told on the start that finds it. The fallback is told on its first
  FALLBACK_NOTICE_STARTS starts, and again when what there is to say about it changes."""
  last = last if last and last.get("vin") == record["vin"] else {}
  answered = bool(record["strategy"] and record["dataFile"])
  known = {k: last.get(k, "") for k in (*PART_NUMBERS, "otaCounter")}
  changed = answered and bool(known["strategy"]) and any(known[k] != record[k] for k in PART_NUMBERS)

  fallback = ""
  # with firmware control on, a module without a row of its own runs BluePilot's own lateral, with its tuning (with it
  # off, every module does, by choice: nothing to tell); a passive car (a dashcam, or openpilot not enabled) runs no code
  # at all, so nothing is told about the fallback
  if record["level"] == SupportLevel.fallback and record.get("firmwareSetting") and not record.get("passive") and \
     record.get("controller") == LateralController.classic:
    fallback = f"Database Tuning can't steer this car, so BluePilot's own lateral does: {record['reason']} ({_parts(record)})."
    if record["reason"] in (UNKNOWN_STRATEGY, UNKNOWN_DATA_FILE):
      fallback += " Please upload a route from this drive so this software can be added."
    elif record["reason"] == NO_ANSWER:
      fallback += f" {READ_AGAIN_HINT}."

  lines = []
  if changed:
    lines.append(f"The steering module's software changed since the last drive: {_parts(known)} before, {_parts(record)} now.")
  told = int(last.get("fallbackNoticeStarts", 0)) if fallback == last.get("fallbackNotice", "") else 0
  if fallback and told < FALLBACK_NOTICE_STARTS:
    lines.append(fallback)
    told += 1

  stored = dict(record)
  if not answered:
    stored.update(known)
  stored["fallbackNotice"] = fallback
  stored["fallbackNoticeStarts"] = told
  stored["changedFrom"] = {k: known[k] for k in PART_NUMBERS} if changed else None
  return stored, " ".join(lines)


def record_start(CI, params: Params) -> None:
  """At every car start, for a car with the lateral library: store this start, log a change of part
  numbers with the old and the new, and show the notice if there is a new one."""
  global _stored
  bp = getattr(getattr(CI, "CC", None), "bp", None)
  if bp is None or not hasattr(bp, "status"):
    return
  record = start_record(CI.CP, bp.status(), bool(params.get_bool(FIRMWARE_SETTING)), getattr(getattr(bp, "match", None), "database", None))
  if refused := record["database"]["reason"]:
    # car start refused the file kept: say why once, and remove it (never raises), so the next start is the build's own
    (cloudlog.info if refused == NOT_NEWER else cloudlog.warning)(f"BluePilot: the downloaded database was not used: {refused}")
    remove_kept()
  params.put_bool(FIRMWARE_ACTIVE_PARAM, record["controller"] == LateralController.firmware, block=True)
  last = params.get(SUPPORT_PARAM)
  stored, notice = compare_with_last(record, last)
  if stored["changedFrom"] is not None:
    cloudlog.event("BluePilot steering module changed", old=stored["changedFrom"],
                   new={k: record[k] for k in PART_NUMBERS}, otaCounter=record["otaCounter"])
  cloudlog.event("BluePilot steering support", **{k: v for k, v in stored.items() if k != "vin"})
  params.put(SUPPORT_PARAM, stored, block=True)
  _stored = stored
  if notice:
    from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert  # card only: the settings pages import this module too
    set_offroad_alert(NOTICE_ALERT, True, notice)


def record_degraded(params: Params, reason: str) -> dict | None:
  """During a drive: the health check's reason, when it changes ("" when it clears). Returns the
  record as stored, or None before a start was recorded. The write doesn't wait for the disk: this
  runs in card's loop."""
  if _stored is not None and _stored["degradedReason"] != reason:
    _stored["degradedReason"] = reason
    params.put(SUPPORT_PARAM, _stored)
  return _stored


def tuning_grayed(params: Params) -> bool:
  """The BluePilot lateral tuning is grayed out: "Database Tuning" is on and firmware control steered this car
  at its last start (its module has a row). With the setting on and no row, BluePilot's own lateral steers by the
  tuning, so it stays editable."""
  return bool(params.get_bool(FIRMWARE_SETTING) and params.get_bool(FIRMWARE_ACTIVE_PARAM))


# the settings that choose who steers: read at car start, so the settings pages change them only offroad
OFFROAD_ONLY_KEYS = ("FordPrefFirmwareLateral", "disable_BP_lat_UI")
OFFROAD_ONLY_REASON = "Change it offroad: it is read when the car starts."


def setting_description(key: str) -> str:
  """A setting's description as the lateral library words it (params/manifest.py), for the settings pages."""
  return next(s.description for s in SETTINGS if s.key == key)


def setting_label(key: str) -> str:
  """A setting's name as the lateral library words it (params/manifest.py), for the settings pages."""
  return next(s.label for s in SETTINGS if s.key == key)


# the row with "Database Tuning" off, for a module the database has
DATABASE_HAS_MODULE = (f"BluePilot's database has this steering module: {setting_label(FIRMWARE_SETTING)} can be turned on " +
                       "in the lateral settings, offroad, and applies at the next start.")


def restart_notice(key: str, started: bool) -> tuple[str, str] | None:
  """The popup a settings page shows when a setting read only at car start (the panda is told then) changes:
  (title, text), or None for any other setting. started: the car is on, so it keeps steering the way it started."""
  if key not in STARTUP_KEYS:
    return None
  label = setting_label(key)
  if started:
    return ("Restart the car to finish",
            f"The change to {label} applies the next time the car starts. Until then the car keeps steering the way it " +
            "started: park, turn the car off, then start it again.")
  return "Applies at the next start", f"The change to {label} applies the next time you start the car."


def database_row(record: dict | None) -> tuple[str, str]:
  """The Database Tuning heading: (which database the car ran at its last start, what to know about it). A steering
  module the database has no row for is told to report, then update."""
  if not record:
    return "Not read yet", "Shown after the car has been started once with this software."
  database = record.get("database") or BUILT_IN_DATABASE
  if database["source"] == DOWNLOADED:
    value = f"Downloaded {day(database['date'])} ({database['commit'][:7]})"
    lines = [f"The car runs the database downloaded with Update Database, of {day(database['date'])}."]
  else:
    value = "Built in"
    lines = ["The car runs the database built into this BluePilot version."]
  if database["reason"]:  # at that start only: the file was removed then
    lines.append(f"The downloaded database was not used: {database['reason']}.")
  if record.get("reason") in (UNKNOWN_STRATEGY, UNKNOWN_DATA_FILE):
    value = NOT_IN_DATABASE_VALUE
    lines.append(NOT_IN_DATABASE)
  return value, " ".join(lines)


def support_row(record: dict | None) -> tuple[str, str]:
  """The settings row: (value, description)."""
  if not record:
    return "Not read yet", "Shown after the car has been started once with this software."
  if record.get("passive"):
    # nothing steers this car, whatever its row says: openpilot runs it as a dashcam, or isn't enabled
    if record.get("dashcamOnly"):
      value = "Not steered (dashcam only)"
      lines = ["openpilot runs this car as a dashcam only: it doesn't steer it."]
    else:
      value = "Not steered"
      lines = ["openpilot isn't enabled on this device: it doesn't steer the car."]
    if record["level"] != SupportLevel.fallback:
      level = LEVEL_NAMES.get(record["level"], "Fallback")
      lines.append(f"BluePilot's database has this steering module ({level}), used only where openpilot steers the car.")
  elif not record["active"]:
    value = "Off"
    lines = ["BluePilot lateral control is disabled: openpilot's stock Ford command steers."]
  elif record.get("controller") == LateralController.classic and not record.get("firmwareSetting"):
    # firmware control off: BluePilot's own lateral steers every car; the row is read and shown
    value = "BluePilot lateral"
    level = LEVEL_NAMES.get(record["level"], "Fallback")
    lines = ["Database Tuning is off: BluePilot's own lateral steers, with its tuning.",
             f"Database: {level} ({record['reason']})."]
    if record["level"] in (SupportLevel.curvature, SupportLevel.full):
      lines.append(DATABASE_HAS_MODULE)
  elif record["level"] == SupportLevel.fallback or record.get("controller") == LateralController.classic:
    # firmware control on, and no row of its own: BluePilot's own lateral steers, with its tuning
    value = LEVEL_NAMES[SupportLevel.fallback]
    lines = [record["reason"] + ".", "BluePilot's own lateral steers this car, with its tuning."]
  else:
    value = LEVEL_NAMES.get(record["level"], "Fallback")
    lines = [record["reason"] + "."]
    if record["level"] in (SupportLevel.curvature, SupportLevel.full):
      lines.append("Steers by curvature and path angle." if record.get("pathAngle") else "Steers by curvature.")
  if record.get("degradedReason") == NOT_CONFIGURED_REASON:
    # the module answered Denied: lane centering not configured on this truck, or a fault the module latched for that drive
    value = "Lane centering denied by the steering module"
    lines.append(f"On the last drive: {record['degradedReason']}.")
  elif record.get("degradedReason"):
    value += ", degraded"
    lines.append(f"Degraded on the last drive: {record['degradedReason']}.")
  lines.append(f"Steering module: {_parts(record)}.")
  if record.get("fromLastAnswer"):
    lines.append("The steering module didn't answer at this start: these are the part numbers it last answered on this car.")
  elif not record.get("strategy"):
    lines.append(f"{READ_AGAIN_HINT}.")
  matched = MATCHED_BY.get(record["matchedBy"], record["matchedBy"])
  lines.append(f"Car: {record['fingerprint']}, matched by {matched}{' (closest match)' if record['fuzzy'] else ''}.")
  return value, " ".join(lines)
