"""Read a bounded, privacy-filtered accelerator diagnostic snapshot for Companion."""
import json
import os
import re
from collections import deque
from pathlib import Path

from openpilot.common.hardware.hw import Paths
from openpilot.selfdrive.ui.bp.lib.jetlink_log import SWAGLOG_PREFIX, field

MAX_FILES = 12
FILE_TAIL = 256 * 1024
MAX_ENTRIES = 12
SUPPORT_HISTORY = 5
LOG_NAME = re.compile(rf"{re.escape(SWAGLOG_PREFIX)}\d{{10}}")
SOURCES = ("jetlink", "chestnut")
CHESTNUT_ALERTS = {
  "Offroad_ChestnutNotDetected": ("USB_MISSING", "error", "Chestnut is missing from USB."),
  "Offroad_ChestnutOverheated": ("OVERHEATED", "error", "Chestnut overheated."),
  "Offroad_ChestnutPcieUnavailable": ("PCIE_UNAVAILABLE", "error", "The Chestnut GPU link is unavailable."),
  "Offroad_ChestnutModelError": ("MODEL_ERROR", "error", "The big model failed on Chestnut."),
  "Offroad_ChestnutUpdateFailed": ("FIRMWARE_FAILED", "error", "Chestnut firmware update failed."),
  "Offroad_ChestnutUsbSlow": ("USB_SLOW", "warning", "Chestnut is connected at reduced USB speed."),
  "Offroad_ChestnutBranch": ("MODEL_UNAVAILABLE", "warning", "The current software does not include a usable Chestnut model."),
}
CHESTNUT_POWER_ALERTS = {
  "Chestnut power restored. Restart the car to retry.": ("POWER_RESTORED", "warning", "Chestnut power was restored. A restart is needed to retry."),
  "Chestnut power disconnected. Check the 12V connection, then restart the car.": ("POWER_DISCONNECTED", "error", "Chestnut 12V power is disconnected."),
  "Chestnut power lost. Check the 12V connection, then restart the car.": ("POWER_LOST", "error", "Chestnut lost its 12V supply."),
}
JETLINK_FAILURES = (
  ("failed to load", "LOAD_FAILED", "JetLink failed to load."),
  ("nothing to provision over", "LINK_OPEN_FAILED", "JetLink could not open a link for provisioning."),
  ("could not open the link", "LINK_OPEN_FAILED", "JetLink could not open the host link."),
  ("provisioning failed", "PROVISIONING", "JetLink provisioning failed."),
  ("could not start the provisioning run", "PROVISIONING", "JetLink could not start provisioning."),
  ("could not fetch the large model", "MODEL_DOWNLOAD", "JetLink could not download the big model."),
  ("engine build failed", "ENGINE_BUILD", "JetLink could not build the model engine."),
  ("charge phone guard", "CHARGE_GUARD", "JetLink could not check the phone charging guard."),
  ("no state from the jetson", "HOST_STATS", "JetLink could not read Jetson status."),
  ("big-model list does not parse", "MODEL_LIST", "JetLink could not read the big-model catalog."),
  ("no jetson within", "HOST_TIMEOUT", "JetLink timed out waiting for the Jetson."),
  ("cannot listen for a phone", "PHONE_LISTENER", "JetLink could not listen for the phone."),
  ("the cable listener failed", "PHONE_LISTENER", "The JetLink phone listener failed."),
  ("was never answered", "FRAME_TIMEOUT", "The JetLink host did not answer a frame."),
  ("the host went away", "HOST_DISCONNECTED", "The JetLink host disconnected."),
  ("the link went down", "HOST_DISCONNECTED", "The JetLink connection dropped."),
  ("bouncing the gadget", "USB_RETRY", "JetLink restarted the USB device after an incomplete connection."),
)


def _entry(code, severity, message, timestamp=None):
  return {"code": code, "severity": severity, "message": message, "timestamp": timestamp}


def _log_entry(raw):
  lowered = raw.lower()
  if b"jetlink" not in lowered and b"chestnut" not in lowered and b"bp_jetson_stats" not in lowered:
    return None
  try:
    record = json.loads(raw)
  except (ValueError, RecursionError):
    return None
  if not isinstance(record, dict):
    return None
  level = str(field(record, "levelname") or field(record, "level")).lower()
  if level not in ("warning", "error", "critical"):
    return None
  severity = "warning" if level == "warning" else "error"
  created = field(record, "created")
  timestamp = int(created) if type(created) in (int, float) and 0 < created < 253402300800 else None
  msg = field(record, "msg")
  message = msg.lower() if isinstance(msg, str) else ""
  path = str(field(record, "pathname") or "").lower()
  module = str(field(record, "module") or "").lower()
  is_jetlink = (message.startswith(("jetlink:", "jetlink ", "bp_jetson_stats:")) or
                ("jetlink" in module or "/jetlink/" in path or "/jetlink_adapter/" in path))
  if is_jetlink:
    match = next(((code, description) for key, code, description in JETLINK_FAILURES if key in message), None)
    if match is None:
      if re.fullmatch(r"jetlink: the provisioning run finished \(-?[1-9]\d*\)", message):
        match = ("PROVISIONING", "JetLink provisioning exited with an error.")
        severity = "error"
      elif severity == "error":
        match = ("JETLINK_LOG", "JetLink logged an error.")
      else:
        return None
    return "jetlink", _entry(match[0], severity, match[1], timestamp)

  if module == "hardwared":
    if isinstance(msg, dict) and field(msg, "event") == "chestnut flash done" and field(msg, "error") is True:
      return "chestnut", _entry("FIRMWARE_FAILED", "error", "Chestnut firmware update failed.", timestamp)
    if message.startswith("chestnut firmware out of date"):
      return "chestnut", _entry("FIRMWARE_OUTDATED", "warning", "Chestnut firmware is out of date. An update was attempted.", timestamp)
  if module == "modeld":
    if message == "chestnut state read failed":
      return "chestnut", _entry("STATE_READ_FAILED", severity, "The model process could not read Chestnut status.", timestamp)
    exc = field(record, "exc_info")
    if message.startswith("chestnut failed with ") or (isinstance(exc, str) and "\nRuntimeError: chestnut failed with " in exc):
      return "chestnut", _entry("MODEL_ERROR", severity, "The big model failed on Chestnut.", timestamp)
  return None


def _recent_logs(root):
  entries = {source: deque(maxlen=MAX_ENTRIES) for source in SOURCES}
  readable = False
  try:
    with os.scandir(root) as folder:
      paths = sorted(item.path for item in folder if LOG_NAME.fullmatch(item.name) and item.is_file(follow_symlinks=False))
  except OSError:
    return False, entries

  for path in paths[-MAX_FILES:]:
    try:
      with open(path, "rb") as log:
        start = max(0, log.seek(0, os.SEEK_END) - FILE_TAIL)
        log.seek(start)
        lines = log.read(FILE_TAIL).splitlines()
      readable = True
      for raw in lines[1 if start else 0:]:
        if match := _log_entry(raw):
          source, entry = match
          entries[source].append(entry)
    except OSError:
      continue
  return readable, entries


def snapshot(params, root: Path | None = None):
  readable, logs = _recent_logs(Paths.swaglog_root() if root is None else root)
  alerts = []
  for key, details in CHESTNUT_ALERTS.items():
    alert = params.get(key)
    if alert is None:
      continue
    if key == "Offroad_ChestnutPcieUnavailable" and isinstance(alert, dict) and isinstance(alert.get("extra"), str):
      details = CHESTNUT_POWER_ALERTS.get(alert["extra"], details)
    alerts.append(_entry(*details))
  return {
    "revision": 1,
    "logAvailable": readable,
    "jetlink": {"entries": list(reversed(logs["jetlink"])), "alerts": []},
    "chestnut": {"entries": list(reversed(logs["chestnut"])), "alerts": alerts},
  }


def support_snapshot(params):
  data = snapshot(params)
  result = {"logAvailable": data["logAvailable"]}
  for source in SOURCES:
    grouped = {}
    for entry in data[source]["entries"]:
      code, severity, stamp = entry["code"], entry["severity"], entry["timestamp"]
      item = grouped.setdefault((code, severity), {"code": code, "severity": severity, "timestamp": stamp, "count": 0})
      item["count"] += 1
      if stamp is not None and (item["timestamp"] is None or stamp > item["timestamp"]):
        item["timestamp"] = stamp
    recent = sorted(grouped.values(), key=lambda item: item["timestamp"] or 0, reverse=True)[:SUPPORT_HISTORY]
    result[source] = {"recent": recent, "alerts": [
      {"code": item["code"], "severity": item["severity"]} for item in data[source]["alerts"]
    ]}
  return result
