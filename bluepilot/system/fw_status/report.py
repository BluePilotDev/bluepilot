"""BluePilot: "Report Firmware Status", sent from the Database Tuning heading of the lateral settings to the BluePilot
developers.

The steering module's part numbers (strategy F188, data file F10A, calibration F124) key its row in BluePilot's
firmware tuning table. Ford's firmware query asks them at every start (opendbc car/ford/values.py), so they are in
CarParams.carFw. The button sends them with the car's fingerprint, the other modules' software part numbers, the
first 12 characters of the VIN (model, year, plant: the serial is left out) and the dongle ID, as one event to the
fw-status project on BluePilot's GlitchTip. A checker next to GlitchTip compares the steering module against the
table and posts the misses to Discord.

Only "CarParams" is read, not "CarParamsPersistent": it is cleared at every manager start, so what it holds was
written by this build since this boot, with all three part numbers asked. A persistent copy from before an update
would lack F10A and F124 and report every car as a miss.

No SDK: one envelope is posted with requests, so the HTTP status says whether it arrived and nothing is trimmed
(the crash client's max_value_length is 1024). Nothing is queued: with no internet the button says so and the
driver presses it again later.
"""
import json
import os
import re
import time
import uuid
from datetime import datetime, UTC
from urllib.parse import urlsplit

FW_STATUS_DSN = "https://e0b6abb5b797478f9bfa53e52700b1b9@glitchtip.bluepilot.dev/2"
SCHEMA = 1
TIMEOUT_S = 10.
PSCM_ADDR = 0x730
READ_DATA_BY_IDENTIFIER = 0x22
PSCM_DIDS = {0xF188: "strategy", 0xF10A: "dataFile", 0xF124: "calibration"}
PART_NUMBER_DIDS = {0xF188: "F188", 0xF10A: "F10A", 0xF124: "F124"}  # the identifiers whose answers are part numbers
VIN_KEPT = 12  # WMI, vehicle descriptor, check digit, model year, plant: the 5-digit serial is left out
# a Ford part number, as bluepilot_lateral reads it (core/strategy.py _PART_NUMBER)
_PART_NUMBER = re.compile(rb"[A-HJ-NP-Z][0-9A-HJ-NP-Z]{3}-[0-9A-HJ-NP-Z]{5,6}-[A-HJ-NP-Z]{2,}")
LAST_STATUS_PATH = "/data/bp_fw_status/last.json"


def part_number(response: bytes | None) -> str:
  """The Ford part number in a module's answer, or ""."""
  match = _PART_NUMBER.search(response or b"")
  return match.group().decode() if match else ""


def _did(fw) -> int | None:
  """The identifier a carFw entry answered (a 3-byte read data by identifier request), or None."""
  try:
    request = bytes(fw.request[-1]) if len(fw.request) else b""
  except Exception:
    return None
  if len(request) == 3 and request[0] == READ_DATA_BY_IDENTIFIER:
    return int.from_bytes(request[1:], "big")
  return None


def pscm_numbers(car_fw) -> dict[str, str]:
  """The steering module's strategy, data file and calibration from carFw: the first answer of each, "" for none."""
  out = dict.fromkeys(PSCM_DIDS.values(), "")
  for fw in car_fw:
    did = _did(fw)
    if fw.address == PSCM_ADDR and did in PSCM_DIDS and not out[PSCM_DIDS[did]]:
      out[PSCM_DIDS[did]] = part_number(bytes(fw.fwVersion))
  return out


def module_numbers(car_fw) -> list[dict]:
  """Every module's part number answers in carFw (F188, F10A, F124), once per module and identifier. The As-Built
  blocks are left out: they are configuration, not part numbers."""
  out, seen = [], set()
  for fw in car_fw:
    did = _did(fw)
    if did not in PART_NUMBER_DIDS:
      continue
    key = (fw.address, fw.subAddress, did)
    number = part_number(bytes(fw.fwVersion))
    if key in seen or not number:
      continue
    seen.add(key)
    out.append({"ecu": str(fw.ecu), "address": hex(fw.address), "subAddress": int(fw.subAddress),
                "did": PART_NUMBER_DIDS[did], "partNumber": number})
  return out


def vin_prefix(vin: str) -> str:
  """The first VIN_KEPT characters of a real 17-character VIN, "" otherwise."""
  vin = (vin or "").strip().upper()
  if len(vin) != 17 or set(vin) <= {"0"}:
    return ""
  return vin[:VIN_KEPT]


def blocker(CP) -> str | None:
  """Why a report can't be made now, or None."""
  if CP is None:
    return "Turn the car on once since this device started (ignition on), then report again."
  if str(CP.brand) != "ford":
    return "This car isn't a Ford."
  return None


def build_report(CP, dongle_id: str, build: dict) -> dict:
  """The report sent for this car. build: version, branch, commit, device."""
  car_fw = list(CP.carFw)
  return {
    "schema": SCHEMA,
    "reportedAt": datetime.now(UTC).strftime("%Y-%m-%dT%H:%M:%SZ"),
    "fingerprint": str(CP.carFingerprint),
    "fingerprintSource": str(CP.fingerprintSource),
    "fuzzy": bool(CP.fuzzyFingerprint),
    "vinPrefix": vin_prefix(str(CP.carVin)),
    "dongleId": dongle_id or "",
    "pscm": pscm_numbers(car_fw),
    "modules": module_numbers(car_fw),
    "build": build,
  }


def _dsn_parts(dsn: str) -> tuple[str, str]:
  """(envelope URL, public key) from a DSN."""
  u = urlsplit(dsn)
  project = u.path.strip("/")
  return f"{u.scheme}://{u.hostname}{f':{u.port}' if u.port else ''}/api/{project}/envelope/", u.username


def build_envelope(report: dict, event_id: str | None = None) -> bytes:
  """One Sentry envelope holding one event. The report rides in extra as one JSON string, so nothing is trimmed or
  reshaped; tags carry what GlitchTip's own lists show."""
  event_id = event_id or uuid.uuid4().hex
  pscm = report["pscm"]
  build = report.get("build", {})
  title = f"Firmware status: {report['fingerprint']} PSCM {pscm['strategy'] or 'no answer'} / {pscm['dataFile'] or 'no data file'}"
  event = {
    "event_id": event_id,
    "timestamp": datetime.now(UTC).isoformat(),
    "platform": "python",
    "level": "info",
    "logger": "bluepilot.fw_status",
    "message": {"formatted": title},
    # one GlitchTip issue per steering software and data file; each car's report an event under it
    "fingerprint": ["fw-status", report["fingerprint"], pscm["strategy"] or "-", pscm["dataFile"] or "-"],
    "release": build.get("version") or None,
    "tags": {
      "kind": "fw_status",
      "car_fingerprint": report["fingerprint"],
      "pscm_strategy": pscm["strategy"] or "-",
      "pscm_data_file": pscm["dataFile"] or "-",
      "pscm_calibration": pscm["calibration"] or "-",
      "dongle_id": report["dongleId"] or "-",
      "branch": build.get("branch") or "-",
      "commit": (build.get("commit") or "-")[:12],
    },
    "extra": {"fw_status": json.dumps(report, separators=(",", ":"))},
  }
  body = json.dumps(event, separators=(",", ":")).encode()
  header = json.dumps({"event_id": event_id, "sent_at": datetime.now(UTC).strftime("%Y-%m-%dT%H:%M:%SZ")}).encode()
  item = json.dumps({"type": "event", "length": len(body), "content_type": "application/json"}).encode()
  return header + b"\n" + item + b"\n" + body + b"\n"


def send(report: dict, dsn: str = FW_STATUS_DSN, post=None, timeout: float = TIMEOUT_S) -> tuple[bool, str]:
  """Post the report. Returns (sent, what to tell the driver). post: requests.post (tests pass their own)."""
  if post is None:
    import requests
    post = requests.post
  url, key = _dsn_parts(dsn)
  headers = {
    "Content-Type": "application/x-sentry-envelope",
    "X-Sentry-Auth": f"Sentry sentry_version=7, sentry_client=bluepilot-fw-status/{SCHEMA}, sentry_key={key}",
  }
  try:
    r = post(url, data=build_envelope(report), headers=headers, timeout=timeout)
  except Exception as e:  # no route, DNS, timeout: no internet
    return False, f"Not sent: no internet ({type(e).__name__}). Press Report again when the device is online."
  if 200 <= r.status_code < 300:
    return True, "Sent. Thank you!"
  return False, f"Not sent: the server answered {r.status_code}. Press Report again later."


def save_last(sent: bool, message: str, path: str | None = None) -> None:
  """Keep the last outcome (for a later look over SSH or in a bug report)."""
  path = path or LAST_STATUS_PATH
  try:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
      json.dump({"time": time.strftime("%Y-%m-%d %H:%M"), "sent": sent, "message": message}, f)
    os.replace(tmp, path)
  except OSError:
    pass


def last_text(path: str | None = None) -> str:
  """The last outcome, "" when there was none."""
  path = path or LAST_STATUS_PATH
  try:
    with open(path) as f:
      last = json.load(f)
    return f"Last report {last.get('time', '?')}: {last.get('message', '?')}"
  except (OSError, ValueError):
    return ""


def _build_info() -> dict:
  info = {"version": "", "branch": "", "commit": "", "device": ""}
  try:
    from openpilot.common.version import get_build_metadata
    bm = get_build_metadata()
    info.update(version=bm.openpilot.version, branch=bm.channel, commit=bm.openpilot.git_commit)
  except Exception:
    pass
  try:
    from openpilot.common.hardware import HARDWARE
    info["device"] = HARDWARE.get_device_type()
  except Exception:
    pass
  return info


def load_car_params(params):
  """This boot's CarParams (see the module docstring), or None."""
  from opendbc.car.structs import car
  raw = params.get("CarParams")
  if not raw:
    return None
  with car.CarParams.from_bytes(raw, traversal_limit_in_words=2**64 - 1) as CP:  # as cereal's log_from_bytes
    return CP


def report_now(params=None, post=None) -> tuple[bool, str]:
  """The button's work, run off the UI thread: read, build, send, keep the outcome."""
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    CP = load_car_params(params)
    if (reason := blocker(CP)) is not None:
      return False, reason
    dongle_id = params.get("DongleId") or ""
    report = build_report(CP, dongle_id if isinstance(dongle_id, str) else dongle_id.decode(), _build_info())
    sent, message = send(report, post=post)
  except Exception as e:
    try:
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception("BluePilot: firmware status report failed")
    except Exception:
      pass
    sent, message = False, f"Not sent: {type(e).__name__}. Press Report again later."
  save_last(sent, message)
  return sent, message
