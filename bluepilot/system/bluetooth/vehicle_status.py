"""Vehicle, mount calibration and learned steering values for the Companion Device and Home views.

Parked, the comma's calibration and learned values come from the params their daemons save; onroad, the live
messages replace them. The VIN and the firmware the car reported go to the paired phone only (the Companion link is
authenticated); the phone's exported logs redact the VIN. Nothing here carries a location.
"""
import math

DEGREES = 180 / math.pi
CAL_STATUSES = ("uncalibrated", "calibrated", "invalid", "recalibrating")


def _field(message, name, default=None):
  try:
    return getattr(message, name)
  except (AttributeError, ValueError, KeyError):
    return default


def _number(value, digits=3):
  try:
    number = float(value)
  except (TypeError, ValueError):
    return None
  return round(number, digits) if math.isfinite(number) else None


def _text(value, limit=64):
  if value is None:
    return None
  text = str(value)
  return "".join(char for char in text if char.isprintable())[:limit] or None


def _event(params, key, which):
  """The `which` struct of an Event saved in a param, or None."""
  from openpilot.cereal import log

  try:
    data = params.get(key)
  except Exception:
    return None
  if not isinstance(data, bytes) or not data:
    return None
  try:
    with log.Event.from_bytes(data) as event:
      return _field(event, which).as_builder()
  except Exception:
    return None


def _vin(value):
  text = _text(value, 17)
  return text if text and len(text) == 17 and text.strip("0") else None  # openpilot fills an unread VIN with zeros


def _version(raw):
  data = bytes(raw or b"").rstrip(b"\x00")
  text = data.decode("ascii", "replace")
  return text if text and all(char.isprintable() for char in text) else data.hex()


def _firmware(entries, limit=48):
  """Each ECU version the car answered with, deduplicated; the ones fingerprinting used first."""
  rows, seen = [], set()
  for entry in entries:
    address, sub = int(_field(entry, "address", 0) or 0), int(_field(entry, "subAddress", 0) or 0)
    row = {"ecu": _text(_field(entry, "ecu")), "address": f"0x{address:X}" + (f"/0x{sub:X}" if sub else ""),
           "version": _version(_field(entry, "fwVersion"))[:64], "logging": bool(_field(entry, "logging", False))}
    key = (row["ecu"], row["address"], row["version"])
    if row["version"] and key not in seen:
      seen.add(key)
      rows.append(row)
  rows.sort(key=lambda row: (row["logging"], row["ecu"] or "", row["address"]))
  return rows[:limit]


def vehicle(params):
  from opendbc.car.structs import car

  try:
    data = params.get("CarParamsPersistent")
  except Exception:
    return None
  if not isinstance(data, bytes) or not data:
    return None
  try:
    with car.CarParams.from_bytes(data) as cp:
      fingerprint = _text(_field(cp, "carFingerprint"))
      if not fingerprint or fingerprint == "MOCK":
        return None
      return {
        "brand": _text(_field(cp, "brand")),
        "fingerprint": fingerprint,
        "fuzzy": bool(_field(cp, "fuzzyFingerprint", False)),
        "longitudinal": bool(_field(cp, "openpilotLongitudinalControl", False)),
        "steerControl": _text(_field(cp, "steerControlType")),
        "radar": not bool(_field(cp, "radarUnavailable", True)),
        "firmwareCount": len(_field(cp, "carFw", []) or []),
        "vin": _vin(_field(cp, "carVin")),
        "firmware": _firmware(_field(cp, "carFw", []) or []),
        "wheelbase": _number(_field(cp, "wheelbase")),
        "steerRatio": _number(_field(cp, "steerRatio")),
        "mass": _number(_field(cp, "mass"), 0),
      }
  except Exception:
    return None


def _limits():
  try:
    from openpilot.selfdrive.locationd.calibrationd import PITCH_LIMITS, YAW_LIMITS
  except Exception:
    return None
  return {"pitch": [_number(value * DEGREES, 2) for value in PITCH_LIMITS],
          "yaw": [_number(value * DEGREES, 2) for value in YAW_LIMITS]}


def calibration(params, live=None):
  """Mount angles in degrees and calibration progress. `live` is an extrinsicsCalibration message read onroad."""
  message = live if live is not None else _event(params, "CalibrationParams", "extrinsicsCalibration")
  if message is None:
    return None
  rpy = list(_field(message, "rpyCalib", []) or [])
  status = _field(message, "calStatus")
  status = str(status) if status is not None else None
  height = list(_field(message, "height", []) or [])
  return {
    "source": "live" if live is not None else "saved",
    "status": status if status in CAL_STATUSES else None,
    "percent": _field(message, "calPerc"),
    "validBlocks": _field(message, "validBlocks"),
    "roll": _number(rpy[0] * DEGREES, 2) if len(rpy) == 3 else None,
    "pitch": _number(rpy[1] * DEGREES, 2) if len(rpy) == 3 else None,
    "yaw": _number(rpy[2] * DEGREES, 2) if len(rpy) == 3 else None,
    "height": _number(height[0], 3) if height else None,
    "limits": _limits(),
  }


def learned(params, live_vehicle=None, live_torque=None):
  """paramsd's steer ratio, stiffness and angle offset, and torqued's lateral acceleration factor and friction."""
  vp = live_vehicle if live_vehicle is not None else _event(params, "LiveParametersV2", "vehicleParameters")
  tp = live_torque if live_torque is not None else _event(params, "LiveTorqueParameters", "lateralTorqueParameters")
  if vp is None and tp is None:
    return None
  return {
    "source": "live" if live_vehicle is not None or live_torque is not None else "saved",
    "steering": None if vp is None else {
      "valid": bool(_field(vp, "valid", False)),
      "steerRatio": _number(_field(vp, "steerRatio")),
      "stiffness": _number(_field(vp, "stiffnessFactor")),
      "angleOffset": _number(_field(vp, "angleOffsetAverageDeg")),
    },
    "torque": None if tp is None else {
      "valid": bool(_field(tp, "valid", False)),
      "used": bool(_field(tp, "useParams", False)),
      "latAccelFactor": _number(_field(tp, "latAccelFactorFiltered")),
      "latAccelOffset": _number(_field(tp, "latAccelOffsetFiltered")),
      "friction": _number(_field(tp, "frictionCoefficientFiltered")),
      "points": _number(_field(tp, "totalBucketPoints"), 0),
      "percent": _field(tp, "calPerc"),
    },
  }


def model_timing(message):
  """drivingModelData's run time in milliseconds and dropped-frame percentage, read onroad."""
  if message is None:
    return None
  seconds = _number(_field(message, "modelExecutionTime"), 5)
  return {"executionMs": round(seconds * 1000, 1) if seconds is not None else None,
          "frameDrop": _number(_field(message, "frameDropPerc"), 1)}
