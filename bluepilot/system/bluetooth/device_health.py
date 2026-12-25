"""Read-only device health and params for the Companion Diagnostics view."""
import os
from pathlib import Path
import shutil
import subprocess
import time

from bluepilot.system.bluetooth import setup, vehicle_status
from bluepilot.system.hardware import companion_power, panda_status
from bluepilot.system.manager import companion_restart
from bluepilot.system.bluetooth.log_redaction import redact

SERVICES = ("deviceState", "managerState", "pandaStates", "peripheralState")
PANDA_MAX_AGE = 1.0  # Panda publishes at 10 Hz. Use its message timestamp even if a queued sample has just arrived.
# Onroad only, read conflated so a snapshot gets the newest message rather than the oldest queued one.
LIVE_SERVICES = ("extrinsicsCalibration", "vehicleParameters", "lateralTorqueParameters", "drivingModelData")
PARAMS_PAGE = 40
PARAM_TEXT = 160
# Values that identify the owner, the car or a credential stay on the comma.
HIDDEN_PARAM_WORDS = ("key", "token", "secret", "password", "ssh", "serial", "imei", "dongle", "gps", "position",
                      "location", "destination", "vin", "api", "cache", "cookie", "auth", "jwt", "email", "github",
                      "ssid", "wifi", "hotspot", "place", "address", "carparams", "route", "nav")
WIFI_STATES = {0: "unknown", 10: "unmanaged", 20: "unavailable", 30: "disconnected", 100: "connected", 110: "disconnecting",
               120: "failed"}


def _enum(value):
  return str(value) if value is not None else None


def _number(value, digits=1):
  try:
    number = float(value)
  except (TypeError, ValueError):
    return None
  return round(number, digits) if number == number and abs(number) != float("inf") else None


def _milli(value, digits=2):
  number = _number(value, 6)
  return None if number is None else round(number / 1000, digits)


def _field(message, name, default=None):
  try:
    return getattr(message, name)
  except (AttributeError, ValueError, KeyError):
    return default


def _list(message, name, convert=_number):
  try:
    return [convert(value) for value in getattr(message, name)]
  except (AttributeError, TypeError, ValueError):
    return []


def _probe(*command, timeout=1.0):
  try:
    return subprocess.run(command, capture_output=True, text=True, timeout=timeout, check=True,
                          env={**os.environ, "LC_ALL": "C"}).stdout.strip()
  except (OSError, subprocess.SubprocessError, UnicodeError):
    return ""


def _param(params, key):
  try:
    value = params.get(key)
  except Exception:  # undeclared on this build
    return None
  if isinstance(value, bytes):
    value = value.decode(errors="replace")
  return value if isinstance(value, (str, int, float, bool)) else None


def _storage(path):
  try:
    usage = shutil.disk_usage(path)
  except OSError:
    return None
  return {"path": str(path), "total": usage.total, "free": usage.free}


def _meminfo():
  values = {}
  for line in setup.read(Path("/proc/meminfo")).splitlines():
    name, _, rest = line.partition(":")
    number = rest.strip().split(" ")[0]
    if name in ("MemTotal", "MemAvailable") and number.isdecimal():
      values[name] = int(number) * 1024
  return {"total": values.get("MemTotal"), "available": values.get("MemAvailable")} if values else None


def _network():
  from bluepilot.backend.network.utils import get_wifi_ip

  wifi = _probe("nmcli", "-t", "-f", "GENERAL.STATE,WIFI-PROPERTIES.AP", "device", "show", "wlan0")
  fields = dict(line.split(":", 1) for line in wifi.splitlines() if ":" in line)
  code = fields.get("GENERAL.STATE", "").partition(" ")[0]
  state = int(code) if code.isdecimal() else None
  try:
    address = get_wifi_ip()
  except Exception:
    address = None
  # Network names are left out on purpose: they identify places.
  return {
    "wifi": "connecting" if state in (40, 50, 60, 70, 80, 90) else WIFI_STATES.get(state if state is not None else 0, "unknown"),
    "address": address if isinstance(address, str) else None,
    "hotspotSupported": {"yes": True, "no": False}.get(fields.get("WIFI-PROPERTIES.AP", "")),
  }


def _can(state, bus):
  if state is None:
    return None
  return {
    "bus": bus,
    "busOff": bool(_field(state, "busOff", False)),
    "busOffCount": _field(state, "busOffCnt"),
    "errorWarning": bool(_field(state, "errorWarning", False)),
    "errorPassive": bool(_field(state, "errorPassive", False)),
    "receiveErrors": _field(state, "receiveErrorCnt"),
    "transmitErrors": _field(state, "transmitErrorCnt"),
    "totalErrors": _field(state, "totalErrorCnt"),
    "totalRx": _field(state, "totalRxCnt"),
    "totalTx": _field(state, "totalTxCnt"),
    "lastError": _enum(_field(state, "lastErrorCode")),
  }


def _panda(panda):
  return {
    "type": _enum(_field(panda, "pandaType")),
    "ignitionLine": bool(_field(panda, "ignitionLine", False)),
    "ignitionCan": bool(_field(panda, "ignitionCan", False)),
    "controlsAllowed": bool(_field(panda, "controlsAllowed", False)),
    "safetyModel": _enum(_field(panda, "safetyModel")),
    "faultStatus": _enum(_field(panda, "faultStatus")),
    "faults": [str(fault) for fault in _field(panda, "faults", [])][:16],
    "harness": _enum(_field(panda, "harnessStatus")),
    "uptime": _field(panda, "uptime"),
    # pandaState reports millivolts and milliamps; the phone shows volts and amps.
    "voltage": _milli(_field(panda, "voltage")),
    "current": _milli(_field(panda, "current"), 3),
    "heartbeatLost": bool(_field(panda, "heartbeatLost", False)),
    "rxOverflow": _field(panda, "rxBufferOverflow"),
    "txOverflow": _field(panda, "txBufferOverflow"),
    "can": [entry for bus, name in enumerate(("canState0", "canState1", "canState2"))
            if (entry := _can(_field(panda, name), bus)) is not None],
  }


class HealthReader:
  """Holds one subscription per Companion session and counts process restarts it sees."""

  def __init__(self, params, submaster=None):
    self.params = params
    self._submaster = submaster
    self._pids: dict[str, int] = {}
    self.restarts: dict[str, int] = {}
    self.restartable: list[str] = []
    self.stopped: list[str] = []
    self.stoppable: list[str] = []
    self._live: dict | None = None
    self._panda_last_seen = 0.0

  def _streams(self):
    if self._submaster is None:
      from openpilot.cereal import messaging

      self._submaster = messaging.SubMaster(list(SERVICES))
    sm = self._submaster
    deadline = time.monotonic() + 1.2
    sm.update(0)
    while not (sm.seen["deviceState"] and sm.seen["managerState"]) and time.monotonic() < deadline:
      sm.update(100)
    return sm

  def _live_messages(self, started):
    """The newest onroad messages, or {} parked. Sockets open on the first onroad read and close when parked."""
    if not started:
      self._live = None
      return {}
    from openpilot.cereal import messaging

    if self._live is None:
      self._live = {name: messaging.sub_sock(name, conflate=True) for name in LIVE_SERVICES}
    messages = {}
    for name, sock in self._live.items():
      try:
        message = messaging.recv_one_or_none(sock)
      except Exception:
        message = None
      if message is not None:
        messages[name] = getattr(message, name)
    return messages

  def _processes(self, manager):
    rows = []
    for process in _field(manager, "processes", []) or []:
      name = str(_field(process, "name", ""))
      pid = int(_field(process, "pid", 0) or 0)
      previous = self._pids.get(name)
      if pid and previous and pid != previous:
        self.restarts[name] = self.restarts.get(name, 0) + 1
      if pid:
        self._pids[name] = pid
      rows.append({
        "name": name, "running": bool(_field(process, "running", False)),
        "shouldBeRunning": bool(_field(process, "shouldBeRunning", False)),
        "exitCode": int(_field(process, "exitCode", 0) or 0), "pid": pid or None, "restarts": self.restarts.get(name, 0),
      })
    rows.sort(key=lambda row: (row["running"] or not row["shouldBeRunning"], row["name"]))
    # The processes the phone can act on, which its process actions index: the ones manager runs now, and the ones the
    # phone stopped (they report shouldBeRunning false while stopped). Daemons report it false; manager refuses them.
    known = {str(row["name"]) for row in rows}
    self.stopped = sorted(name for name in companion_restart.stopped(self.params) if name in known)
    self.restartable = sorted({str(row["name"]) for row in rows if row["shouldBeRunning"]} | set(self.stopped))
    self.stoppable = sorted(str(row["name"]) for row in rows
                            if row["shouldBeRunning"] and row["running"] and row["name"] not in companion_restart.PROTECTED)
    return rows

  def _panda_snapshot(self, sm, manager):
    now = panda_status.boot_time()
    service = "pandaStates"
    samples = sm[service] if sm.seen[service] and sm.valid[service] else []
    pandas = [panda for panda in samples if _enum(_field(panda, "pandaType")) not in (None, "unknown")]
    timestamp = sm.logMonoTime[service] * 1e-9
    if pandas and 0 < timestamp <= now:
      self._panda_last_seen = max(self._panda_last_seen, timestamp)
    fresh = bool(pandas and sm.alive[service] and timestamp > 0 and 0 <= now - timestamp <= PANDA_MAX_AGE)

    matches = None
    if manager is not None and sm.alive["managerState"] and sm.valid["managerState"]:
      pid = next((_field(p, "pid", 0) for p in manager.processes
                  if p.name == "pandad" and p.running), 0)
      if pid > 1 and (check := panda_status.firmware_check(pid)) is not None:
        checked_at, matches_build = check
        if not matches_build or (fresh and timestamp >= checked_at):
          matches = matches_build

    # Convert the boot-clock timestamp to wall time only for display.
    last_seen = time.clock_gettime(time.CLOCK_REALTIME) - (now - self._panda_last_seen) if self._panda_last_seen else None
    return pandas if fresh else [], {
      "lastSeen": _number(last_seen, 3),
      "firmwareMatchesBuild": matches,
    }

  def snapshot(self):
    sm = self._streams()
    device = sm["deviceState"] if sm.seen["deviceState"] else None
    manager = sm["managerState"] if sm.seen["managerState"] else None
    pandas, panda = self._panda_snapshot(sm, manager)
    peripheral = sm["peripheralState"] if sm.seen["peripheralState"] else None
    uptime = setup.read(Path("/proc/uptime")).split()
    load = setup.read(Path("/proc/loadavg")).split()
    storage = [entry for path in ("/data", "/") if (entry := _storage(path)) is not None]
    try:
      from bluepilot.backend.companion import external_recording_root

      external = external_recording_root()
      if external is not None and (entry := _storage(external)) is not None:
        storage.append({**entry, "path": "external"})
    except Exception:
      pass
    started = bool(_field(device, "started", False)) if device is not None else False
    live = self._live_messages(started)
    return {
      "revision": 1,
      "offroad": bool(self.params.get_bool("IsOffroad")),
      "uptime": int(float(uptime[0])) if uptime else None,
      "load": [_number(value, 2) for value in load[:3]],
      "processes": self._processes(manager) if manager is not None else None,
      "restartable": self.restartable if manager is not None else [],
      # Stopped by the phone until it starts them or the car starts; the running ones it may stop.
      "stopped": self.stopped if manager is not None else [],
      "stoppable": self.stoppable if manager is not None else [],
      # Hardware readback, manual override until the next drive, and temporary recording activity.
      "powerSave": {"active": companion_power.active(), "held": companion_power.manual_hold(self.params),
                    "routes": companion_power.routes_active(self.params)},
      "device": None if device is None else {
        "started": bool(_field(device, "started", False)),
        "thermalStatus": _enum(_field(device, "thermalStatus")),
        "cpu": _list(device, "cpuUsagePercent", int),
        "cpuTemp": _list(device, "cpuTempC"),
        "gpuTemp": _list(device, "gpuTempC"),
        "memoryTemp": _number(_field(device, "memoryTempC")),
        "maxTemp": _number(_field(device, "maxTempC")),
        "memoryPercent": _field(device, "memoryUsagePercent"),
        "gpuPercent": _field(device, "gpuUsagePercent"),
        "fanPercent": _field(device, "fanSpeedPercentDesired"),
        "powerDraw": _number(_field(device, "powerDrawW")),
        "freeSpacePercent": _number(_field(device, "freeSpacePercent")),
        "networkType": _enum(_field(device, "networkType")),
        "networkStrength": _enum(_field(device, "networkStrength")),
        "networkMetered": bool(_field(device, "networkMetered", False)),
      },
      "fanRpm": _field(peripheral, "fanSpeedRpm") if peripheral is not None else None,
      "pandas": [_panda(panda) for panda in pandas][:3],
      "pandaStatus": panda,
      "memory": _meminfo(),
      "vehicle": vehicle_status.vehicle(self.params),
      "calibration": vehicle_status.calibration(self.params, live.get("extrinsicsCalibration")),
      "learned": vehicle_status.learned(self.params, live.get("vehicleParameters"), live.get("lateralTorqueParameters")),
      "model": vehicle_status.model_timing(live.get("drivingModelData")),
      "network": _network(),
      "storage": storage,
      "versions": {
        "agnos": setup.read(Path("/VERSION"))[:24] or None,
        "bluepilot": setup.read(setup.BASE / "BPVERSION")[:24] or None,
        "openpilot": _param(self.params, "Version"),
        "branch": _param(self.params, "GitBranch"),
        "commit": (_param(self.params, "GitCommit") or "")[:12] or None,
        "commitDate": _param(self.params, "GitCommitDate"),
      },
    }


def hidden_param(key):
  lowered = key.lower()
  return any(word in lowered for word in HIDDEN_PARAM_WORDS)


def param_value(params, key, identifiers=()):
  """A short display value: hidden for identifying keys, a size for binary values, redacted text otherwise."""
  if hidden_param(key):
    return {"key": key, "hidden": True}
  try:
    value = params.get(key)
  except Exception:
    return {"key": key, "value": None}
  if value is None:
    return {"key": key, "value": None}
  if isinstance(value, bytes):
    try:
      value = value.decode()
    except UnicodeDecodeError:
      return {"key": key, "bytes": len(value)}
  text = value if isinstance(value, str) else str(value).lower() if isinstance(value, bool) else str(value)
  text = redact(text, identifiers)
  return {"key": key, "value": text if len(text) <= PARAM_TEXT else text[:PARAM_TEXT - 1] + "…",
          **({"length": len(text)} if len(text) > PARAM_TEXT else {})}


def params_page(params, offset, identifiers=(), size=PARAMS_PAGE):
  keys = sorted(key.decode() if isinstance(key, bytes) else str(key) for key in params.all_keys())
  page = [param_value(params, key, identifiers) for key in keys[offset:offset + size]]
  end = offset + len(page)
  return {"revision": 1, "total": len(keys), "offset": offset, "params": page, "nextOffset": end if end < len(keys) else None}
