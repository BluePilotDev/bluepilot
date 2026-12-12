"""Passively read parked model roles and accelerator status for Companion."""
import math
import time

from bluepilot.system.bluetooth.big_model import CHESTNUT_ALERTS
from openpilot.bluepilot.system.jetson import stats
from openpilot.cereal import messaging
from openpilot.selfdrive.modeld.helpers import chestnut_compiled
from openpilot.selfdrive.ui.bp.lib import driving_models, jetlink_status, jetson_stats
from openpilot.sunnypilot.models.helpers import get_selected_bundle

DOCUMENT_LIMIT = 2048
DEVICE_MAX_AGE_S = 3.0
CHESTNUT_MAX_AGE_S = 2.0
JETSON_METRICS = {
  "temperature": "temp_c", "memoryTemperature": "memory_temp_c", "gpu": "gpu_load_pct",
  "power": "power_w", "powerLimit": "power_limit_w", "clock": "gpu_clock_mhz",
  "fan": "fan_rpm", "voltage": "supply_mv", "current": "supply_ma",
}
CHESTNUT_METRICS = {
  "temperature": "tempC", "memoryTemperature": "memoryTempC", "gpu": "gpuUsagePercent",
  "power": "powerDrawW", "powerLimit": "powerLimitW", "clock": "gpuClockMhz",
  "fan": "fanSpeedRpm", "voltage": "supplyVoltage", "current": "supplyCurrent",
}
MISSING_ZERO = {"temperature", "memoryTemperature", "powerLimit", "voltage"}


def _name(value) -> str | None:
  if isinstance(value, str):
    return " ".join(value.split()).encode()[:120].decode(errors="ignore") or None
  return None


def _metrics(values):
  return {key: round(value, 2) for key, value in values.items()
          if type(value) in (int, float) and abs(value) <= 100_000
          and (key not in MISSING_ZERO or value > 0)}


def _readings(values, sampled_at, age):
  return {"values": values, "stamp": int(sampled_at * 1000), "ageMs": int(age * 1000)} if values else None


def _jetson_readings(record, now):
  view = jetson_stats.from_record(record, now)
  if view.reason is not None:
    return None
  sample = record.get("sample")
  if not isinstance(sample, dict):
    return None
  stamp = sample.get("at")
  if type(stamp) not in (int, float) or not 0 <= now - stamp <= jetson_stats.STALE_S:
    return None
  values = _metrics({key: view.host.get(name) for key, name in JETSON_METRICS.items()} |
                    {"statusRoundTrip": view.round_trip_ms})
  return _readings(values, stamp, now - stamp)


class OverviewReader:
  def __init__(self, params):
    self.params = params
    self.messages = messaging.SubMaster(["deviceState", "modelManagerSP", "chestnutState"])
    self.jetlink = jetlink_status.StatusReader(speed=True)
    self._host = None
    self._generation = 0
    self._jetson_sample_floor = 0

  def _age(self, service, now, limit):
    if self.messages.seen[service] and self.messages.valid[service]:
      age = now - self.messages.logMonoTime[service] / 1e9
      if 0 <= age <= limit:
        return age
    return None

  def snapshot(self):
    self.messages.update(0)
    now = time.monotonic()
    device_seen = self._age("deviceState", now, DEVICE_MAX_AGE_S) is not None
    chestnut_present = device_seen and self.messages["deviceState"].chestnutPresent
    small = get_selected_bundle(self.params, "qcom")
    local = _name(small.displayName) if small is not None else None
    if device_seen and not chestnut_present and self._age("modelManagerSP", now, DEVICE_MAX_AGE_S) is not None:
      bundle = self.messages["modelManagerSP"].activeBundle
      if bundle.ref:
        local = _name(bundle.displayName)

    source, state = ("none" if device_seen else "unknown"), ("disconnected" if device_seen else "unknown")
    transport = external = selected_external = readings = progress = link = None
    connected = False
    status = self.jetlink.get()
    if jetlink_status.shown(status):
      source = "jetlink"
      connected = bool(status.present) or status.port_state == "connected"
      transport = "ios" if str(status.mode) == "ios" else "usb"
      link = jetlink_status.usb_generation(self.jetlink.speed())
      phase = str(status.phase)
      if phase in ("active", "waiting", "prepared"):
        state = "ready" if connected else "connecting"
      else:
        state = phase if phase in ("connecting", "reconnecting", "preparing", "failed", "unavailable", "off") else "unknown"
      if state == "preparing" and (step := jetlink_status.progress(status)) is not None and math.isfinite(step[1]):
        progress = round(step[1] * 100)
      selected_external = _name(status.model or jetlink_status.default_big_model(status))
      external = _name(status.active_model) or selected_external
      if connected and transport == "usb":
        readings = _jetson_readings(stats.read_record(), time.time())  # noqa: TID251  # cached sample wall time
    else:
      fault = any(self.params.get(key) is not None for key, (_, severity, _) in CHESTNUT_ALERTS.items() if severity == "error")
      if chestnut_present or fault:
        source, transport, connected = "chestnut", "usb", chestnut_present
        selected = get_selected_bundle(self.params, "chestnut")
        if selected is not None:
          external = _name(selected.displayName)
        built = (selected is not None and str(selected.runner) == "tinygrad") or chestnut_compiled()
        state = "failed" if fault else "ready" if built else "uncompiled"
        if chestnut_present and (age := self._age("chestnutState", now, CHESTNUT_MAX_AGE_S)) is not None:
          device = self.messages["chestnutState"]
          numeric = {key: getattr(device, name) for key, name in CHESTNUT_METRICS.items()}
          if device.tempC <= 0 and device.powerDrawW <= 0:
            numeric = {key: numeric[key] for key in ("voltage", "current") if device.supplyVoltage > 0}
          readings = _readings(_metrics(numeric), self.messages.logMonoTime["chestnutState"] / 1e9, age)

    host = source, transport, connected, getattr(status, "transport", None) if source == "jetlink" else None
    if host != self._host:
      if self._host is not None:
        self._jetson_sample_floor = int(time.time() * 1000)  # noqa: TID251  # cached sample wall time
      self._generation += 1
      self._host = host
    if source == "jetlink" and readings and readings["stamp"] < self._jetson_sample_floor:
      readings = None
    return {"revision": 1, "source": source, "state": state, "connected": bool(connected),
            "transport": transport, "usbGeneration": link, "hostEpoch": self._generation,
            "onDevice": local or driving_models.DEFAULT_SMALL, "external": external,
            "selectedExternal": selected_external if selected_external != external else None,
            "progress": progress, "readings": readings}
