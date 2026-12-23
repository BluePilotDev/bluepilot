"""Bounded, allowlisted diagnostics for a paired phone."""
import json
import os
from pathlib import Path
import shutil
import subprocess

from bluepilot.system.bluetooth import setup

# AGNOS's bluetoothd
RADIO_UNIT = "bluetooth.service"
UNITS = (RADIO_UNIT, setup.COMPANION_UNIT)
SUPPORT_UNITS = {"radio": RADIO_UNIT, "companion": setup.COMPANION_UNIT, "network": "NetworkManager.service"}
SUPPORT_LIMIT = 4096
SUPPORT_EVENTS = 12
UNIT_STATES = {"active", "inactive", "failed", "activating", "deactivating", "reloading", "maintenance"}
UNIT_RESULTS = {"success", "exit-code", "signal", "core-dump", "watchdog", "timeout", "resources", "start-limit-hit"}
WIFI_STATES = {0: "unknown", 10: "unmanaged", 20: "unavailable", 30: "disconnected",
               100: "connected", 110: "disconnecting", 120: "failed"}
REASONS = {
  RADIO_UNIT: (("Failed to add advertisement", "advertising_failed"),),
  setup.COMPANION_UNIT: (("Companion BLE registration unavailable, retrying", "registration_retry"),),
}
# What bluetoothd logs at warning or error level on every start on the comma's kernel, and when the radio is stopped.
# None of it affects the Companion, so the phone is not shown it.
ROUTINE = (
  "System does not support",  # audio, LE audio and network plugins
  "D-Bus experimental not enabled",
  "kernel lacks bnep-protocol support",
  "Failed to reset Adv Monitors",
  "Sap driver initialization failed",
  "sap-server: Operation not permitted",
  "Failed to disconnect device: Invalid Index",
  # AGNOS's bluetoothd loads the audio profiles, which have no SDP server to register with
  "Unable to register AVRCP",
  "avrcp-controller: Operation not permitted",
  "audio-avrcp-target: Operation not permitted",
)


def _warning_events():
  try:
    output = subprocess.check_output([
      "journalctl", "-b", "-u", RADIO_UNIT, "-u", setup.COMPANION_UNIT, "-p", "warning",
      "-n", "400", "-o", "json", "--output-fields=_SYSTEMD_UNIT,PRIORITY,MESSAGE", "--no-pager", "--quiet",
    ], timeout=2, stderr=subprocess.DEVNULL, text=True)
  except (OSError, subprocess.SubprocessError, UnicodeError):
    return None

  events = []
  for line in output.splitlines():
    try:
      entry = json.loads(line)
      unit = entry["_SYSTEMD_UNIT"]
      timestamp = int(entry["__REALTIME_TIMESTAMP"]) // 1_000_000
      priority = int(entry["PRIORITY"])
    except (KeyError, TypeError, ValueError):
      continue
    if unit not in UNITS or not 0 < timestamp < 253402300800 or not 0 <= priority <= 4:
      continue
    level = "error" if priority < 4 else "warning"
    component = "radio" if unit == RADIO_UNIT else "companion"
    message = entry.get("MESSAGE")
    if isinstance(message, str) and any(phrase in message for phrase in ROUTINE):
      continue
    reason = next((code for phrase, code in REASONS[unit] if isinstance(message, str) and phrase in message), None)
    events.append({"time": timestamp, "level": level, "component": component, **({"reason": reason} if reason else {})})
  return events


def recent_warnings():
  events = _warning_events()
  if events is None:
    return None
  warnings = {}
  for event in events:
    component, level, reason = event["component"], event["level"], event.get("reason")
    key = (component, level, reason)
    if key not in warnings:
      warnings[key] = event
    else:
      warning = warnings[key]
      warning["time"] = max(event["time"], warning["time"])
      warning["count"] = warning.get("count", 1) + 1
  return sorted(warnings.values(), key=lambda warning: warning["time"])[-8:]


def _probe(*args):
  try:
    return subprocess.check_output(args, timeout=.65, stderr=subprocess.DEVNULL, text=True,
                                   env={**os.environ, "LC_ALL": "C"}).strip()
  except (OSError, subprocess.SubprocessError, UnicodeError):
    return ""


def _count(text, maximum):
  if isinstance(text, str) and text.isascii() and text.isdecimal() and len(text) <= len(str(maximum)):
    count = int(text)
    if count <= maximum:
      return count
  return None


def wifi_power_report():
  from bluepilot.system.bluetooth import route_power, wifi_awake, wifi_readback
  phase = {"0": "driving", "1": "parked"}.get(setup.read(wifi_awake.OFFROAD), "unknown")
  paired = wifi_awake.companion_paired()
  held = wifi_awake.bp_view_streaming(wifi_awake.CAMERA_HOLD)
  policy = "camera" if held else "pairedDrive" if paired and phase == "driving" else "system" if phase != "unknown" else "unknown"
  if phase == "parked" and not held and route_power.active():
    policy = "routes"
  return {"powerSave": wifi_readback.power_save(), "policy": policy, "phase": phase, "pairedEnabled": paired}


def support_report(params):
  from bluepilot.system.bluetooth.big_model import support_snapshot

  output = _probe("systemctl", "show", "-p", "Id,ActiveState,Result,NRestarts", *SUPPORT_UNITS.values())
  service_fields = {}
  for block in output.split("\n\n"):
    fields = dict(line.split("=", 1) for line in block.splitlines() if "=" in line)
    if fields.get("Id") in SUPPORT_UNITS.values():
      service_fields[fields["Id"]] = fields
  services = {}
  for name, unit in SUPPORT_UNITS.items():
    fields = service_fields.get(unit, {})
    state, result = fields.get("ActiveState"), fields.get("Result")
    services[name] = {"state": state if state in UNIT_STATES else "unknown",
                      "result": result if result in UNIT_RESULTS else None,
                      "restarts": _count(fields.get("NRestarts"), 2**32 - 1)}

  bus = ("busctl", "--system", "get-property", "org.bluez", "/org/bluez/hci0")
  powered = _probe(*bus, "org.bluez.Adapter1", "Powered")
  advertising_type, _, active_instances = _probe(*bus, "org.bluez.LEAdvertisingManager1", "ActiveInstances").partition(" ")
  wifi = _probe("nmcli", "-t", "-f", "GENERAL.STATE,WIFI-PROPERTIES.AP", "device", "show", "wlan0")
  wifi_fields = dict(line.split(":", 1) for line in wifi.splitlines() if ":" in line)
  state_num = _count(wifi_fields.get("GENERAL.STATE", "").partition(" ")[0], 120)
  wifi_state = "connecting" if state_num in (40, 50, 60, 70, 80, 90) else WIFI_STATES.get(state_num, "unknown")
  events = _warning_events()
  return {
    "revision": 1, "services": services,
    "bluetooth": {"powered": {"b true": True, "b false": False}.get(powered),
                  "advertisements": _count(active_instances, 255) if advertising_type == "y" else None},
    "wifi": {**wifi_power_report(), "state": wifi_state, "hotspotSupported": {"yes": True, "no": False}.get(wifi_fields.get("WIFI-PROPERTIES.AP"))},
    "events": sorted(events, key=lambda event: event["time"])[-SUPPORT_EVENTS:] if events is not None else None,
    "accelerator": support_snapshot(params),
  }


def device_status():
  disk = shutil.disk_usage("/data")
  model = setup.read(setup.MODEL).rstrip("\x00")
  uptime = setup.read(Path("/proc/uptime")).split()
  return {
    "revision": 1,
    "model": {"comma tizi": "comma 3X", "comma mici": "comma four"}.get(model, "comma"),
    "bluepilot": setup.read(setup.BASE / "BPVERSION")[:24],
    "agnos": setup.read(Path("/VERSION"))[:24],
    "uptime": int(float(uptime[0])) if uptime else None,
    "storage": {"total": disk.total, "free": disk.free},
    "radio": setup.ADAPTER.exists(),
    "livePreview": setup.live_preview_enabled(),
    "cameraPreview": setup.camera_preview_enabled(),
    "setupError": setup.ERROR.is_file(),
    "warnings": recent_warnings(),
  }
