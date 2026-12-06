"""Run a parked Ford module read outside the UI process and restore openpilot by rebooting."""

import fcntl
import json
import os
import subprocess
import sys
import time
from pathlib import Path

from openpilot.bluepilot.system.ford_reads import ford_reads

OUT_DIR = Path(ford_reads.OUT_DIR)
TITLE = "Read Vehicle Modules"
DESCRIPTION = ("Save Ford module part numbers, As-Built data, and fault codes locally. " +
               "Leave the vehicle in Park with the ignition on and the engine off. openpilot stops and the device reboots.")


def blocker(brand, ready, started, engaged, car_state) -> str | None:
  if brand != "ford":
    return "Connect to a recognized Ford first."
  if not started:
    return "Turn the ignition on with the engine off."
  if not ready or not car_state.canValid:
    return "Wait for live vehicle data."
  if engaged:
    return "Disengage openpilot first."
  if not car_state.standstill or str(car_state.gearShifter) != "park":
    return "Stop and put the vehicle in Park."
  return None


def last_read_text() -> str:
  try:
    status = json.loads((OUT_DIR / "last.json").read_text())
    return str(status["message"])
  except (OSError, ValueError, TypeError, KeyError):
    return "No read yet."


def launch() -> None:
  subprocess.Popen([sys.executable, "-m", "openpilot.bluepilot.system.ford_reads.runner"],
                   start_new_session=True, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _check_vehicle() -> str | None:
  from opendbc.car.structs import CarParams
  from openpilot.cereal import messaging
  from openpilot.common.params import Params

  raw = Params().get("CarParams")
  if not raw:
    return "A live Ford fingerprint is required."
  with CarParams.from_bytes(raw) as cp:
    brand = cp.brand
  services = ["carState", "selfdriveState", "selfdriveStateSP", "pandaStates"]
  sm = messaging.SubMaster(services, poll="carState")
  deadline = time.monotonic() + 2.0
  while time.monotonic() < deadline:
    sm.update(100)
    if sm.all_alive() and sm.all_valid():
      break
  started = any(p.ignitionLine or p.ignitionCan for p in sm["pandaStates"])
  engaged = sm["selfdriveState"].enabled or sm["selfdriveStateSP"].mads.enabled
  return blocker(brand, sm.all_alive() and sm.all_valid(), started, engaged, sm["carState"])


def _write_json(path: Path, content: dict) -> None:
  temporary = path.with_suffix(".tmp")
  temporary.write_text(json.dumps(content, indent=2))
  temporary.replace(path)


def _read_modules(path: Path) -> None:
  from opendbc.car.structs import CarParams
  from panda import Panda

  with Panda() as panda:
    panda.set_safety_mode(CarParams.SafetyModel.elm327)
    panda.set_heartbeat_disabled()
    try:
      report = ford_reads.read_all(panda)
    finally:
      panda.set_safety_mode(CarParams.SafetyModel.silent)
  if all(ford_reads.no_answer(module) for module in report["modules"].values()):
    raise RuntimeError("No module answered. Check that the ignition is on.")
  _write_json(path, report)


def run() -> int:
  OUT_DIR.mkdir(exist_ok=True, parents=True)
  with (OUT_DIR / ".lock").open("a") as lock:
    try:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
      return 1
    status = OUT_DIR / "last.json"
    reason = _check_vehicle()
    if reason is not None:
      _write_json(status, {"message": reason})
      return 1

    name = time.strftime("read-%Y%m%dT%H%M%S")
    path = OUT_DIR / f"{name}.json"
    _write_json(status, {"message": "Module read started."})
    success = False
    message = "Module read interrupted."
    try:
      ford_reads.stop_openpilot()
      _read_modules(path)
      message = f"Saved {path}."
      success = True
    except Exception as error:
      message = f"Module read failed: {error}"
    finally:
      try:
        _write_json(status, {"message": message})
      finally:
        subprocess.run(["sudo", "reboot"], check=True)
    return 0 if success else 1


if __name__ == "__main__":
  os.umask(0o077)
  sys.exit(run())
