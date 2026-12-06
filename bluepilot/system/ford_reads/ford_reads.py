"""Collect the parked Ford module report through the allowlisted diagnostic client."""
import subprocess
import time

OUT_DIR = "/data/ford-reads"

MODULES = {  # tx address: name (Ford HS-CAN diagnostic addresses)
  0x730: "PSCM", 0x760: "ABS", 0x706: "IPMA", 0x7E0: "PCM", 0x726: "BCM", 0x720: "IPC", 0x716: "GWM", 0x724: "SCCM",
}
ID_DIDS = [0xF10A, 0xF110, 0xF111, 0xF113, 0xF124, 0xF125, 0xF162, 0xF163, 0xF188, 0xF18C]
ASBUILT_DIDS = list(range(0xDE00, 0xDE10))
PSCM_EXTRA_DIDS = [0xEE01]


def guard(client, dids):
  """Restrict requests to the session, identifiers and DTC query used by the report."""
  request = client._uds_request

  def checked(service_type, subfunction=None, data=None):
    service = int(service_type)
    allowed = (
      (service == 0x10 and subfunction == 0x03 and data is None) or
      (service == 0x22 and subfunction is None and data is not None and len(data) == 2 and int.from_bytes(data, "big") in dids) or
      (service == 0x19 and subfunction == 0x02 and data == b"\xff")
    )
    if not allowed:
      raise RuntimeError("UDS request outside the module reader's allowlist")
    return request(service_type, subfunction, data)

  client._uds_request = checked
  return client


def read_modules(panda, bus, modules):
  """Read the specified modules on this bus."""
  from opendbc.car.uds import (UdsClient, SESSION_TYPE, DTC_REPORT_TYPE, DTC_STATUS_MASK_TYPE,
                               NegativeResponseError, MessageTimeoutError)
  out = {"time": time.strftime("%Y-%m-%dT%H:%M:%S"), "bus": bus, "modules": {}}
  for addr, name in modules.items():
    dids = ID_DIDS + ASBUILT_DIDS + (PSCM_EXTRA_DIDS if name == "PSCM" else [])
    c = guard(UdsClient(panda, addr, bus=bus, timeout=0.3), dids)
    m = out["modules"][name] = {"addr": hex(addr), "dids": {}, "errors": {}}
    try:
      c.diagnostic_session_control(SESSION_TYPE.EXTENDED_DIAGNOSTIC)
    except (NegativeResponseError, MessageTimeoutError) as e:
      m["errors"]["session"] = repr(e)
      if isinstance(e, MessageTimeoutError):
        continue  # module not answering on this bus
    except Exception as e:  # an unexpected answer (a late one, a wrong service): record it and read on
      m["errors"]["session"] = repr(e)
    for d in dids:
      try:
        m["dids"][f"{d:04X}"] = c.read_data_by_identifier(d).hex()
      except NegativeResponseError as e:
        m["errors"][f"{d:04X}"] = str(e)
      except MessageTimeoutError:
        m["errors"][f"{d:04X}"] = "timeout"
      except Exception as e:  # e.g. a late answer for the previous identifier: skip this one, keep the rest
        m["errors"][f"{d:04X}"] = repr(e)
    try:
      m["dtc_raw"] = c.read_dtc_information(DTC_REPORT_TYPE.DTC_BY_STATUS_MASK, DTC_STATUS_MASK_TYPE.ALL).hex()
    except Exception as e:  # a negative answer, a time-out or an unexpected answer
      m["errors"]["dtc"] = repr(e)
  return out


def stop_openpilot(run=subprocess.run, sleep=time.sleep) -> None:
  """openpilot runs in the tmux session "comma"; AGNOS's own service stops it by killing that session."""
  quiet = {"stdout": subprocess.DEVNULL, "stderr": subprocess.DEVNULL}
  print("stopping openpilot (it stays stopped until you reboot)")
  run(["tmux", "kill-session", "-t", "comma"], **quiet)
  sleep(1)
  run(["pkill", "-f", "pandad"], **quiet)
  sleep(7)  # the panda leaves the car's safety mode 5 s after pandad's last heartbeat
  if run(["pgrep", "-f", "pandad"], **quiet).returncode != 1:
    raise RuntimeError("Could not verify that pandad stopped.")


def no_answer(m: dict) -> bool:
  return not m["dids"] and "dtc_raw" not in m and set(m["errors"]) == {"session"}


def read_all(panda) -> dict:
  """read_modules() on bus 0, then once more on bus 1 for the modules that stayed silent."""
  out = read_modules(panda, 0, MODULES)
  for m in out["modules"].values():
    m["bus"] = 0
  silent = {addr: name for addr, name in MODULES.items() if no_answer(out["modules"][name])}
  if silent:
    second = read_modules(panda, 1, silent)
    for name, m in second["modules"].items():
      if not no_answer(m):
        m["bus"] = 1
        out["modules"][name] = m
  del out["bus"]
  out["tool"] = "ford_reads 1"
  return out
