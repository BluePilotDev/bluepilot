"""Local authorization for pairing before the device's native onboarding is complete."""
import os
from pathlib import Path
import time
from urllib.parse import urlsplit

from bluepilot.system.bluetooth import setup

PARKED_LEASE_SECONDS = 1.0
PANDA_MAX_AGE = 0.75
PARKED_LEASE = Path("/dev/shm/bp_companion_first_boot")
TESTFLIGHT_URL = "https://testflight.apple.com/join/vugnhQzb"
ANDROID_APK_URL = "https://github.com/BluePilotDev/bluepilot/releases/download/companion-android-beta/BluePilot-Companion-Android.apk"


def needs_first_setup(params) -> bool:
  return (params.get("CompletedTrainingVersion") in (None, "0")
          and params.get("HasAcceptedTerms") in (None, "0")
          and params.get("HasAcceptedTermsSP") in (None, "0"))


def ignition_off(sm, now: float) -> bool:
  pandas = sm["pandaStates"]
  return (sm.valid["pandaStates"] and 0 <= now - sm.recv_time["pandaStates"] <= PANDA_MAX_AGE
          and any(p.pandaType != "unknown" for p in pandas)
          and all(not (p.ignitionLine or p.ignitionCan) for p in pandas))


def refresh_parked(now: float) -> None:
  boot = setup.read(setup.BOOT_ID)
  if not boot:
    raise OSError("Boot ID unavailable")
  setup.put(PARKED_LEASE, f"{boot} {now + PARKED_LEASE_SECONDS}")


def clear_parked() -> None:
  PARKED_LEASE.unlink(missing_ok=True)


def parked() -> bool:
  try:
    boot, expires = setup.read(PARKED_LEASE).split()
    return boot == setup.read(setup.BOOT_ID) and 0 < float(expires) - time.monotonic() <= PARKED_LEASE_SECONDS
  except ValueError:
    return False


def limit_until_trained() -> None:
  setup.put(setup.STATE / "first-boot-pairing", "1")


def restricted(params) -> bool:
  if not (setup.STATE / "first-boot-pairing").is_file():
    return False
  from openpilot.common.version import terms_version, terms_version_sp, training_version

  return (params.get("HasAcceptedTerms") != terms_version or params.get("HasAcceptedTermsSP") != terms_version_sp
          or params.get("CompletedTrainingVersion") != training_version)


def download_url(platform: str) -> str:
  if platform == "ios":
    url = os.environ.get("BP_COMPANION_IOS_URL") or TESTFLIGHT_URL
  else:
    url = os.environ.get("BP_COMPANION_ANDROID_URL") or ANDROID_APK_URL
  try:
    parts = urlsplit(url)
    return url if len(url) <= 512 and parts.scheme == "https" and parts.hostname and not parts.username and not parts.password else ""
  except ValueError:
    return ""
