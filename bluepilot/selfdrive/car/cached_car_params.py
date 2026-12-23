"""Read stale vehicle caches left by another fork without blocking BluePilot startup."""
from capnp import KjException

from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.common.swaglog import cloudlog

_logged: set[str] = set()


def _log_unreadable(key: str) -> None:
  if key not in _logged:
    _logged.add(key)
    cloudlog.warning(f"Ignoring unreadable {key}; waiting for a current vehicle fingerprint")


def read_cached_params(data: bytes, schema, key: str):
  try:
    return messaging.log_from_bytes(data, schema)
  except (KjException, ValueError):
    _log_unreadable(key)
    return None


def is_cached_simulator(data: bytes) -> bool:
  # Keep Athena's Cap'n Proto read limits and only enable simulator behavior after a successful decode.
  try:
    with car.CarParams.from_bytes(data) as params:
      return bool(params.notCar)
  except (KjException, ValueError):
    _log_unreadable("CarParamsPersistent")
    return False
