"""Manufacturer scope for installed DBCs. Only a known openDBC CarParams.brand can select a family."""
from pathlib import PurePath
import re

BRANDS = frozenset(("body", "byd", "chrysler", "ford", "gm", "honda", "hyundai", "mazda", "mg", "nissan", "psa",
                    "rivian", "subaru", "tesla", "toyota", "volkswagen"))
ALIASES = {"vw": "volkswagen"}


def normalize(value: str) -> str:
  key = value.strip().lower()
  key = ALIASES.get(key, key)
  return key if key in BRANDS else ""


def current() -> str:
  """A live run must never inherit the last car from CarParamsPersistent."""
  from openpilot.common.params import Params
  from opendbc.car.structs import car

  try:
    raw = Params().get("CarParams")
    if raw:
      with car.CarParams.from_bytes(raw) as cp:
        if cp.carFingerprint and cp.carFingerprint != "MOCK":
          return normalize(cp.brand)
  except Exception:
    pass
  return ""


def includes(brand: str, path: PurePath) -> bool:
  """Match the manufacturer's actual filename token or its dedicated generator directory."""
  if brand not in BRANDS:
    return False
  directories = [s.lower() for s in path.parts[:-1]]
  owners = {normalize(s) for s in directories} - {""}
  if owners and owners != {brand}:
    return False
  stem = path.stem.lower().lstrip("_")
  token = re.split(r"[_ .-]", stem, maxsplit=1)[0]
  owner = "body" if stem == "comma_body" else normalize(token)
  if owner:
    return owner == brand
  # Only unqualified shared fragments from an explicitly owned directory may inherit that owner.
  return owners == {brand} and path.name.startswith("_")
