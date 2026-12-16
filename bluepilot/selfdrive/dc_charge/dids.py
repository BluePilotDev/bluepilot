"""
BluePilot: the F-150 Lightning data identifiers (UDS service 0x22, read only) that the DC charge screen polls, and how
to decode them.

Addresses, bit positions, scalings and value names come from OBDb (https://github.com/OBDb/Ford-F-150-Lightning),
licensed CC BY-SA 4.0. Field names are BluePilot's. Used on one F-150 Lightning (extended range) during DC sessions
since December 2026, through a standalone logger on a comma 3X.
"""
from dataclasses import dataclass, field

# module request address -> response address
MODULES = {0x7E2: 0x7EA, 0x6F5: 0x6FD, 0x7E4: 0x7EC, 0x7E6: 0x7EE}


@dataclass(frozen=True)
class Signal:
  name: str
  bix: int = 0              # first bit, counted from the most significant bit of the response data
  length: int = 8
  signed: bool = False
  scale: float = 1.0
  offset: float = 0.0
  null_at: float | None = None          # this value or more means "not available"
  names: dict[int, str] = field(default_factory=dict)   # an enum: raw value -> name


@dataclass(frozen=True)
class Did:
  tx: int
  did: int
  signals: tuple[Signal, ...]


EVSE_TYPE = {0: "NONE", 1: "LEVEL_1", 2: "LEVEL_2", 3: "DC", 4: "BASIC", 5: "HIGH_LEVEL", 6: "BASIC_AC", 7: "HIGH_LEVEL_AC",
             8: "HIGH_LEVEL_DC", 10: "NO_COMM", 11: "FAULT", 12: "HANDSHAKE_END"}
DC_STATUS = {0: "NOT_READY", 1: "INIT", 2: "READY", 3: "WAIT_CHECK", 4: "PRE_CONDITION", 5: "CHARGING", 6: "DONE", 8: "WAIT",
             9: "NOT_CAPABLE", 10: "FAULT", 11: "CHARGER_CHECK"}
GEAR = {0: "UNKNOWN", 20: "LOW", 40: "DRIVE", 50: "NEUTRAL", 60: "REVERSE", 70: "PARK", 255: "FAULT"}

AC_TYPES = {"LEVEL_1", "LEVEL_2", "BASIC_AC", "HIGH_LEVEL_AC"}
DC_ACTIVE = {"INIT", "READY", "WAIT_CHECK", "PRE_CONDITION", "CHARGING", "WAIT", "CHARGER_CHECK"}

POLL = (
  # charge module (SOBDMC)
  Did(0x7E2, 0x4897, (Signal("pinTemp1", offset=-40),)),                  # DC coupler temperature 1, C
  Did(0x7E2, 0x48A4, (Signal("pinTemp3", offset=-40),)),                  # DC coupler temperature 3, C
  Did(0x7E2, 0x4851, (Signal("evseType", names=EVSE_TYPE),)),
  Did(0x7E2, 0x489E, (Signal("dcStatus", names=DC_STATUS),)),
  Did(0x7E2, 0x48A5, (Signal("chargerOutputPercent"),)),                  # output reduction for temperature, %
  Did(0x7E2, 0x48BC, (Signal("truckMaxCurrent", length=16, scale=1 / 20),)),        # A
  # the station, as the truck sees it
  Did(0x6F5, 0x4899, (Signal("stationMaxCurrent", length=16, scale=1 / 100, null_at=655.35),)),   # A
  Did(0x6F5, 0x489D, (Signal("stationMaxVoltage", length=16, scale=1 / 10, null_at=6553.5),)),    # V
  # battery module (BECM)
  Did(0x7E4, 0x4845, (Signal("socDisplayed", scale=1 / 2),)),            # %
  Did(0x7E4, 0x4848, (Signal("energyKwh", length=16, scale=1 / 500),)),  # kWh left
  Did(0x7E4, 0x48F9, (Signal("packCurrent", length=16, signed=True, scale=1 / 10),)),   # A, negative while charging
  Did(0x7E4, 0x480D, (Signal("packVoltage", length=16, scale=1 / 100),)),               # V
  Did(0x7E4, 0x4842, (Signal("currentRequested", length=16, scale=1 / 100),)),          # A the truck asks for
  Did(0x7E4, 0x48FB, (Signal("powerLimitKw", length=16, scale=1 / 10),)),               # kW the pack takes now
  Did(0x7E4, 0x4808, (Signal("packTempMax", offset=-50), Signal("packTempMin", bix=8, offset=-50),
                      Signal("packTempAvg", bix=24, offset=-50))),                      # C
  Did(0x7E4, 0x4846, (Signal("coolantInletTemp", offset=-50),)),                        # C
  # thermal and powertrain
  Did(0x7E6, 0x48DE, (Signal("heaterKw", length=16, scale=1 / 1000),)),                 # coolant heater, kW
  Did(0x7E6, 0x1E12, (Signal("gear", names=GEAR),)),
)


def raw_bits(data: bytes, bix: int, length: int) -> int | None:
  total = len(data) * 8
  if bix + length > total:
    return None
  return (int.from_bytes(data, "big") >> (total - bix - length)) & ((1 << length) - 1)


def decode(sig: Signal, data: bytes) -> float | str | None:
  """A number, an enum name (unknown values as "UNKNOWN_<n>"), or None when the data is short or not available."""
  raw = raw_bits(data, sig.bix, sig.length)
  if raw is None:
    return None
  if sig.signed and raw >= 1 << (sig.length - 1):
    raw -= 1 << sig.length
  if sig.names:
    return sig.names.get(raw, f"UNKNOWN_{raw}")
  value = raw * sig.scale + sig.offset
  if sig.null_at is not None and value >= sig.null_at:
    return None
  return round(value, 3)
