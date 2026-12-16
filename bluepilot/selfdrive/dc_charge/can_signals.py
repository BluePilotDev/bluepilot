"""
BluePilot: the F-150 Lightning charge values on bus 0, the bus the comma harness sees without comma power. The charge
module and the battery module sit behind the gateway (GWM); it forwards these broadcast frames to this bus, but a
diagnostic request from this bus gets no answer (tested on a 2022 Lightning: 7E2, 7E4, 6F5 and 726 answered only on the
OBD-II port). So without comma power the screen has these values only: no pin temperatures, no station limits.

Layouts are DBC notation (start bit|length@0 = big endian, the start bit is the most significant bit). Base DBC:
opendbc ford_lincoln_base_pt.dbc. The rest were found on a Lightning by matching the truck's own values:
- 0x07B pack current: 4|14@0- x0.1 A, + = out of the pack
- 0x24C displayed SOC: 55|8@0+ x0.5 %
- 0x458 energy left: 31|12@0+ x0.05 kWh
- 0x444 cells: byte 1 and byte 2 - 40 = coldest and warmest module, C; bytes 3-4 and 5-6 / 4 = lowest and highest cell, mV
"""
from dataclasses import dataclass


def motorola(dat: bytes, start: int, length: int, signed: bool = False) -> int | None:
  """A big-endian (DBC @0) field: start is the most significant bit, in DBC bit numbering."""
  value, bit = 0, start
  for _ in range(length):
    byte, b = divmod(bit, 8)
    if byte >= len(dat):
      return None
    value = (value << 1) | ((dat[byte] >> b) & 1)
    bit = (byte + 1) * 8 + 7 if b == 0 else bit - 1
  if signed and value >= 1 << (length - 1):
    value -= 1 << length
  return value


@dataclass(frozen=True)
class CanSignal:
  name: str
  address: int
  start: int
  length: int
  scale: float = 1.0
  offset: float = 0.0
  signed: bool = False


SIGNALS = (
  CanSignal("packVoltage", 0x07A, 17, 10, 0.5),                    # Battery_Traction_1_FD1 BattTrac_U_Actl
  CanSignal("packCurrent", 0x07B, 4, 14, 0.1, signed=True),        # + = out of the pack, - = charging (as the OBD value)
  CanSignal("socBms", 0x24C, 29, 14, 0.01),                        # Battery_Traction_4_FD1 BattTracSoc2_Pc_Actl
  CanSignal("socDisplayed", 0x24C, 55, 8, 0.5),
  CanSignal("energyKwh", 0x458, 31, 12, 0.05),
  CanSignal("coolantTemp", 0x24B, 41, 8, 0.5, -60.0),              # Battery_Traction_3_FD1 BattTracClnt_Te_Actl
)
BY_ADDRESS: dict[int, tuple[CanSignal, ...]] = {}
for _s in SIGNALS:
  BY_ADDRESS[_s.address] = BY_ADDRESS.get(_s.address, ()) + (_s,)
CELLS = 0x444
CHARGE_DISPLAY = 0x440       # ChrgStat_D2_Dsply, data[0] >> 4: 8 = DC charging
ADDRESSES = set(BY_ADDRESS) | {CELLS, CHARGE_DISPLAY}


class CanValues:
  """The last value of each signal on bus 0. Feed every frame; read values() for one screen row."""

  def __init__(self):
    self.v: dict[str, float | int] = {}

  def feed(self, address: int, dat: bytes, src: int) -> None:
    if src != 0 or address not in ADDRESSES:
      return
    if address == CELLS:
      if len(dat) >= 7:
        self.v.update(packTempMin=dat[1] - 40, packTempMax=dat[2] - 40,
                      cellMvMin=int.from_bytes(dat[3:5], "big") / 4, cellMvMax=int.from_bytes(dat[5:7], "big") / 4)
      return
    if address == CHARGE_DISPLAY:
      if len(dat) >= 1:
        self.v["chargeDisplay"] = dat[0] >> 4
      return
    for sig in BY_ADDRESS[address]:
      raw = motorola(dat, sig.start, sig.length, sig.signed)
      if raw is not None:
        self.v[sig.name] = round(raw * sig.scale + sig.offset, 3)

  def row(self) -> dict:
    """The values as a screen row (the dids.py names where both have the value)."""
    r: dict[str, float | int | str] = {k: v for k, v in self.v.items() if k != "chargeDisplay"}
    disp = self.v.get("chargeDisplay")
    if disp is not None:
      r["dcStatus"] = "CHARGING" if disp == 8 else f"DISPLAY_{disp}"
    return r
