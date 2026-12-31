"""The cruise and steering-wheel button bits of Ford's Steering_Data_FD1 (0x083), shared by the daemon and card's bridge.

Checked on a 2025 Maverick XLT Hybrid's steering-column bus.
"""
from __future__ import annotations

ADDR_083 = 0x083

# name -> (byte, bit mask)
BUTTON_BITS: dict[str, tuple[int, int]] = {
    "cancel":     (1, 0x01),  # CcAslButtnCnclPress
    "res":        (3, 0x02),  # CcAsllButtnResPress
    "set_inc":    (3, 0x08),  # CcAslButtnSetIncPress
    "set_dec":    (3, 0x10),  # CcAslButtnSetDecPress
    "gap_toggle": (4, 0x01),  # AccButtnGapTogglePress
    "btn_on_off": (4, 0x40),  # CcButtnOnOffPress
    "tja_toggle": (5, 0x01),  # TjaButtnOnOffPress
}

# byte -> every cruise, gap and lane button bit in it, named above or not. Any of them set means the driver is pressing.
BUTTON_MASKS: dict[int, int] = {1: 0x1F, 2: 0x3F, 3: 0xFF, 4: 0xE1, 5: 0x01}

# The only buttons A-ICBM presses
PRESSED_BUTTONS = ("set_inc", "set_dec", "res", "gap_toggle")
