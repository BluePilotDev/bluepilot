"""BluePilot A-ICBM panda button-TX bridge (zero-hardware-mod Ford transport — Alpha, untested on-road).

Allows `bluepilot/aicbm/aicbm_daemon.py` to send short-TTL Ford `Steering_Data_FD1` (0x083)
cruise and follow-gap button presses through openpilot's existing 100 Hz `card.py` -> `sendcan` ->
`pandad` path on single-internal-panda vehicles where stock ICBM works over panda (non-TRON Fords,
and untested TRON validation targets such as F-150 / Expedition / Super Duty / Explorer), with zero
opendbc or panda firmware changes.

Safety properties:
  - Never presses unless ALL of: not REPLAY, CP.brand == "ford", not openpilotLongitudinalControl,
    and AicbmEnabled == 1. The TRON cars are allowed (BP 8 keeps stock ICBM off there because panda presses
    are untried on them), but only by the driver's explicit choice below; the USB adapter is recommended.
  - Panda TX is additionally gated behind BOTH AicbmTransport == 1 (Software Panda) AND
    ShowAdvancedControls == 1 (zero 100 Hz overhead in `card.py` in default Hardware USB CAN mode).
  - Stock ICBM and A-ICBM are never on together (availability.py). Should both be on anyway, any stock ICBM press is
    dropped from the moment A-ICBM is on until the next car start, so it can't take over in the middle of a drive.
  - Monotonic (session, seq) tracking + strict 250 ms TTL ceiling: a crashed daemon can never
    stick a button pressed, and a restarted daemon resumes immediately on seq=1.
  - Strict 0x083 single-button bit whitelist: across the full cruise/button bitmask, ONLY the
    single requested bit (Set+, Set-, Res+, or Gap) may be set.
  - Requires panda controlsAllowed + CC.enabled + cruise_engaged for Set+/Set-/Res+ (and
    cruise_engaged for Gap), matching `opendbc/safety/modes/ford.h`, and aborts immediately on
    driver brake/button intervention or request-file removal.
  - Yields immediately if `CarController` already emitted a 0x083 frame on the same tick.
"""

from __future__ import annotations

import json
import math
import os
import time
from typing import Any

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from bluepilot.aicbm.availability import AICBM_ENABLED_PARAM, aicbm_available, stock_icbm_allowed
from bluepilot.aicbm.buttons import ADDR_083, BUTTON_BITS, BUTTON_MASKS, PRESSED_BUTTONS

PANDA_TX_PATH = "/dev/shm/aicbm_panda_tx.json"
ALLOWED_BUSES = (0, 2)
MAX_TTL_S = 0.25
DUAL_HOLD_SECOND_PULSE_S = 0.05
# After the driver's button or brake: no presses for this long. As the daemon's driver_yield_s, and longer than any
# request already written can live (MAX_TTL_S). CS.buttonEvents only shows a press on the frame it starts or ends.
DRIVER_YIELD_S = 2.0

NO_OUTPUT_MODELS = (structs.CarParams.SafetyModel.silent, structs.CarParams.SafetyModel.noOutput)


def write_panda_tx_request(
    path: str,
    seq: int,
    button: str,
    payload: bytes,
    now_mono: float,
    dual_hold: bool = False,
    buses: tuple[int, ...] = ALLOWED_BUSES,
    session: int = 0,
) -> bool:
    """Atomically write a short-TTL 0x083 TX request for `card.py` to consume. Never raises."""
    if button not in PRESSED_BUTTONS or len(payload) != 8:
        return False
    clean_buses = [b for b in buses if b in ALLOWED_BUSES]
    if not clean_buses:
        return False
    ttl = 0.14 if dual_hold else 0.08
    req = {
        "session": max(0, int(session)),
        "seq": int(seq),
        "mono_exp": round(now_mono + ttl, 4),
        "button": button,
        "payload_hex": payload.hex(),
        "buses": clean_buses,
        "dual_hold": bool(dual_hold),
    }
    tmp = f"{path}.tmp.{os.getpid()}"
    try:
        with open(tmp, "w", encoding="utf-8") as fp:
            json.dump(req, fp, separators=(",", ":"))
        os.replace(tmp, path)
        return True
    except OSError:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        return False


def clear_panda_tx_request(path: str) -> None:
    """Remove any leftover TX request file cleanly. Never raises."""
    try:
        os.unlink(path)
    except OSError:
        pass


class AicbmPandaBridge:
    """Consumes short-TTL A-ICBM 0x083 button requests inside `card.py` (`controls_update`)."""

    def __init__(
        self,
        path: str = PANDA_TX_PATH,
        ford_stock_icbm_eligible: bool = False,
        block_stock_icbm: bool = False,
    ):
        self.path = path
        self.eligible = bool(ford_stock_icbm_eligible)
        self.block_stock_icbm = bool(block_stock_icbm)
        self.panda_tx_active = False
        self.aicbm_active = False
        self._last_stat_key: tuple[int, int] = (-1, -1)
        self._last_session = 0
        self._last_seq = 0
        self._driver_yield_until = -math.inf
        # Only card's control loop touches this. Optional second pulse for dual_hold (e.g. standstill Res+): (due_mono, exp_mono, button, payload, buses)
        self._second_pulse: tuple[float, float, str, bytes, tuple[int, ...]] | None = None

    @classmethod
    def from_car(cls, CP: Any, CP_SP: Any, params: Any) -> AicbmPandaBridge:
        """The bridge for this car, after setup_interfaces() has settled CP_SP and the ICBM param."""
        bridge = cls(
            ford_stock_icbm_eligible=aicbm_available(CP, CP.openpilotLongitudinalControl),
            block_stock_icbm=not stock_icbm_allowed(CP_SP, params),
        )
        bridge.update_params(params)
        return bridge

    @staticmethod
    def _read_transport_int(params: Any) -> int:
        try:
            raw = params.get("AicbmTransport")
            if raw is None:
                return 0
            if isinstance(raw, bytes):
                raw = raw.decode("ascii", errors="ignore")
            return int(str(raw).strip())
        except Exception:
            return 0

    def update_params(self, params: Any) -> None:
        """Called from `card.py`'s background `params_thread` (~10 Hz). Never raises."""
        try:
            active = self.eligible and bool(params.get_bool(AICBM_ENABLED_PARAM))
            if active:
                self.block_stock_icbm = True
            # AicbmTransport == 1 (Software Panda) requires ShowAdvancedControls == 1; default 0 (Hardware USB CAN) skips panda TX polling.
            self.panda_tx_active = (
                active and self._read_transport_int(params) == 1 and bool(params.get_bool("ShowAdvancedControls"))
            )
            self.aicbm_active = active
        except Exception:
            self.panda_tx_active = False
            self.aicbm_active = False

    def filter_stock_icbm(self, cc_sp: Any) -> Any:
        """CarControlSP for the car, without stock ICBM's press where it must not press (a capnp reader is copied)."""
        if not self.block_stock_icbm:
            return cc_sp
        if str(cc_sp.intelligentCruiseButtonManagement.sendButton) == "none":
            return cc_sp
        quiet = cc_sp.as_builder()
        quiet.intelligentCruiseButtonManagement.sendButton = "none"
        return quiet.as_reader()

    def add_presses(self, can_sends: list[CanData], CC: Any, CS: Any, panda_states: Any) -> list[CanData]:
        """What card sends this frame, plus A-ICBM's press if there is one and the car and the panda allow it."""
        if not self.panda_tx_active:
            return can_sends
        pandas = [ps for ps in panda_states if ps.safetyModel not in NO_OUTPUT_MODELS]
        return self.extend_can_sends(
            can_sends,
            CC.enabled and bool(pandas) and all(ps.controlsAllowed for ps in pandas),
            CS.cruiseState.enabled,
            driver_intervened=bool(CS.brakePressed or CS.buttonEvents),
        )

    @staticmethod
    def _validate_request(req: Any, now_mono: float) -> tuple[int, int, float, str, bytes, tuple[int, ...], bool] | None:
        if not isinstance(req, dict):
            return None
        session = req.get("session", 0)
        if not isinstance(session, int) or isinstance(session, bool) or session < 0:
            return None
        seq = req.get("seq")
        if not isinstance(seq, int) or isinstance(seq, bool) or seq <= 0:
            return None
        mono_exp = req.get("mono_exp")
        if not isinstance(mono_exp, (int, float)) or isinstance(mono_exp, bool) or not math.isfinite(float(mono_exp)):
            return None
        exp = float(mono_exp)
        if exp < now_mono or (exp - now_mono) > MAX_TTL_S:
            return None
        button = req.get("button")
        if not isinstance(button, str) or button not in PRESSED_BUTTONS:
            return None
        payload_hex = req.get("payload_hex")
        if not isinstance(payload_hex, str) or len(payload_hex) != 16:
            return None
        try:
            payload = bytes.fromhex(payload_hex)
        except ValueError:
            return None
        if len(payload) != 8:
            return None
        bi, mask = BUTTON_BITS[button]
        for mask_byte, mask_bits in BUTTON_MASKS.items():
            expected = mask if mask_byte == bi else 0
            if (payload[mask_byte] & mask_bits) != expected:
                return None
        raw_buses = req.get("buses")
        if not isinstance(raw_buses, list) or not raw_buses:
            return None
        buses = tuple(b for b in raw_buses if isinstance(b, int) and not isinstance(b, bool) and b in ALLOWED_BUSES)
        if not buses:
            return None
        dual_hold = bool(req.get("dual_hold", False))
        return session, seq, exp, button, payload, buses, dual_hold

    @staticmethod
    def _allowed_for_state(button: str, controls_allowed: bool, cruise_engaged: bool) -> bool:
        if button == "gap_toggle":
            return bool(cruise_engaged)
        return bool(controls_allowed and cruise_engaged)

    def _emit_frames(self, can_sends: list[CanData], payload: bytes, buses: tuple[int, ...]) -> None:
        for bus in buses:
            can_sends.append(CanData(ADDR_083, payload, bus))

    def extend_can_sends(
        self,
        can_sends: list[CanData],
        controls_allowed: bool,
        cruise_engaged: bool,
        now_mono: float | None = None,
        driver_intervened: bool = False,
    ) -> list[CanData]:
        """Append any fresh, validated A-ICBM 0x083 frame(s) to `can_sends`. Never raises."""
        try:
            if not self.panda_tx_active:
                self._second_pulse = None
                return can_sends

            now = time.monotonic() if now_mono is None else now_mono
            if driver_intervened:
                self._driver_yield_until = now + DRIVER_YIELD_S
            if now < self._driver_yield_until:
                self._second_pulse = None
                return can_sends

            has_existing_083 = any(m[0] == ADDR_083 for m in can_sends)

            # 1. Serve scheduled second pulse of a dual_hold (e.g. standstill Res+)
            if self._second_pulse is not None:
                due, exp, button, payload, buses = self._second_pulse
                if (
                    now > exp
                    or not self._allowed_for_state(button, controls_allowed, cruise_engaged)
                    or not os.path.exists(self.path)
                ):
                    self._second_pulse = None
                elif now >= due:
                    self._second_pulse = None
                    if not has_existing_083:
                        self._emit_frames(can_sends, payload, buses)
                        return can_sends

            # 2. Check for a newly written request file (stat-gated for near-zero 100 Hz overhead)
            try:
                st = os.stat(self.path)
                stat_key = (st.st_ino, st.st_mtime_ns)
                if stat_key == self._last_stat_key:
                    return can_sends
                self._last_stat_key = stat_key
                with open(self.path, encoding="utf-8") as fp:
                    raw = json.load(fp)
            except (OSError, ValueError):
                return can_sends

            parsed = self._validate_request(raw, now)
            if parsed is None:
                return can_sends
            session, seq, exp, button, payload, buses, dual_hold = parsed
            if session < self._last_session:
                return can_sends
            if session == self._last_session and seq <= self._last_seq:
                return can_sends
            self._last_session = session
            self._last_seq = seq

            if has_existing_083 or not self._allowed_for_state(button, controls_allowed, cruise_engaged):
                return can_sends

            self._emit_frames(can_sends, payload, buses)
            if dual_hold and (now + DUAL_HOLD_SECOND_PULSE_S) <= exp:
                self._second_pulse = (now + DUAL_HOLD_SECOND_PULSE_S, exp, button, payload, buses)
            return can_sends
        except Exception:
            return can_sends
