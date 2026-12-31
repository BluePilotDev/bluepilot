#!/usr/bin/env python3
"""BluePilot A-ICBM (Advanced ICBM) daemon (Ford stock ACC Alpha — USB CAN slcan & Panda).

Runs on BluePilot bp-7.1-tron (comma four):
  - Subscribes to Cereal (carState, carControl, longitudinalPlanSP, radarState; + can if --dynamic-gap, --live-state, or --params-dir)
  - Reads live SCCM 0x083 frames on /dev/ttyACM0 (CANable 2.0 / RH02 PRO slcan)
  - Drives stock Ford ACC set speed via post-RX phase-locked 0x083 pulses down to 15 mph
    while keeping stock Ford ACC + AEB 100% ON and preserving instant physical driver priority.

Safety defaults:
  - Runs in --dry-run (hardware listen-only M1+O, zero TX possible) unless BOTH
    --live-tx and --confirm-tx are explicitly passed.
  - Any physical steering-wheel cruise/gap button observed on /dev/ttyACM0 RX
    immediately yields TX for 2.0 s.
  - Conserved pulse-credit transport clears owed Set+/Set- debt ONLY on real
    carState.cruiseState.speedCluster ACK (never forgiven on timeout).
  - Dashcam lock (--dashcam-lock, default ON) polls BluePilot's OpenpilotEnabledToggle
    param and suppresses all HS2 TX while sunnypilot is turned off.

Usage:
  # Dry-run listen-only smoke test (zero TX possible):
  /usr/local/venv/bin/python /data/openpilot/bluepilot/aicbm/aicbm_daemon.py --dry-run --debug

  # Live run with every feature toggled explicitly:
  /usr/local/venv/bin/python /data/openpilot/bluepilot/aicbm/aicbm_daemon.py --live-tx --confirm-tx \\
      --vtsc --mtsc --lead-prebrake --antisurge --auto-resume --saved-restore --dynamic-gap
"""

from __future__ import annotations

import argparse
import collections
import dataclasses
import errno
import fcntl
import glob
import json
import math
import os
import select
import signal
import sys
import termios
import time
from typing import Any
from collections.abc import Callable

try:
    from bluepilot.aicbm.panda_bridge import (
        AICBM_HEARTBEAT_PATH,
        PANDA_TX_PATH,
        clear_aicbm_heartbeat,
        clear_panda_tx_request,
        write_aicbm_heartbeat,
        write_panda_tx_request,
    )
except ImportError:
    from panda_bridge import (  # type: ignore[no-redef]
        AICBM_HEARTBEAT_PATH,
        PANDA_TX_PATH,
        clear_aicbm_heartbeat,
        clear_panda_tx_request,
        write_aicbm_heartbeat,
        write_panda_tx_request,
    )

ADDR_083 = 0x083
ADDR_18A = 0x18A
ADDR_3B3 = 0x3B3
MS_TO_MPH = 2.2369362920544
MPH_TO_MS = 1.0 / MS_TO_MPH
V_UNSET_MS = 90.0  # > ~201 mph; sunnypilot V_CRUISE_UNSET is 255.0

# Verified in ford_lincoln_base_pt.dbc BO_ 131 Steering_Data_FD1 (WiprFront_D_Stat, byte 0 bits 3..0 [C][V]):
# 4=MAN_INT_ON, 5=MAN_LOW, 6=MAN_HIGH, 9=AUTO_LOW, 10=AUTO_HIGH (ignores 0..3 off, 7 mist, 8 wash, 15 nodata)
ACTIVE_RAIN_WIPER_STATES = frozenset({4, 5, 6, 9, 10})

# Verified live on 2025 Maverick XLT Hybrid HS2 CAN (SCCM C226A, 2026-12-12 [V]):
BUTTON_BITS: dict[str, tuple[int, int]] = {
    "cancel":     (1, 0x01),  # CcAslButtnCnclPress
    "res":        (3, 0x02),  # CcAsllButtnResPress
    "set_inc":    (3, 0x08),  # CcAslButtnSetIncPress
    "set_dec":    (3, 0x10),  # CcAslButtnSetDecPress
    "gap_toggle": (4, 0x01),  # AccButtnGapTogglePress
    "btn_on_off": (4, 0x40),  # CcButtnOnOffPress
    "tja_toggle": (5, 0x01),  # TjaButtnOnOffPress
}

# Physical cruise/gap/lane button abort mask per byte in SCCM 0x083 RX
PHYSICAL_ABORT_MASK: dict[int, int] = {
    1: 0x1F,
    2: 0x3F,
    3: 0xFF,
    4: 0xE1,
    5: 0x01,
}

OP_ENABLED_PARAM = "OpenpilotEnabledToggle"
DASHCAM_POLL_S = 1.0
CONTROL_POLL_S = 1.0
AICBM_PARAMS_POLL_S = 1.0
AICBM_PARAMS_DIR = "/data/params/d"
AICBM_TUNING_FILE = "/data/aicbm_tuning.json"
AICBM_ENABLED_PARAM = "AicbmEnabled"
AICBM_TRANSPORT_PARAM = "AicbmTransport"
AICBM_ADVANCED_PARAM = "ShowAdvancedControls"
AICBM_OFFSET_PARAM = "AicbmAutospeedOffset"
AICBM_OFFSET_MODE_PARAM = "AicbmAutospeedOffsetMode"  # 0 = AicbmAutospeedOffset everywhere, 1 = the two below
AICBM_OFFSET_ROAD_PARAMS = ("AicbmAutospeedOffsetStreet", "AicbmAutospeedOffsetHighway")
AUTOSPEED_HIGHWAY_LIMIT_MPH = 55  # a posted limit from here up uses the highway offset
AICBM_DEBUG_PARAM = "AicbmDebug"
AICBM_GAP_PROFILE_PARAM = "AicbmGapProfile"
AICBM_GAP_BAND_PARAMS = ("AicbmGapCity", "AicbmGapSuburban", "AicbmGapHighway")  # bars 1..4, used by the Custom profile
AICBM_GAP_RAIN_PARAM = "AicbmGapRain"
AICBM_PREBRAKE_FEEL_PARAM = "AicbmPrebrakeFeel"
AICBM_CURVE_FEEL_PARAM = "AicbmCurveFeel"
AICBM_HYSTERESIS_MIN_GAP_S = 4.0
LIVE_STATE_RECENT = 8
CRUISE_MPH_MIN = 20
CRUISE_MPH_MAX = 85
AUTOSPEED_OFFSET_MIN = -5
AUTOSPEED_OFFSET_MAX = 15
PENDING_CRUISE_EXPIRY_S = 180.0
SLCAN_MAX_BUF_BYTES = 16384
SLCAN_MAX_POLL_BYTES = 65536
CAR_STATE_STALE_S = 0.5
PLANNER_STALE_S = 1.0
LIGHT_STALE_S = 10.0  # 0x3B3 comes at 2 Hz and the conflated `can` socket misses some of it
DEBUG_PROBE_JSONL_INTERVAL_S = 0.25


class SlcanDisconnectedError(OSError):
    """Raised when the slcan serial link hits EOF or an unrecoverable I/O error."""


def detect_physical_buttons(data: bytes) -> list[str]:
    """Return active physical cruise/gap/lane button names in an 8-byte SCCM 0x083 frame."""
    if len(data) != 8:
        return []
    hits: list[str] = []
    for name, (bi, mask) in BUTTON_BITS.items():
        if data[bi] & mask:
            hits.append(name)
    if not hits:
        for bi, mask in PHYSICAL_ABORT_MASK.items():
            if data[bi] & mask:
                hits.append(f"raw_b{bi}_0x{data[bi] & mask:02x}")
    return hits


def logged_reason(reason: str, cruise_enabled: bool) -> str:
    """The reason as the logs track it. With cruise off, an unnamed 0x083 bit counts as cruise_not_engaged: a parked
    2025 Maverick flickers CcAslButtnDeny_B_Actl (raw_b2_0x10) for minutes, and each flicker was two log lines."""
    if not cruise_enabled and reason.startswith("physical_rx_yield:raw_"):
        return "cruise_not_engaged"
    return reason


def build_083_tx_payload(base_data: bytes, button: str) -> bytes:
    """Mirror live 8-byte SCCM 0x083 frame and set exactly one requested button bit."""
    if len(base_data) != 8:
        raise ValueError(f"Expected 8-byte 0x083 base frame, got {len(base_data)}")
    if button not in BUTTON_BITS:
        raise ValueError(f"Unknown button {button!r}")
    bi, mask = BUTTON_BITS[button]
    out = bytearray(base_data)
    out[bi] |= mask
    return bytes(out)


def format_slcan_tx(arb_id: int, payload: bytes) -> bytes:
    return f"t{arb_id:03X}{len(payload)}{payload.hex().upper()}\r".encode("ascii")


def parse_slcan_line(line: bytes) -> tuple[int, bytes] | None:
    if not line or line[0:1] != b"t" or len(line) < 5:
        return None
    try:
        arb_id = int(line[1:4], 16)
        dlc = int(line[4:5], 16)
        if dlc > 8 or len(line) < 5 + 2 * dlc:
            return None
        return arb_id, bytes.fromhex(line[5:5 + 2 * dlc].decode("ascii"))
    except ValueError:
        return None


class SlcanHs2Link:
    """Non-blocking CANable 2.0 (canable2-fw) 500 kbps slcan link on /dev/ttyACM0.

    Uses M1+O (silent/listen-only) in dry_run mode and M0+O (normal) in live mode.
    """

    def __init__(self, port: str, dry_run: bool = True, delay_ms: float = 12.0):
        self.port = port
        self.dry_run = dry_run
        self.delay_ms = delay_ms
        self.fd: int | None = None
        self._buf = bytearray()
        self.last_083: bytes | None = None
        self.last_083_time: float = 0.0
        self.last_wiper_stat: int = 0
        self.rx_083_count: int = 0
        self.tx_count: int = 0

    def open(self) -> None:
        self.fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 1
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

        # CANable 2.0 (normaldotcom/canable2-fw): M1=silent, M0=normal, then O=open
        for cmd in (b"C\r", b"S6\r", b"M1\r" if self.dry_run else b"M0\r", b"O\r"):
            os.write(self.fd, cmd)
            time.sleep(0.05)
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.write(self.fd, b"C\r")
                time.sleep(0.02)
            except OSError:
                pass
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None

    def poll(self, timeout_s: float = 0.01) -> list[str]:
        """Drain incoming slcan frames; return any physical cruise/gap buttons seen on 0x083.

        Raises SlcanDisconnectedError on serial hangup/EOF (USB unplug/reset) or non-EAGAIN read
        error so the daemon exits cleanly and lets the supervisor wait for the port to re-enumerate.
        """
        if self.fd is None:
            return []
        poller = select.poll()
        poller.register(self.fd, select.POLLIN | select.POLLERR | select.POLLHUP | select.POLLNVAL)
        events = poller.poll(max(0, int(timeout_s * 1000)))
        if events:
            _, ev_mask = events[0]
            if ev_mask & (select.POLLERR | select.POLLNVAL):
                raise SlcanDisconnectedError(f"serial poll error mask=0x{ev_mask:x}")
            read_total = 0
            while read_total < SLCAN_MAX_POLL_BYTES:
                try:
                    chunk = os.read(self.fd, min(8192, SLCAN_MAX_POLL_BYTES - read_total))
                except BlockingIOError:
                    break
                except OSError as exc:
                    if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                        break
                    raise SlcanDisconnectedError(f"serial read error: {exc}") from exc
                if not chunk:
                    if read_total == 0:
                        raise SlcanDisconnectedError("EOF on serial port")
                    # On Linux TTYs with VMIN=0, a subsequent read on an empty buffer returns b""
                    # rather than EAGAIN; only treat 0 bytes on the first read (or POLLHUP) as EOF.
                    break
                self._buf.extend(chunk)
                read_total += len(chunk)
                # Only loop for another read if more bytes are immediately ready.
                more = poller.poll(0)
                if not more or not (more[0][1] & select.POLLIN):
                    break
            if (ev_mask & select.POLLHUP) and read_total == 0:
                raise SlcanDisconnectedError("HUP on serial port")

        physical_hits: list[str] = []
        now = time.monotonic()
        while True:
            idx_r = self._buf.find(b"\r")
            idx_n = self._buf.find(b"\n")
            idxs = [i for i in (idx_r, idx_n) if i != -1]
            if not idxs:
                break
            cut = min(idxs)
            line = bytes(self._buf[:cut])
            del self._buf[:cut + 1]
            parsed = parse_slcan_line(line)
            if parsed and parsed[0] == ADDR_083 and len(parsed[1]) == 8:
                data = parsed[1]
                self.rx_083_count += 1
                self.last_083_time = now
                self.last_wiper_stat = data[0] & 0x0F
                hits = detect_physical_buttons(data)
                if hits:
                    physical_hits.extend(hits)
                else:
                    self.last_083 = data
        if len(self._buf) > SLCAN_MAX_BUF_BYTES:
            del self._buf[:-SLCAN_MAX_BUF_BYTES]
        return physical_hits

    def send_button(
        self,
        button: str,
        now: float,
        dual_hold: bool = False,
        max_since_rx_ms: float = 35.0,
    ) -> tuple[bool, str, list[str]]:
        """Transmit one phase-locked post-RX 0x083 pulse (or log-only if dry_run).

        Measured on 2025 Maverick (route 00000056 [V]): 36/36 pulses with >=39 ms
        before the next 100 ms SCCM idle frame ACKed cleanly, while 9/9 dropped
        pulses landed <=32 ms before SCCM idle. Waiting for a fresh SCCM RX when
        since_rx_ms > max_since_rx_ms guarantees >=65 ms clean pulse width.
        """
        if self.last_083 is None or (now - self.last_083_time) > 0.25:
            return False, "stale_or_missing_083", []
        if self.dry_run:
            tx_payload = build_083_tx_payload(self.last_083, button)
            self.tx_count += 1
            return True, f"dry_run:{tx_payload.hex()}", []
        if self.fd is None:
            return False, "port_closed", []

        # Phase-lock to [delay_ms, max_since_rx_ms] after a fresh SCCM 0x083 RX
        cur = time.monotonic()
        since_rx_ms = (cur - self.last_083_time) * 1000.0
        if since_rx_ms > max_since_rx_ms:
            prev_rx_count = self.rx_083_count
            deadline = cur + 0.13
            while time.monotonic() < deadline:
                hits = self.poll(timeout_s=0.005)
                if hits:
                    return False, f"aborted_physical_rx:{','.join(hits)}", hits
                if self.rx_083_count != prev_rx_count:
                    break
            cur = time.monotonic()
            since_rx_ms = (cur - self.last_083_time) * 1000.0
            if since_rx_ms > max_since_rx_ms:
                return False, "missed_sccm_rx_window", []

        if since_rx_ms < self.delay_ms:
            time.sleep((self.delay_ms - since_rx_ms) / 1000.0)
            # Re-check RX right before firing so we never collide with a physical press
            hits = self.poll(timeout_s=0.0)
            if hits:
                return False, f"aborted_physical_rx:{','.join(hits)}", hits

        tx_offset_ms = (time.monotonic() - self.last_083_time) * 1000.0
        tx_payload = build_083_tx_payload(self.last_083, button)
        wire = format_slcan_tx(ADDR_083, tx_payload)
        try:
            os.write(self.fd, wire)
        except OSError as exc:
            raise SlcanDisconnectedError(f"serial write error: {exc}") from exc
        dual_abort_hits: list[str] = []
        if dual_hold:
            # Second frame at +38 ms stays well inside the same 100 ms SCCM slot (~50 ms margin).
            # Re-poll RX before firing the second frame so a physical press wins immediately.
            time.sleep(0.038)
            dual_abort_hits = self.poll(timeout_s=0.0)
            if not dual_abort_hits:
                try:
                    os.write(self.fd, wire)
                except OSError as exc:
                    raise SlcanDisconnectedError(f"serial write error: {exc}") from exc
        self.tx_count += 1
        suffix = f":dual_aborted_rx:{','.join(dual_abort_hits)}" if dual_abort_hits else ""
        return True, f"tx:{tx_payload.hex()}@{tx_offset_ms:.1f}ms{suffix}", dual_abort_hits


class PandaFordLink:
    """Zero-hardware-mod Ford panda button transport via openpilot `can` RX + `card.py` TX bridge.

    Reads live main-bus `0x083` (`Steering_Data_FD1`) frames from a non-conflated openpilot `can`
    socket (strictly `src == 0` on the internal panda, never TX echo `>= 128`) for
    idle-frame mirroring, wiper status, and instant physical-button abort detection. Sends button
    pulses as short-TTL atomic requests consumed by `AicbmPandaBridge` inside `openpilot/selfdrive/car/card.py`.
    """

    def __init__(self, tx_path: str = PANDA_TX_PATH, dry_run: bool = True):
        self.tx_path = tx_path
        self.dry_run = dry_run
        self.last_083: bytes | None = None
        self.last_083_time: float = 0.0
        self.rx_083_count: int = 0
        self.tx_count: int = 0
        self.last_wiper_stat: int = 0
        self._session: int = max(1, time.monotonic_ns())
        self._seq: int = 0

    def open(self) -> None:
        clear_panda_tx_request(self.tx_path)

    def close(self) -> None:
        clear_panda_tx_request(self.tx_path)

    def poll(self, timeout_s: float = 0.02) -> list[str]:
        if timeout_s > 0:
            time.sleep(timeout_s)
        return []

    def ingest_083_frame(self, dat: bytes, now: float) -> list[str]:
        """Ingest a bus-0 RX 0x083 frame; return any physical driver buttons detected."""
        if len(dat) != 8:
            return []
        self.rx_083_count += 1
        self.last_wiper_stat = dat[0] & 0x0F
        hits = detect_physical_buttons(dat)
        if hits:
            clear_panda_tx_request(self.tx_path)  # card yields to the driver on its own; don't leave it a press either
            return hits
        self.last_083 = dat
        self.last_083_time = now
        return []

    def send_button(self, button: str, now: float, dual_hold: bool = False) -> tuple[bool, str, list[str]]:
        if self.last_083 is None or (now - self.last_083_time) > 0.5:
            return False, "no_recent_083_rx", []
        tx_payload = build_083_tx_payload(self.last_083, button)
        if self.dry_run:
            self.tx_count += 1
            return True, f"dry_run_panda:{tx_payload.hex()}", []
        self._seq += 1
        ok = write_panda_tx_request(
            self.tx_path,
            seq=self._seq,
            button=button,
            payload=tx_payload,
            now_mono=time.monotonic(),
            dual_hold=dual_hold,
            session=self._session,
        )
        if not ok:
            return False, "panda_tx_write_failed", []
        self.tx_count += 1
        return True, f"panda_tx:{tx_payload.hex()}:seq={self._seq}", []


@dataclasses.dataclass
class VehicleSnapshot:
    """Clean, Cereal-independent snapshot fed into TargetArbitrator & BoundedButtonTransport."""
    now: float
    v_ego_ms: float
    cluster_mph: int
    cruise_enabled: bool
    cruise_available: bool
    standstill: bool
    gas_pressed: bool
    brake_pressed: bool
    left_blinker: bool
    right_blinker: bool
    cruise_standstill: bool = False
    cc_resume: bool = False
    lat_accel_ms2: float = 0.0
    # BluePilot longitudinalPlanSP curve targets (m/s, >= V_UNSET_MS when inactive)
    scc_map_enabled: bool = False
    scc_map_active: bool = False
    scc_map_v_target_ms: float = 255.0
    scc_vision_enabled: bool = False
    scc_vision_active: bool = False
    scc_vision_v_target_ms: float = 255.0
    # What that target was made from, so AicbmCurveFeel can set how much to slow (vision_curve_speed)
    scc_vision_entering: bool = False
    scc_vision_a_target_ms2: float = 0.0
    scc_vision_pred_lat_accel_ms2: float = 0.0
    # Lead inputs (radarState.leadOne)
    lead_status: bool = False
    lead_d_rel_m: float = 255.0
    lead_v_ms: float = 0.0
    lead_a_ms2: float = 0.0
    lead_track_id: int = -1
    # Dynamic follow-gap inputs (0x18A ACCDATA_3 + 0x083 wiper stat)
    gap_bars: int = 0  # 1..4 live bar setting (0 = unknown)
    gap_popup_open: bool = False
    wiper_stat: int = 0
    # Speed limit inputs (longitudinalPlanSP.speedLimit.resolver)
    speed_limit_valid: bool = False
    speed_limit_mph: int = 0
    speed_limit_source: str = ""
    # Optional Autospeed inputs (modelV2; only populated when --autospeed is active)
    model_v_p20_ms: float = 255.0
    model_v_p80_ms: float = 255.0
    model_desired_accel: float = 0.0
    model_should_stop: bool = False
    # Physical steering-wheel buttons observed on /dev/ttyACM0 RX this tick
    physical_rx_buttons: tuple[str, ...] = ()


@dataclasses.dataclass
class DaemonConfig:
    floor_mph: int = 15
    curve_max_drop_frac: float = 0.30
    curve_min_drop_mph: int = 2
    curve_entry_persist_s: float = 0.15
    curve_entry_gap_tol_s: float = 0.25
    # How much to slow for a Vision curve (AicbmCurveFeel): 0 a little, 1 medium, 2 a lot. See vision_curve_speed.
    curve_amount: int = 1
    # Curve target floor + descent pace, the same for every amount (99 = floor off).
    # The VTSC/MTSC target may not fall more than curve_below_current_mph below current speed (so it steps
    # down as the car slows and still reaches a sharp curve's speed), and curve Set- presses are paced at
    # curve_set_minus_interval_s rather than the global set_minus_interval_s. curve_below_limit_mph (tuning
    # file only) also holds the target near the posted limit: off by default, because a curve can need far
    # less than the limit.
    curve_below_limit_mph: int = 99
    curve_below_current_mph: int = 10
    curve_set_minus_interval_s: float = 0.30
    max_burst: int = 3
    set_minus_interval_s: float = 0.20
    set_plus_interval_s: float = 0.20
    ack_timeout_s: float = 1.2
    max_ack_timeout_retries: int = 3
    driver_yield_s: float = 2.0
    recovery_max_lat_accel_ms2: float = 0.75
    # C1 (hysteresis): pre-brake fires at <= 22 s TTC; recovery waits until > 30 s TTC.
    recovery_hold_lead_ttc_s: float = 30.0
    # C2 (dwell): wait 3 s after last Set- or closing-lead inside recovery_hold_lead_ttc_s before Set+.
    recovery_dwell_s: float = 3.0
    # C3 (lead-speed cap): while a slower lead is closing, cap recovery to lead speed + margin.
    recovery_cap_to_closing_lead: bool = True
    hold_release_delay_s: float = 1.8
    curve_hold_release_delay_s: float = 3.0
    # B1: debounce downward ratchet before retaining as recovery hold (clicks are never delayed).
    hold_latch_persist_s: float = 0.5
    hold_latch_gap_tol_s: float = 0.4
    # Feature toggles (all switchable via uniform --<feat> / --no-<feat> CLI flags)
    enable_vtsc: bool = True
    enable_mtsc: bool = False
    enable_lead_prebrake: bool = False
    enable_antisurge: bool = False
    enable_auto_resume: bool = False
    enable_saved_restore: bool = False
    enable_dynamic_gap: bool = False
    enable_autospeed: bool = False
    # Auto Speed's model half ("Slowing for the road"): False = posted limit + offset only (the limit
    # tracker still sets your speed; no modelV2 v_p20 / desired-accel caps).
    enable_autospeed_model: bool = True
    # Smoothed Autospeed v2 (Option A: speed-limit + offset road speed, open-road modelV2 slowdowns,
    # hands-off behind lead cars < 120 m, fast recovery on pull-away / road clear)
    autospeed_limit_offset_mph: int = 5
    # (street, highway) offsets used instead of the one above, or None
    autospeed_road_offsets_mph: tuple[int, int] | None = None
    autospeed_limit_persist_s: float = 1.5
    autospeed_lead_inhibit_d_m: float = 120.0
    autospeed_tau_down_s: float = 1.5
    autospeed_tau_up_s: float = 0.7
    autospeed_offset_mph: float = 2.0
    autospeed_entry_min_drop_mph: float = 4.0
    autospeed_entry_drop_frac: float = 0.10
    autospeed_entry_decel_low: float = -0.25
    autospeed_entry_decel_high: float = -0.40
    autospeed_high_speed_mph: float = 60.0
    autospeed_down_hyst_mph: float = 2.0
    autospeed_up_hyst_mph: float = 2.0
    autospeed_up_dwell_s: float = 0.5
    autospeed_release_accel_ms2: float = 0.35
    # B4 saved-speed restore tuning
    saved_restore_min_gap_mph: int = 2
    saved_restore_expiry_s: float = 180.0
    saved_restore_res_window_s: float = 1.0
    saved_restore_cluster_tol_mph: int = 1
    # Lead pre-brake & traffic-speed recovery cap tuning. The TTC gate is 22 s (was 18: the 18-22 s band held 20
    # candidate groups in the daemon logs, nearly all of which fired again within a second anyway) and the target
    # glides down instead of stepping straight to v_safe: the drop rate is lead_prebrake_max_drop_mph_s at the
    # threshold, scaled up with a_req so a hard closure still falls at the 5 mph/s press pace.
    lead_prebrake_max_d_m: float = 145.0
    lead_prebrake_max_ttc_s: float = 22.0
    lead_prebrake_min_v_rel_ms: float = 3.0
    lead_prebrake_a_req_thresh: float = 0.95
    lead_prebrake_comfort_decel: float = 0.95
    lead_prebrake_persist_s: float = 0.20
    lead_prebrake_max_drop_mph_s: float = 2.5
    lead_follow_cap_max_d_m: float = 70.0
    lead_follow_cap_margin_mph: int = 3
    # Guarded accelerating-lead pre-brake release & fast recovery (green-light pull-away)
    lead_accel_tau_up_s: float = 0.45
    lead_accel_tau_down_s: float = 0.10
    lead_accel_min_d_m: float = 25.0
    lead_accel_min_v_lead_ms: float = 3.0
    lead_accel_min_raw_ttc_s: float = 5.0
    lead_accel_proj_thresh_ms2: float = 0.35
    lead_accel_recover_thresh_ms2: float = 0.40
    lead_accel_proj_s: float = 2.0
    lead_accel_max_ms2: float = 1.5
    lead_accel_min_dec_gap_s: float = 0.8
    lead_accel_track_d_jump_m: float = 5.0
    lead_accel_track_v_drop_ms: float = 2.0
    # Anti-surge tuning
    antisurge_min_gap_mph: float = 3.5
    # Signal-intent arming only while moving: a blinker at a crawl/stop is a turn, not a lane-change trim.
    antisurge_signal_min_v_mph: float = 30.0
    antisurge_lead_max_d_m: float = 100.0
    # A vision lead jitters: up-jumps of 8-26 m in one 0.2 s frame are its own noise, not a lane
    # change (max seen across 18 drives: 26.2 m old model, 22.8 new). 30 m clears every observed
    # noise jump while a real lead->far-car swap (30 -> 90 m in the runs 11-12 case) still fires.
    antisurge_lead_jump_m: float = 30.0
    antisurge_lead_left_persist_s: float = 0.25
    # Ramp-back rate interpolation: 3 mph/s at <= 45 mph saved, +0.04 mph/s per mph above that, max 4 mph/s.
    antisurge_ramp_base_mph_s: float = 3.0
    antisurge_ramp_ref_mph: float = 45.0
    antisurge_ramp_slope_mph_s_per_mph: float = 0.04
    antisurge_ramp_max_mph_s: float = 4.0
    # Auto-resume tuning
    auto_resume_standstill_s: float = 2.5
    auto_resume_lead_v_ms: float = 0.7
    auto_resume_lead_d_open_m: float = 1.0
    auto_resume_cooldown_s: float = 1.5
    # Dynamic follow-gap tuning
    gap_band_edges_mph: tuple[float, float] = (35.0, 55.0)
    gap_band_bars: tuple[int, int, int] = (1, 2, 2)
    gap_hysteresis_mph: float = 5.0
    gap_min_change_mph: float = 15.0
    gap_min_change_hyst_mph: float = 3.0
    gap_band_persist_s: float = 8.0
    gap_change_cooldown_s: float = 10.0
    gap_press_interval_s: float = 0.45
    gap_max_presses_per_change: int = 6
    gap_fail_cooldown_s: float = 30.0
    gap_driver_yield_s: float = 60.0
    gap_rain_extra_bars: int = 1  # added while the wipers run, capped at bar 4 (0 = off, 3 = always bar 4)
    gap_rain_hold_s: float = 45.0
    gap_cutin_min_v_mph: float = 50.0
    gap_cutin_max_thw_s: float = 1.00
    gap_cutin_jump_thw_s: float = 1.25
    gap_cutin_jump_drop_m: float = 8.0
    gap_cutin_jump_window_s: float = 2.0
    gap_cutin_max_dv_mph: float = 3.5
    gap_cutin_persist_s: float = 0.20
    gap_cutin_inhibit_in_rain: bool = True
    gap_cutin_hold_s: float = 8.0

    def limit_offset_for(self, limit_mph: int) -> int:
        """Auto Speed's offset for a posted limit."""
        if self.autospeed_road_offsets_mph is None:
            return self.autospeed_limit_offset_mph
        return self.autospeed_road_offsets_mph[int(limit_mph >= AUTOSPEED_HIGHWAY_LIMIT_MPH)]


@dataclasses.dataclass
class TargetDecision:
    target_mph: int
    source: str
    reduction_active: bool
    reason: str = ""
    v_rel_ms: float = 0.0
    ttc_s: float = 0.0
    candidate: dict[str, Any] | None = None
    lead_pulling_away: bool = False
    lead_v_proj_ms: float = 0.0


# From sunnypilot's SmartCruiseControlVision (test_vision_constants_match_sunnypilot keeps them equal)
SCC_V_MIN_MS = 20.0 / 3.6
SCC_V_HORIZON_S = 4.0
SCC_V_LAT_ACCEL_MAX = 2.0
CURVE_A_LITTLE, CURVE_MEDIUM, CURVE_A_LOT = 0, 1, 2
CURVE_A_LITTLE_FRAC = 0.8  # share of the predicted cornering force "a little" slows for


def vision_curve_speed(snap: VehicleSnapshot, amount: int) -> float:
    """The speed (m/s) to slow to for a Vision curve.

    While entering a bend sunnypilot publishes curve speed + a_target * 4 s. That second part, up to 9 mph lower, is
    there to make openpilot's own longitudinal control brake smoothly. A-ICBM uses the number as a cruise set speed,
    where it is only extra slowing.
      a lot     sunnypilot's number as published
      medium    the curve speed itself
      a little  the curve speed for a bend CURVE_A_LITTLE_FRAC as sharp. That discount fades out as the measured
                cornering force nears sunnypilot's 2.0 m/s^2 limit: a bend that really is sharp gets the medium speed."""
    v_out, a_target, pred = snap.scc_vision_v_target_ms, snap.scc_vision_a_target_ms2, snap.scc_vision_pred_lat_accel_ms2
    if amount == CURVE_A_LOT or v_out >= V_UNSET_MS or not math.isfinite(a_target):
        return v_out
    curve = v_out - a_target * SCC_V_HORIZON_S
    if amount == CURVE_A_LITTLE and curve > SCC_V_MIN_MS + 1e-3 and math.isfinite(pred) and pred > 0.0:
        measured = abs(snap.lat_accel_ms2) if math.isfinite(snap.lat_accel_ms2) else pred
        sure = measured - 2.0 * max(0.0, SCC_V_LAT_ACCEL_MAX - measured)  # 1.6 -> 0.8, 1.8 -> 1.4, 2.0 -> 2.0
        curve /= math.sqrt(max(CURVE_A_LITTLE_FRAC, min(1.0, sure / pred)))
    # Mid-bend and leaving, a_target follows the force the car measures, so it stays
    return curve if snap.scc_vision_entering else curve + a_target * SCC_V_HORIZON_S


class TargetArbitrator:
    """Computes desired ACC cluster setpoint from VTSC / MTSC / LeadPrebrake / AntiSurge."""

    def __init__(self, cfg: DaemonConfig):
        self.cfg = cfg
        self._curve_start_t: float | None = None
        self._curve_last_seen_t: float = -1e9
        self._curve_active: bool = False
        self._lead_prebrake_start_t: float | None = None
        self._pb_target_mph: float | None = None
        self._pb_last_t: float = -1e9
        self._a_lead_ema: float = 0.0
        self._a_lead_last_t: float = -1e9
        self._a_lead_prev_d_m: float = 255.0
        self._a_lead_prev_v_ms: float = 0.0
        self._a_lead_prev_track_id: int = -1
        self._antisurge_active: bool = False
        self._antisurge_cap_mph: float = 255.0
        self._antisurge_last_step_t: float = 0.0
        self._prev_lead_d_m: float = 0.0
        self._antisurge_saved_mph: int = 0
        self._antisurge_trg: str = ""
        self._limit_ref_t: float = -1e9
        self._lead_left_since: float | None = None
        self._autospeed_ema_mph: float | None = None
        self._autospeed_last_t: float = -1e9
        self._autospeed_active: bool = False
        self._autospeed_hold_mph: int | None = None
        self._autospeed_up_since: float | None = None
        self._autospeed_override_floor_mph: int | None = None

    def reset_autospeed(self) -> None:
        self._autospeed_ema_mph = None
        self._autospeed_last_t = -1e9
        self._autospeed_active = False
        self._autospeed_hold_mph = None
        self._autospeed_up_since = None
        self._autospeed_override_floor_mph = None

    def reset_lead_accel(self) -> None:
        self._a_lead_ema = 0.0
        self._a_lead_last_t = -1e9
        self._a_lead_prev_d_m = 255.0
        self._a_lead_prev_v_ms = 0.0
        self._a_lead_prev_track_id = -1

    def reset(self) -> None:
        self._curve_start_t = None
        self._curve_last_seen_t = -1e9
        self._curve_active = False
        self._lead_prebrake_start_t = None
        self._pb_target_mph = None
        self._pb_last_t = -1e9
        self.reset_lead_accel()
        self._antisurge_active = False
        self._antisurge_cap_mph = 255.0
        self._antisurge_last_step_t = 0.0
        self._prev_lead_d_m = 0.0
        self._antisurge_saved_mph = 0
        self._antisurge_trg = ""
        self._limit_ref_t = -1e9
        self._lead_left_since = None
        self.reset_autospeed()

    def _update_lead_accel(self, snap: VehicleSnapshot) -> float:
        """Asymmetric EMA on radar lead acceleration with instant reset on track swap / cut-in."""
        if (not snap.lead_status) or not (0.5 < snap.lead_d_rel_m < self.cfg.lead_prebrake_max_d_m):
            self._a_lead_ema = 0.0
            self._a_lead_last_t = snap.now
            self._a_lead_prev_d_m = 255.0
            self._a_lead_prev_v_ms = 0.0
            self._a_lead_prev_track_id = -1
            return 0.0
        a_raw = snap.lead_a_ms2 if math.isfinite(snap.lead_a_ms2) else 0.0
        v_lc = max(0.0, snap.lead_v_ms)
        dt = snap.now - self._a_lead_last_t
        track_changed = (
            snap.lead_track_id >= 0
            and self._a_lead_prev_track_id >= 0
            and snap.lead_track_id != self._a_lead_prev_track_id
        )
        d_jumped = abs(snap.lead_d_rel_m - self._a_lead_prev_d_m) > self.cfg.lead_accel_track_d_jump_m
        v_dropped = (self._a_lead_prev_v_ms - v_lc) > self.cfg.lead_accel_track_v_drop_ms
        if dt <= 0.0 or dt > 1.0 or track_changed or d_jumped or v_dropped:
            # Conservative on new/swapped track: never carry prior positive accel onto a new lead.
            self._a_lead_ema = min(0.0, a_raw)
        else:
            tau = self.cfg.lead_accel_tau_up_s if a_raw > self._a_lead_ema else self.cfg.lead_accel_tau_down_s
            alpha = dt / (tau + dt) if (tau + dt) > 0.0 else 1.0
            self._a_lead_ema += alpha * (a_raw - self._a_lead_ema)
        self._a_lead_last_t = snap.now
        self._a_lead_prev_d_m = snap.lead_d_rel_m
        self._a_lead_prev_v_ms = v_lc
        self._a_lead_prev_track_id = snap.lead_track_id
        return self._a_lead_ema

    def _prebrake_glide(self, tgt: int, start_mph: int, a_req: float, now: float) -> int:
        """Rate-limit the pre-brake target so a gentle closure trims the set speed instead of taking a bite.

        Starting from start_mph (the current set speed), the presented target falls no faster than
        lead_prebrake_max_drop_mph_s scaled by max(1, a_req / lead_prebrake_a_req_thresh): at the threshold the set
        speed trims ~2.5 mph/s, and by a_req 1.9 it is back at the 5 mph/s press pace the old step to v_safe hit at
        once. The first tick always offers one press (start_mph - 1) so the ramp starts immediately.
        """
        if self._pb_target_mph is None:
            self._pb_target_mph = max(float(tgt), float(start_mph) - 1.0)
            self._pb_last_t = now
            return int(self._pb_target_mph)
        dt = min(max(now - self._pb_last_t, 0.0), 0.5)
        self._pb_last_t = now
        rate = self.cfg.lead_prebrake_max_drop_mph_s * max(1.0, a_req / max(self.cfg.lead_prebrake_a_req_thresh, 1e-6))
        if tgt >= self._pb_target_mph:
            self._pb_target_mph = float(tgt)
        else:
            self._pb_target_mph = max(float(tgt), self._pb_target_mph - rate * dt)
        return int(math.floor(self._pb_target_mph))

    @staticmethod
    def _antisurge_cap_for(v_mph: float) -> float:
        """Anti-surge set-speed cap: +0.5..+1.5 mph above v_ego (centered at +1 mph).

        Ford ACC cruises ~0.5-1 mph below its cluster set speed. Capping right at ceil(v - 0.1)
        caused ACC to back off on lane changes, which then tripped the blinker live-cap ratchet
        down another 1-2 mph (e.g. route 0000003c t=15350s: 71.1 -> 71 -> 70 -> 69.1 mph).
        Using floor(v + 0.5) + 1 keeps the cap at 71 when doing 70.0, holding speed without drag.
        """
        return float(math.floor(v_mph + 0.5) + 1)

    def _antisurge_rate_mph_s(self, saved_mph: int) -> float:
        """Ramp-back rate: 3 mph/s at <= 45 mph saved, +0.04 mph/s per mph above, capped at 4 mph/s."""
        base = self.cfg.antisurge_ramp_base_mph_s
        rate = base + max(0.0, float(saved_mph) - self.cfg.antisurge_ramp_ref_mph) * self.cfg.antisurge_ramp_slope_mph_s_per_mph
        return min(rate, self.cfg.antisurge_ramp_max_mph_s)

    def compute(self, snap: VehicleSnapshot, saved_mph: int) -> TargetDecision:
        v_ego_mph = snap.v_ego_ms * MS_TO_MPH
        candidates: list[tuple[int, str, str]] = [(saved_mph, "cruise", "saved")]

        # 1. Curve slowdowns (MTSC / VTSC): 15 mph floor, 30% max drop cap, min drop + persistence entry
        curve_min_mph = max(self.cfg.floor_mph, int(round(saved_mph * (1.0 - self.cfg.curve_max_drop_frac))))
        # Watchlist #7 floor: no more than curve_below_current_mph below the current speed and, only if the
        # tuning file asks for it, no lower than the posted limit minus curve_below_limit_mph. 99 = off.
        curve_floor_mph = curve_min_mph
        if self.cfg.curve_below_limit_mph < 99 and snap.speed_limit_valid and snap.speed_limit_mph > 0:
            curve_floor_mph = max(curve_floor_mph, snap.speed_limit_mph - self.cfg.curve_below_limit_mph)
        if self.cfg.curve_below_current_mph < 99:
            curve_floor_mph = max(curve_floor_mph, int(round(v_ego_mph - self.cfg.curve_below_current_mph)))
        curve_raw: list[tuple[int, str, str]] = []

        if self.cfg.enable_mtsc and snap.scc_map_enabled and snap.scc_map_v_target_ms < V_UNSET_MS:
            tgt = max(curve_floor_mph, int(round(snap.scc_map_v_target_ms * MS_TO_MPH)))
            if tgt < saved_mph:
                curve_raw.append((tgt, "sccMap", f"mtsc={tgt}mph"))

        if self.cfg.enable_vtsc and snap.scc_vision_enabled and snap.scc_vision_v_target_ms < V_UNSET_MS:
            tgt = max(curve_floor_mph, int(round(vision_curve_speed(snap, self.cfg.curve_amount) * MS_TO_MPH)))
            if tgt < saved_mph:
                curve_raw.append((tgt, "sccVision", f"vtsc={tgt}mph"))

        if curve_raw:
            c_tgt, c_src, c_rsn = min(curve_raw, key=lambda item: item[0])
            drop_mph = saved_mph - c_tgt
            if self._curve_active:
                self._curve_last_seen_t = snap.now
                candidates.append((c_tgt, c_src, c_rsn))
            elif drop_mph >= self.cfg.curve_min_drop_mph:
                if self._curve_start_t is None:
                    self._curve_start_t = snap.now
                self._curve_last_seen_t = snap.now
                if (snap.now - self._curve_start_t) >= self.cfg.curve_entry_persist_s:
                    self._curve_active = True
                    candidates.append((c_tgt, c_src, c_rsn))
            elif (snap.now - self._curve_last_seen_t) > self.cfg.curve_entry_gap_tol_s:
                self._curve_start_t = None
        elif (snap.now - self._curve_last_seen_t) > self.cfg.curve_entry_gap_tol_s:
            self._curve_start_t = None
            self._curve_active = False

        # 2. Smooth lead pre-braking (only for real slowdowns/stops; hands-off in steady car-following)
        lead_probe: dict[str, Any] | None = None
        lead_ttc_s: float = 0.0
        lead_v_rel_ms: float = 0.0
        lead_pulling_away: bool = False
        lead_v_proj_ms: float = max(0.0, snap.lead_v_ms) if snap.lead_status else 0.0
        a_lead_ema = self._update_lead_accel(snap) if self.cfg.enable_lead_prebrake else 0.0
        if self.cfg.enable_lead_prebrake and snap.lead_status and 0.5 < snap.lead_d_rel_m < self.cfg.lead_prebrake_max_d_m:
            v_lead_clamped = max(0.0, snap.lead_v_ms)
            v_rel_raw = snap.v_ego_ms - v_lead_clamped
            raw_ttc_s = snap.lead_d_rel_m / v_rel_raw if v_rel_raw > 0.5 else 1e9
            use_proj = (
                snap.lead_d_rel_m >= self.cfg.lead_accel_min_d_m
                and v_lead_clamped >= self.cfg.lead_accel_min_v_lead_ms
                and a_lead_ema >= self.cfg.lead_accel_proj_thresh_ms2
                and raw_ttc_s >= self.cfg.lead_accel_min_raw_ttc_s
            )
            v_lead_eff = (
                v_lead_clamped + min(a_lead_ema, self.cfg.lead_accel_max_ms2) * self.cfg.lead_accel_proj_s
                if use_proj
                else v_lead_clamped
            )
            lead_v_proj_ms = v_lead_eff
            lead_pulling_away = (
                use_proj
                and a_lead_ema >= self.cfg.lead_accel_recover_thresh_ms2
                and (
                    v_lead_eff >= snap.v_ego_ms
                    or (v_lead_clamped >= snap.v_ego_ms - 1.5 and snap.lead_d_rel_m >= 30.0)
                )
            )
            v_lead_mph = v_lead_eff * MS_TO_MPH
            v_rel_closing = snap.v_ego_ms - v_lead_eff
            stop_dist = max(snap.lead_d_rel_m - 8.0, 4.0)
            a_req = (snap.v_ego_ms * snap.v_ego_ms - v_lead_eff * v_lead_eff) / (2.0 * stop_dist) if v_rel_closing > 0 else 0.0
            closing_fast_raw = v_rel_closing >= self.cfg.lead_prebrake_min_v_rel_ms and a_req >= self.cfg.lead_prebrake_a_req_thresh
            close_slowing_raw = (
                snap.lead_d_rel_m < 45.0
                and v_rel_closing >= 2.5
                and a_req >= self.cfg.lead_prebrake_a_req_thresh
                and (saved_mph - v_lead_mph) >= 6.0
            )
            ttc_s = snap.lead_d_rel_m / v_rel_closing if v_rel_closing > 0.5 else 1e9
            lead_v_rel_ms = max(0.0, v_rel_closing)
            lead_ttc_s = ttc_s if ttc_s < 1e8 else 0.0
            ttc_ok = bool(lead_ttc_s) and lead_ttc_s <= self.cfg.lead_prebrake_max_ttc_s
            closing_fast = closing_fast_raw and ttc_ok
            close_slowing_lead = close_slowing_raw and ttc_ok

            v_safe_sq = v_lead_eff * v_lead_eff + 2.0 * self.cfg.lead_prebrake_comfort_decel * max(0.0, stop_dist - 10.0)
            v_safe_mph = math.sqrt(max(0.0, v_safe_sq)) * MS_TO_MPH
            if close_slowing_raw:
                v_safe_mph = min(v_safe_mph, v_lead_mph)
            if (
                (closing_fast_raw or close_slowing_raw)
                and snap.v_ego_ms > self.cfg.floor_mph * MPH_TO_MS
                and v_safe_mph <= v_ego_mph + 1.0
            ):
                lead_probe = {
                    "d_m": round(snap.lead_d_rel_m, 1),
                    "a_req": round(a_req, 2),
                    "v_ego_mph": round(v_ego_mph, 1),
                    "v_lead_mph": round(v_lead_mph, 1),
                    "v_rel_ms": round(lead_v_rel_ms, 2),
                    "ttc_s": round(lead_ttc_s, 1) if lead_ttc_s else None,
                    "suppressed": None if ttc_ok else "ttc_gate",
                }
            if snap.v_ego_ms > self.cfg.floor_mph * MPH_TO_MS and (closing_fast or close_slowing_lead):
                if self._lead_prebrake_start_t is None:
                    self._lead_prebrake_start_t = snap.now
                if (snap.now - self._lead_prebrake_start_t) >= self.cfg.lead_prebrake_persist_s:
                    lead_floor_mph = max(self.cfg.floor_mph, int(round(v_lead_mph)))
                    if v_safe_mph <= v_ego_mph + 1.0:
                        tgt = max(lead_floor_mph, int(math.floor(v_safe_mph)))
                        if tgt < saved_mph:
                            # An earlier slowdown can leave the set speed well below saved: ramping from saved
                            # would hold every Set- back until the ramp fell past the set speed.
                            start_mph = min(saved_mph, snap.cluster_mph) if snap.cluster_mph > 0 else saved_mph
                            tgt = self._prebrake_glide(tgt, start_mph, a_req, snap.now)
                            if tgt < saved_mph:
                                candidates.append((tgt, "leadPrebrake", f"d={snap.lead_d_rel_m:.0f}m a_req={a_req:.2f}"))
            else:
                self._lead_prebrake_start_t = None
                self._pb_target_mph = None
        else:
            self._lead_prebrake_start_t = None
            self._pb_target_mph = None

        # 3. Lane-change / lead-clear anti-surge ramp
        if self.cfg.enable_antisurge:
            lead_limited = (
                snap.lead_status
                and snap.lead_d_rel_m < self.cfg.antisurge_lead_max_d_m
                and (saved_mph - v_ego_mph) >= self.cfg.antisurge_min_gap_mph
            )
            blinker = snap.left_blinker or snap.right_blinker
            # Signal intent alone is enough: driver is about to change lanes, so cap to current speed
            # even when the radar shows no lead (open lane) or the lead is further than the lead gate.
            signal_cap = (
                blinker
                and (saved_mph - v_ego_mph) >= self.cfg.antisurge_min_gap_mph
                and v_ego_mph >= self.cfg.antisurge_signal_min_v_mph
            )
            left_now = (snap.now - self._limit_ref_t) <= 1.0 + self.cfg.antisurge_lead_left_persist_s and (
                (not snap.lead_status)
                or (snap.lead_d_rel_m - self._prev_lead_d_m) >= self.cfg.antisurge_lead_jump_m
            )
            if left_now:
                if self._lead_left_since is None:
                    self._lead_left_since = snap.now
            else:
                self._lead_left_since = None
                if lead_limited:
                    self._limit_ref_t = snap.now
                    self._prev_lead_d_m = snap.lead_d_rel_m
            lead_left = (
                self._lead_left_since is not None
                and (snap.now - self._lead_left_since) >= self.cfg.antisurge_lead_left_persist_s
            )
            if signal_cap or lead_left:
                if not self._antisurge_active:
                    self._antisurge_active = True
                    self._antisurge_cap_mph = max(self.cfg.floor_mph, self._antisurge_cap_for(v_ego_mph))
                    self._antisurge_last_step_t = snap.now
                    self._antisurge_saved_mph = saved_mph
                    self._antisurge_trg = "blinker" if signal_cap else "lead_left"
            if self._antisurge_active and saved_mph != self._antisurge_saved_mph:
                self._antisurge_active = False

            if self._antisurge_active:
                catching = (
                    snap.lead_status
                    and snap.lead_d_rel_m < self.cfg.lead_follow_cap_max_d_m
                    and self._antisurge_cap_mph
                    >= max(0.0, snap.lead_v_ms) * MS_TO_MPH + self.cfg.lead_follow_cap_margin_mph
                )
                if blinker:
                    self._antisurge_last_step_t = snap.now
                    # Traffic can keep slowing while the signal is on: keep the cap at current speed.
                    live_cap = max(self.cfg.floor_mph, self._antisurge_cap_for(v_ego_mph))
                    if live_cap < self._antisurge_cap_mph:
                        self._antisurge_cap_mph = live_cap
                elif catching:
                    self._antisurge_last_step_t = snap.now
                elif self._antisurge_cap_mph > snap.cluster_mph:
                    pass  # wait for the cluster ACK; the step timer keeps running so the rate stays honest
                elif (snap.now - self._antisurge_last_step_t) >= (1.0 / self._antisurge_rate_mph_s(saved_mph)):
                    self._antisurge_cap_mph += 1.0
                    self._antisurge_last_step_t = snap.now
                cap_int = int(self._antisurge_cap_mph)
                if cap_int >= saved_mph:
                    self._antisurge_active = False
                else:
                    candidates.append((max(self.cfg.floor_mph, cap_int), "antiSurge",
                                       f"ramp={cap_int}mph trg={self._antisurge_trg}"))

        # 4. Smoothed Autospeed v2 (open-road modelV2 slowdowns; hands-off behind lead cars; fast speed-up)
        lead_inhibit = (
            snap.lead_status
            and 0.5 < snap.lead_d_rel_m < self.cfg.autospeed_lead_inhibit_d_m
        )
        if self.cfg.enable_autospeed and lead_inhibit:
            # Stock Ford ACC + leadPrebrake own lead-car following: release cleanly so we never
            # drag Ford's set speed down behind a lead or pin pull-away acceleration.
            self._autospeed_ema_mph = float(saved_mph)
            self._autospeed_last_t = snap.now
            self._autospeed_active = False
            self._autospeed_hold_mph = None
            self._autospeed_up_since = None
            self._autospeed_override_floor_mph = None
        elif self.cfg.enable_autospeed and self.cfg.enable_autospeed_model and snap.model_v_p20_ms < V_UNSET_MS:
            raw_down_mph = (
                float(self.cfg.floor_mph)
                if snap.model_should_stop
                else max(
                    float(self.cfg.floor_mph),
                    min(float(saved_mph), snap.model_v_p20_ms * MS_TO_MPH + self.cfg.autospeed_offset_mph),
                )
            )
            up_ms = (
                max(snap.model_v_p20_ms, snap.model_v_p80_ms)
                if snap.model_v_p80_ms < V_UNSET_MS
                else snap.model_v_p20_ms
            )
            raw_up_mph = (
                float(self.cfg.floor_mph)
                if snap.model_should_stop
                else max(
                    float(self.cfg.floor_mph),
                    min(float(saved_mph), up_ms * MS_TO_MPH + self.cfg.autospeed_offset_mph),
                )
            )
            if self._autospeed_ema_mph is None or (snap.now - self._autospeed_last_t) > 5.0:
                self._autospeed_ema_mph = float(saved_mph)
                self._autospeed_active = False
                self._autospeed_hold_mph = None
                self._autospeed_up_since = None
                self._autospeed_override_floor_mph = None
            else:
                dt = min(max(snap.now - self._autospeed_last_t, 0.0), 0.5)
                if raw_down_mph < self._autospeed_ema_mph:
                    raw_for_ema = raw_down_mph
                    tau = self.cfg.autospeed_tau_down_s
                elif raw_up_mph > self._autospeed_ema_mph:
                    raw_for_ema = raw_up_mph
                    tau = self.cfg.autospeed_tau_up_s
                else:
                    raw_for_ema = self._autospeed_ema_mph
                    tau = self.cfg.autospeed_tau_up_s
                alpha = dt / (tau + dt) if (tau + dt) > 0.0 else 1.0
                self._autospeed_ema_mph += alpha * (raw_for_ema - self._autospeed_ema_mph)
            self._autospeed_last_t = snap.now
            ema = self._autospeed_ema_mph

            if not self._autospeed_active:
                min_drop = max(self.cfg.autospeed_entry_min_drop_mph, saved_mph * self.cfg.autospeed_entry_drop_frac)
                decel_thresh = (
                    self.cfg.autospeed_entry_decel_high
                    if saved_mph >= self.cfg.autospeed_high_speed_mph
                    else self.cfg.autospeed_entry_decel_low
                )
                if ema <= (saved_mph - min_drop) and (snap.model_desired_accel <= decel_thresh or snap.model_should_stop):
                    self._autospeed_active = True
                    self._autospeed_hold_mph = max(self.cfg.floor_mph, int(round(ema)))
                    self._autospeed_up_since = None
                    self._autospeed_override_floor_mph = None
            else:
                assert self._autospeed_hold_mph is not None
                fast_release = (
                    (not snap.model_should_stop)
                    and snap.model_desired_accel >= self.cfg.autospeed_release_accel_ms2
                    and (
                        raw_up_mph >= saved_mph - 2.0
                        or raw_up_mph >= self._autospeed_hold_mph + 5.0
                        or v_ego_mph < 20.0
                    )
                )
                at_floor_tail = (
                    raw_down_mph <= self.cfg.floor_mph
                    and ema <= (self.cfg.floor_mph + 0.6)
                    and self._autospeed_hold_mph > self.cfg.floor_mph
                )
                if fast_release:
                    self._autospeed_active = False
                    self._autospeed_hold_mph = None
                    self._autospeed_up_since = None
                    self._autospeed_override_floor_mph = None
                    self._autospeed_ema_mph = float(saved_mph)
                elif ema <= (self._autospeed_hold_mph - self.cfg.autospeed_down_hyst_mph) or at_floor_tail:
                    self._autospeed_hold_mph = (
                        self.cfg.floor_mph if at_floor_tail else max(self.cfg.floor_mph, int(round(ema)))
                    )
                    self._autospeed_up_since = None
                elif ema >= (self._autospeed_hold_mph + self.cfg.autospeed_up_hyst_mph):
                    if self._autospeed_up_since is None:
                        self._autospeed_up_since = snap.now
                    elif (snap.now - self._autospeed_up_since) >= self.cfg.autospeed_up_dwell_s:
                        self._autospeed_hold_mph = min(saved_mph, int(round(ema)))
                        self._autospeed_up_since = None
                        if self._autospeed_hold_mph >= saved_mph - 1:
                            self._autospeed_active = False
                            self._autospeed_hold_mph = None
                            self._autospeed_override_floor_mph = None
                else:
                    self._autospeed_up_since = None

            if self._autospeed_active and self._autospeed_hold_mph is not None:
                tgt = self._autospeed_hold_mph
                if self._autospeed_override_floor_mph is not None and not snap.model_should_stop:
                    tgt = max(tgt, self._autospeed_override_floor_mph)
                if tgt >= saved_mph:
                    self._autospeed_active = False
                    self._autospeed_hold_mph = None
                    self._autospeed_override_floor_mph = None
                else:
                    candidates.append((
                        max(self.cfg.floor_mph, tgt),
                        "autospeed",
                        f"ema={ema:.0f}mph{' stop' if snap.model_should_stop else ''}",
                    ))
        else:
            self.reset_autospeed()

        best_mph, best_src, best_reason = min(candidates, key=lambda item: item[0])
        best_mph = max(self.cfg.floor_mph, min(saved_mph, best_mph))
        return TargetDecision(
            target_mph=best_mph,
            source=best_src,
            reduction_active=(best_src != "cruise" and best_mph < saved_mph),
            reason=best_reason,
            v_rel_ms=lead_v_rel_ms,
            ttc_s=lead_ttc_s,
            candidate=lead_probe,
            lead_pulling_away=lead_pulling_away,
            lead_v_proj_ms=lead_v_proj_ms,
        )


@dataclasses.dataclass
class ActionCommand:
    button: str | None  # "set_dec" | "set_inc" | "res" | "gap_toggle" | None
    dual_hold: bool = False
    reason: str = ""
    target_mph: int = 0
    saved_mph: int = 0
    source: str = "cruise"
    pending_dec: int = 0
    pending_inc: int = 0


class BoundedButtonTransport:
    """Conserved pulse-credit / cluster-ACK cruise button scheduler with instant driver yield."""

    def __init__(self, cfg: DaemonConfig, arbitrator: TargetArbitrator | None = None):
        self.cfg = cfg
        self.arbitrator = arbitrator or TargetArbitrator(cfg)
        self.v_cruise_saved_mph: int | None = None
        self.last_cluster_mph: int | None = None
        self.pending_dec: int = 0
        self.pending_inc: int = 0
        # Per-press timestamps, FIFO like the credits: the timeout watchdog ages the oldest *owed*
        # press, so a sustained burst whose ACKs keep arriving never trips a false timeout.
        self._dec_ts: list[float] = []
        self._inc_ts: list[float] = []
        # Credits dropped by an ack-timeout retry; a late cluster ACK may still land — consume these
        # first so a late ACK is never mistaken for a driver set-speed change.
        self._late_dec: int = 0
        self._late_inc: int = 0
        self._late_t: float = -1e9
        self.last_tx_t: float = -1e9
        self.oldest_pending_t: float | None = None
        self.driver_yield_until: float = -1e9
        self.override_slowdown_event: bool = False
        self.hold_target_mph: int | None = None
        self.hold_source: str = ""
        self._lower_candidate_target: int | None = None
        self._lower_candidate_since: float = 0.0
        self._lower_candidate_last_t: float = -1e9
        self.last_reduction_t: float = -1e9
        self.ack_stalled: bool = False
        self.consecutive_ack_timeouts: int = 0
        self._sync_saved_mode: str | None = None
        self._standstill_since: float | None = None
        self._standstill_lead_d_m: float | None = None
        self._last_resume_t: float = -1e9
        # C2 dwell timers survive reset() so a quick re-engage after a slowdown still waits.
        self._last_auto_dec_t: float = -1e9
        self._last_hold_band_t: float = -1e9
        self.last_decision: TargetDecision | None = None
        self._saved_src: str = "none"
        # B4 speed memory survives reset() between a brake capture and the next engage.
        self._mem_mph: int | None = None
        self._mem_cluster_mph: int | None = None
        self._mem_t: float = -1e9
        self._last_res_rx_t: float = -1e9
        # Pending cruise preset queued while cruise is off (e.g. at a stop light); survives reset().
        self._pending_cruise_mph: int | None = None
        self._pending_cruise_t: float = -1e9
        # Option A Autospeed speed-limit tracking state (reset on disengage / feature toggle)
        self._as_sl_candidate: int | None = None
        self._as_sl_since: float = 0.0
        self._as_applied_sl_target: int | None = None
        self.events: list[dict[str, Any]] = []
        self.debug_events: list[dict[str, Any]] = []

    def set_pending_cruise(self, mph: int, now: float) -> None:
        self._pending_cruise_mph = mph
        self._pending_cruise_t = now

    def clear_pending_cruise(self) -> None:
        self._pending_cruise_mph = None
        self._pending_cruise_t = -1e9

    def _refresh_oldest(self) -> None:
        """Oldest owed press time across both directions (drives the ack-timeout watchdog)."""
        fronts = [q[0] for q in (self._dec_ts, self._inc_ts) if q]
        self.oldest_pending_t = min(fronts) if fronts else None

    def _clear_credits(self) -> None:
        self.pending_dec = 0
        self.pending_inc = 0
        self._dec_ts.clear()
        self._inc_ts.clear()
        self.oldest_pending_t = None
        self._late_dec = 0
        self._late_inc = 0
        self._late_t = -1e9
        self.ack_stalled = False
        self.consecutive_ack_timeouts = 0

    def reset(self) -> None:
        self.v_cruise_saved_mph = None
        self._saved_src = "none"
        self.last_cluster_mph = None
        self._clear_credits()
        self.override_slowdown_event = False
        self.hold_target_mph = None
        self.hold_source = ""
        self._lower_candidate_target = None
        self._lower_candidate_since = 0.0
        self._lower_candidate_last_t = -1e9
        self._sync_saved_mode = None
        self._standstill_since = None
        self._standstill_lead_d_m = None
        self._as_sl_candidate = None
        self._as_sl_since = 0.0
        self._as_applied_sl_target = None
        self.arbitrator.reset()

    def _clear_memory(self, reason: str) -> None:
        if self._mem_mph is not None:
            self.events.append({"event": "saved_memory_cleared", "reason": reason, "mem_mph": self._mem_mph})
        self._mem_mph = None
        self._mem_cluster_mph = None
        self._mem_t = -1e9

    def _maybe_capture_memory(self, snap: VehicleSnapshot) -> None:
        """On brake while engaged: remember driver speed if daemon had lowered cluster speed."""
        if not self.cfg.enable_saved_restore or not snap.brake_pressed or self.v_cruise_saved_mph is None:
            return
        if self.v_cruise_saved_mph - snap.cluster_mph < self.cfg.saved_restore_min_gap_mph:
            return
        if (self._mem_mph, self._mem_cluster_mph) == (self.v_cruise_saved_mph, snap.cluster_mph):
            return
        self._mem_mph = self.v_cruise_saved_mph
        self._mem_cluster_mph = snap.cluster_mph
        self._mem_t = snap.now
        self.events.append({
            "event": "saved_capture", "mem_mph": self._mem_mph,
            "cluster_mph": snap.cluster_mph, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
        })

    def _consume_memory_on_engage(self, snap: VehicleSnapshot) -> None:
        """First engaged tick after capture: restore only on a Res engage that landed where expected."""
        mem, mem_cluster = self._mem_mph, self._mem_cluster_mph
        res_engage = (snap.now - self._last_res_rx_t) <= self.cfg.saved_restore_res_window_s
        landed = mem_cluster is not None and abs(snap.cluster_mph - mem_cluster) <= self.cfg.saved_restore_cluster_tol_mph
        worth_it = mem is not None and mem >= snap.cluster_mph + self.cfg.saved_restore_min_gap_mph
        if res_engage and landed and worth_it:
            self.v_cruise_saved_mph = mem
            self._saved_src = "memory"
            self.last_cluster_mph = snap.cluster_mph
            self.events.append({
                "event": "saved_restore", "mem_mph": mem,
                "cluster_mph": snap.cluster_mph, "engage_button": "res",
            })
            self._mem_mph = None
            self._mem_cluster_mph = None
            self._mem_t = -1e9
            return
        why = "set_engage" if not res_engage else ("res_landed_elsewhere" if not landed else "nothing_to_restore")
        self._clear_memory(f"engage_without_restore:{why}")

    def _reduction_pending(self, now: float) -> bool:
        """True while a slowdown is active or inside the ratchet debounce window."""
        return self.hold_target_mph is not None or (
            now - self.last_reduction_t
        ) <= (self.cfg.hold_latch_persist_s + self.cfg.hold_latch_gap_tol_s)

    def _reconcile_cluster_ack(self, cluster_mph: int, now: float) -> None:
        """Clear owed credits ONLY on observed cluster speed movement."""
        if self.last_cluster_mph is None:
            self.last_cluster_mph = cluster_mph
            return
        prev = self.last_cluster_mph
        delta = cluster_mph - prev
        if delta == 0:
            return
        self.last_cluster_mph = cluster_mph
        acked = 0
        late = 0
        unexplained = abs(delta)

        if delta < 0:
            unexplained = -delta
            if self.pending_dec > 0:
                acked = min(self.pending_dec, unexplained)
                self.pending_dec -= acked
                del self._dec_ts[:acked]
                self.consecutive_ack_timeouts = 0
                unexplained -= acked
                if self.pending_dec == 0 and self.pending_inc == 0:
                    self.oldest_pending_t = None
                    self.ack_stalled = False
                else:
                    self._refresh_oldest()
            if unexplained > 0 and self._late_dec > 0 and (now - self._late_t) <= 2.0 * self.cfg.ack_timeout_s:
                late = min(self._late_dec, unexplained)
                self._late_dec -= late
                unexplained -= late
                self.consecutive_ack_timeouts = 0
            if unexplained > 0:
                self.v_cruise_saved_mph = cluster_mph
                self._saved_src = "driver"
                self._clear_credits()
                self.driver_yield_until = max(self.driver_yield_until, now + self.cfg.driver_yield_s)
        elif delta > 0:
            unexplained = delta
            if self.pending_inc > 0:
                acked = min(self.pending_inc, unexplained)
                self.pending_inc -= acked
                del self._inc_ts[:acked]
                self.consecutive_ack_timeouts = 0
                unexplained -= acked
                if self.pending_dec == 0 and self.pending_inc == 0:
                    self.oldest_pending_t = None
                    self.ack_stalled = False
                else:
                    self._refresh_oldest()
            if unexplained > 0 and self._late_inc > 0 and (now - self._late_t) <= 2.0 * self.cfg.ack_timeout_s:
                late = min(self._late_inc, unexplained)
                self._late_inc -= late
                unexplained -= late
                self.consecutive_ack_timeouts = 0
            if unexplained > 0:
                self.v_cruise_saved_mph = max(self.v_cruise_saved_mph or cluster_mph, cluster_mph)
                self._saved_src = "driver"
                if self.hold_source == "autospeed" or (self.arbitrator._autospeed_active and self.hold_source in ("", "autospeed")):
                    # Driver nudged speed up during an Autospeed slowdown: hold at the driver's new speed
                    # rather than fighting back down or auto-climbing all the way to saved_mph.
                    self.arbitrator._autospeed_override_floor_mph = max(
                        self.arbitrator._autospeed_override_floor_mph or 0, cluster_mph
                    )
                    if self.hold_target_mph is not None and cluster_mph > self.hold_target_mph:
                        self.hold_target_mph = cluster_mph
                elif self.hold_target_mph is not None and cluster_mph > self.hold_target_mph:
                    self.override_slowdown_event = True
                self._clear_credits()
                self.driver_yield_until = max(self.driver_yield_until, now + self.cfg.driver_yield_s)

        self.debug_events.append({
            "event": "cluster_ack", "prev_mph": prev, "cluster_mph": cluster_mph,
            "delta": delta, "acked": acked, "late": late, "unexplained": unexplained,
            "saved_mph": self.v_cruise_saved_mph, "saved_src": self._saved_src,
            "pending_dec": self.pending_dec, "pending_inc": self.pending_inc,
        })

    def on_physical_rx(
        self,
        buttons: tuple[str, ...] | list[str],
        now: float,
        cruise_enabled: bool,
        cluster_mph: int,
    ) -> ActionCommand:
        """Apply immediate driver-priority semantics for physical steering-wheel 0x083 RX."""
        self._clear_credits()
        self.driver_yield_until = max(self.driver_yield_until, now + self.cfg.driver_yield_s)
        if "set_inc" in buttons:
            if self.hold_source == "autospeed" or (self.arbitrator._autospeed_active and self.hold_source in ("", "autospeed")):
                if cruise_enabled and cluster_mph >= self.cfg.floor_mph:
                    nxt_floor = min(self.v_cruise_saved_mph or (cluster_mph + 1), cluster_mph + 1)
                    self.arbitrator._autospeed_override_floor_mph = max(
                        self.arbitrator._autospeed_override_floor_mph or 0, nxt_floor
                    )
                    self.arbitrator._autospeed_last_t = now
                    if self.hold_target_mph is not None and nxt_floor > self.hold_target_mph:
                        self.hold_target_mph = nxt_floor
            elif self._reduction_pending(now):
                self.override_slowdown_event = True
            self._sync_saved_mode = "inc"
            if cruise_enabled and cluster_mph >= self.cfg.floor_mph:
                self.v_cruise_saved_mph = max(self.v_cruise_saved_mph or cluster_mph, cluster_mph)
                self._saved_src = "driver"
        elif "set_dec" in buttons:
            self._sync_saved_mode = "dec"
            if cruise_enabled and cluster_mph >= self.cfg.floor_mph:
                self.v_cruise_saved_mph = cluster_mph
                self._saved_src = "driver"
        elif "cancel" in buttons or "btn_on_off" in buttons:
            self._clear_memory("cancel" if "cancel" in buttons else "cruise_off")
            if "cancel" in buttons or cruise_enabled:
                self.clear_pending_cruise()
            self.reset()
        if "res" in buttons:
            self._last_res_rx_t = now
        return ActionCommand(
            button=None,
            reason=f"physical_rx_yield:{','.join(buttons)}",
            target_mph=cluster_mph,
            saved_mph=self.v_cruise_saved_mph or cluster_mph,
        )

    def tx_rollback_state(self) -> tuple[float, float, float | None, float]:
        """Snapshot TX timestamps before step() so a failed send_button() restores prior values."""
        return (self.last_tx_t, self._last_auto_dec_t, self.oldest_pending_t, self._last_resume_t)

    def rollback_tx(self, button: str, prev_state: tuple[float, float, float | None, float]) -> None:
        """Undo a single un-transmitted button mutation without erasing prior valid dwell timers."""
        prev_last_tx_t, prev_last_auto_dec_t, prev_oldest_pending_t, prev_last_resume_t = prev_state
        if button == "set_dec" and self.pending_dec > 0:
            self.pending_dec -= 1
            if self._dec_ts:
                self._dec_ts.pop()
            self.last_tx_t = prev_last_tx_t
            self._last_auto_dec_t = prev_last_auto_dec_t
            self.oldest_pending_t = prev_oldest_pending_t if (self.pending_dec > 0 or self.pending_inc > 0) else None
        elif button == "set_inc" and self.pending_inc > 0:
            self.pending_inc -= 1
            if self._inc_ts:
                self._inc_ts.pop()
            self.last_tx_t = prev_last_tx_t
            self.oldest_pending_t = prev_oldest_pending_t if (self.pending_dec > 0 or self.pending_inc > 0) else None
        elif button == "res":
            self._last_resume_t = prev_last_resume_t

    def step(self, snap: VehicleSnapshot) -> ActionCommand:
        self.last_decision = None
        self.events = []
        self.debug_events = []
        if self._mem_mph is not None and (snap.now - self._mem_t) > self.cfg.saved_restore_expiry_s:
            self._clear_memory("expired")
        if self._pending_cruise_mph is not None and (snap.now - self._pending_cruise_t) > PENDING_CRUISE_EXPIRY_S:
            self.clear_pending_cruise()

        # 0. Hardware-clean physical steering-wheel button override on /dev/ttyACM0 RX
        if snap.physical_rx_buttons:
            return self.on_physical_rx(snap.physical_rx_buttons, snap.now, snap.cruise_enabled, snap.cluster_mph)

        # 1. Disengaged or invalid cluster speed -> reset cleanly
        if not snap.cruise_enabled or snap.cluster_mph < self.cfg.floor_mph:
            if snap.cruise_enabled is False and self.v_cruise_saved_mph is not None:
                self._maybe_capture_memory(snap)
            elif self._mem_mph is not None and snap.cluster_mph >= self.cfg.floor_mph:
                self._mem_cluster_mph = snap.cluster_mph
            self.reset()
            return ActionCommand(
                button=None,
                reason="cruise_not_engaged",
                target_mph=snap.cluster_mph,
                saved_mph=self._pending_cruise_mph or 0,
            )

        # 2. Brake or gas pedal override -> immediate driver priority
        if snap.brake_pressed or snap.gas_pressed:
            self._maybe_capture_memory(snap)
            self._clear_credits()
            self.driver_yield_until = max(self.driver_yield_until, snap.now + self.cfg.driver_yield_s)
            if snap.gas_pressed and self._reduction_pending(snap.now):
                self.override_slowdown_event = True
                self.hold_target_mph = None
                self._lower_candidate_target = None
                self._lower_candidate_since = 0.0
            self.last_cluster_mph = snap.cluster_mph
            return ActionCommand(
                button=None,
                reason="pedal_override",
                target_mph=snap.cluster_mph,
                saved_mph=self.v_cruise_saved_mph or snap.cluster_mph,
            )

        # 3. Latch initial saved speed on fresh engage (pending stop-light preset wins over saved memory)
        if self.v_cruise_saved_mph is None and self._pending_cruise_mph is not None:
            self.v_cruise_saved_mph = self._pending_cruise_mph
            self._saved_src = "control"
            self.last_cluster_mph = snap.cluster_mph
            self.clear_pending_cruise()
            self._sync_saved_mode = None
            self._clear_memory("pending_cruise_preset")
        if self._mem_mph is not None:
            if self.v_cruise_saved_mph is None:
                self.v_cruise_saved_mph = snap.cluster_mph
                self._saved_src = "cluster"
                self.last_cluster_mph = snap.cluster_mph
            self._consume_memory_on_engage(snap)
        if self.v_cruise_saved_mph is None:
            self.v_cruise_saved_mph = snap.cluster_mph
            self._saved_src = "cluster"
            self.last_cluster_mph = snap.cluster_mph

        # 4. Reconcile cluster ACKs BEFORE computing new TX
        self._reconcile_cluster_ack(snap.cluster_mph, snap.now)

        if self._sync_saved_mode is not None:
            if self._sync_saved_mode == "inc":
                self.v_cruise_saved_mph = max(self.v_cruise_saved_mph, snap.cluster_mph)
                self._saved_src = "driver"
            elif self._sync_saved_mode == "dec":
                self.v_cruise_saved_mph = snap.cluster_mph
                self._saved_src = "driver"
            if snap.now >= self.driver_yield_until:
                self._sync_saved_mode = None

        # 5. Standstill Res+ auto-resume
        if self.cfg.enable_auto_resume:
            if snap.standstill:
                if self._standstill_since is None:
                    self._standstill_since = snap.now
                if snap.lead_status and snap.lead_d_rel_m < 30.0:
                    if self._standstill_lead_d_m is None:
                        self._standstill_lead_d_m = snap.lead_d_rel_m
                    else:
                        self._standstill_lead_d_m = min(self._standstill_lead_d_m, snap.lead_d_rel_m)

                hold_engaged = snap.cruise_standstill or (snap.now - self._standstill_since) >= self.cfg.auto_resume_standstill_s
                lead_d_opened = (
                    snap.lead_status
                    and self._standstill_lead_d_m is not None
                    and (snap.lead_d_rel_m - self._standstill_lead_d_m) >= self.cfg.auto_resume_lead_d_open_m
                    and snap.lead_v_ms >= 0.3
                )
                lead_moving = snap.lead_status and (snap.lead_v_ms >= self.cfg.auto_resume_lead_v_ms or lead_d_opened)
                trigger_resume = snap.cc_resume or (hold_engaged and lead_moving)
                if (
                    trigger_resume
                    and (snap.now - self._last_resume_t) >= self.cfg.auto_resume_cooldown_s
                    and snap.now >= self.driver_yield_until
                ):
                    self._last_resume_t = snap.now
                    src_rsn = "cc_resume" if snap.cc_resume else "lead_departed"
                    return ActionCommand(
                        button="res",
                        dual_hold=True,
                        reason=f"standstill_auto_resume:{src_rsn}",
                        target_mph=snap.cluster_mph,
                        saved_mph=self.v_cruise_saved_mph,
                        source="autoResume",
                    )
            else:
                self._standstill_since = None
                self._standstill_lead_d_m = None

        # 6. Respect driver yield cooldown
        if snap.now < self.driver_yield_until:
            return ActionCommand(
                button=None,
                reason="driver_yield_cooldown",
                target_mph=snap.cluster_mph,
                saved_mph=self.v_cruise_saved_mph,
            )

        # 6b. Option A Autospeed: track posted/map speed limit + driver offset as the road ceiling.
        # Only updates saved_mph on initial limit lock, actual road limit change (debounced), or
        # explicit offset change — so manual steering-wheel nudges on the same road are respected.
        if self.cfg.enable_autospeed and snap.speed_limit_valid and snap.speed_limit_mph > 0:
            sl_target = max(
                self.cfg.floor_mph,
                min(CRUISE_MPH_MAX, snap.speed_limit_mph + self.cfg.limit_offset_for(snap.speed_limit_mph)),
            )
            if self._as_applied_sl_target is None:
                self.v_cruise_saved_mph = sl_target
                self._saved_src = "autospeed"
                self._as_applied_sl_target = sl_target
                self._as_sl_candidate = None
                self.arbitrator._autospeed_override_floor_mph = None
                if self.hold_target_mph is not None and sl_target < self.hold_target_mph:
                    self.hold_target_mph = sl_target
            elif sl_target != self._as_applied_sl_target:
                if self._as_sl_candidate != sl_target:
                    self._as_sl_candidate = sl_target
                    self._as_sl_since = snap.now
                elif (snap.now - self._as_sl_since) >= self.cfg.autospeed_limit_persist_s:
                    self.v_cruise_saved_mph = sl_target
                    self._saved_src = "autospeed"
                    self._as_applied_sl_target = sl_target
                    self._as_sl_candidate = None
                    self.arbitrator._autospeed_override_floor_mph = None
                    if self.hold_target_mph is not None and sl_target < self.hold_target_mph:
                        self.hold_target_mph = sl_target
            else:
                self._as_sl_candidate = None
        else:
            self._as_sl_candidate = None

        # 7. Arbitrate target speed with debounced downward ratchet
        decision = self.arbitrator.compute(snap, self.v_cruise_saved_mph)
        self.last_decision = decision
        if 0.0 < decision.ttc_s <= self.cfg.recovery_hold_lead_ttc_s:
            self._last_hold_band_t = snap.now
        if decision.reduction_active and decision.source in ("antiSurge", "autospeed"):
            # Anti-surge and Autospeed already smooth/rate-limit their own targets; let them own
            # the hold directly so the transport's +6 mph downward ratchet never double-brakes recovery.
            self.last_reduction_t = snap.now
            self.hold_target_mph = decision.target_mph
            self.hold_source = decision.source
            self._lower_candidate_target = None
            self._lower_candidate_since = 0.0
        elif decision.reduction_active:
            self.last_reduction_t = snap.now
            below = self.hold_target_mph is None or decision.target_mph < self.hold_target_mph
            if below:
                if self._lower_candidate_target is None:
                    self._lower_candidate_target = decision.target_mph
                    self._lower_candidate_since = snap.now
                elif decision.target_mph < self._lower_candidate_target:
                    self._lower_candidate_target = decision.target_mph
                elif decision.target_mph > self._lower_candidate_target:
                    self._lower_candidate_target = decision.target_mph
                    self._lower_candidate_since = snap.now
                self._lower_candidate_last_t = snap.now
                if (snap.now - self._lower_candidate_since) >= self.cfg.hold_latch_persist_s:
                    self.hold_target_mph = self._lower_candidate_target
                    self.hold_source = decision.source
                    self._lower_candidate_target = self.hold_target_mph
                    self._lower_candidate_since = snap.now
            else:
                self._lower_candidate_target = None
                self._lower_candidate_since = 0.0
                if self.hold_target_mph is not None and decision.target_mph >= self.hold_target_mph + 6 and (snap.now - self.last_tx_t) >= 2.0:
                    self.hold_target_mph = decision.target_mph
        else:
            self.override_slowdown_event = False
            if (snap.now - self._lower_candidate_last_t) > self.cfg.hold_latch_gap_tol_s:
                self._lower_candidate_target = None
                self._lower_candidate_since = 0.0
            release_delay = (
                0.0
                if (
                    self.hold_source == "autospeed"
                    or (self.hold_source == "leadPrebrake" and decision.lead_pulling_away)
                )
                else (
                    self.cfg.curve_hold_release_delay_s
                    if self.hold_source in ("sccMap", "sccVision")
                    else self.cfg.hold_release_delay_s
                )
            )
            if self.hold_target_mph is not None and (snap.now - self.last_reduction_t) >= release_delay:
                self.hold_target_mph = None
                self.hold_source = ""

        if self.override_slowdown_event:
            effective_target = self.v_cruise_saved_mph
            if snap.cluster_mph >= self.v_cruise_saved_mph and self.pending_inc == 0:
                return ActionCommand(
                    button=None,
                    reason="driver_overrode_slowdown",
                    target_mph=self.v_cruise_saved_mph,
                    saved_mph=self.v_cruise_saved_mph,
                    source=decision.source,
                    pending_dec=self.pending_dec,
                    pending_inc=self.pending_inc,
                )
        else:
            effective_target = decision.target_mph
            if self.hold_target_mph is not None:
                effective_target = min(effective_target, self.hold_target_mph)

        # 8. Conserved credit safety check with bounded self-healing on transient drop
        if self.ack_stalled:
            return ActionCommand(
                button=None,
                reason="ack_timeout_stalled",
                target_mph=effective_target,
                saved_mph=self.v_cruise_saved_mph,
                source=decision.source,
                pending_dec=self.pending_dec,
                pending_inc=self.pending_inc,
            )
        if self.oldest_pending_t is not None and (snap.now - self.oldest_pending_t) > self.cfg.ack_timeout_s:
            self.consecutive_ack_timeouts += 1
            if self.consecutive_ack_timeouts >= self.cfg.max_ack_timeout_retries:
                self.ack_stalled = True
                return ActionCommand(
                    button=None,
                    reason="ack_timeout_stalled",
                    target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph,
                    source=decision.source,
                    pending_dec=self.pending_dec,
                    pending_inc=self.pending_inc,
                )
            # Remember the credits we drop: a late ACK for a slow press may still land and must not
            # be mistaken for a driver set-speed change (saved-speed clobber, watchlist #1).
            self._late_dec += self.pending_dec
            self._late_inc += self.pending_inc
            if self.pending_dec or self.pending_inc:
                self._late_t = snap.now
            self.pending_dec = 0
            self.pending_inc = 0
            self._dec_ts.clear()
            self._inc_ts.clear()
            self.oldest_pending_t = None
            self.last_tx_t = snap.now
            return ActionCommand(
                button=None,
                reason=f"ack_timeout_retry_{self.consecutive_ack_timeouts}",
                target_mph=effective_target,
                saved_mph=self.v_cruise_saved_mph,
                source=decision.source,
            )

        # Never step cluster speed up while stopped at standstill
        if snap.standstill and effective_target > snap.cluster_mph:
            return ActionCommand(
                button=None,
                reason="hold_at_standstill",
                target_mph=snap.cluster_mph,
                saved_mph=self.v_cruise_saved_mph,
                source=decision.source,
                pending_dec=self.pending_dec,
                pending_inc=self.pending_inc,
            )

        # Cap Set+ recovery while lead-limited or crawling below floor_mph
        v_ego_mph = snap.v_ego_ms * MS_TO_MPH
        lead_limiting = (
            self.cfg.enable_lead_prebrake
            and snap.lead_status
            and snap.lead_d_rel_m < self.cfg.lead_follow_cap_max_d_m
            and (v_ego_mph < self.v_cruise_saved_mph - 3.0 or snap.lead_v_ms * MS_TO_MPH < self.v_cruise_saved_mph - 3.0)
        )
        if effective_target > snap.cluster_mph and (lead_limiting or v_ego_mph < self.cfg.floor_mph):
            traffic_cap_mph = max(self.cfg.floor_mph, int(math.floor(v_ego_mph)) + self.cfg.lead_follow_cap_margin_mph)
            if snap.lead_status and snap.lead_d_rel_m < self.cfg.lead_follow_cap_max_d_m:
                lead_v_for_cap_ms = (
                    max(0.0, snap.lead_v_ms, decision.lead_v_proj_ms)
                    if decision.lead_pulling_away
                    else max(0.0, snap.lead_v_ms)
                )
                lead_cap_mph = max(self.cfg.floor_mph, int(math.ceil(lead_v_for_cap_ms * MS_TO_MPH)) + self.cfg.lead_follow_cap_margin_mph)
                closing = (snap.v_ego_ms - lead_v_for_cap_ms) > 0.5
                if self.cfg.recovery_cap_to_closing_lead and closing and not decision.lead_pulling_away:
                    traffic_cap_mph = lead_cap_mph
                else:
                    traffic_cap_mph = max(traffic_cap_mph, lead_cap_mph)
            if v_ego_mph < self.cfg.floor_mph and snap.lead_status and snap.lead_v_ms < 2.0:
                traffic_cap_mph = self.cfg.floor_mph
            capped = min(effective_target, max(snap.cluster_mph, traffic_cap_mph))
            if capped <= snap.cluster_mph:
                return ActionCommand(
                    button=None,
                    reason="recovery_capped_to_traffic",
                    target_mph=capped,
                    saved_mph=self.v_cruise_saved_mph,
                    source=decision.source,
                    pending_dec=self.pending_dec,
                    pending_inc=self.pending_inc,
                )
            effective_target = capped

        # Effective cluster speed including already-in-flight conserved credits
        projected_mph = snap.cluster_mph - self.pending_dec + self.pending_inc
        err = effective_target - projected_mph

        if err < 0:
            if self.pending_inc > 0:
                return ActionCommand(
                    button=None, reason="wait_inc_ack_before_dec", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if self.pending_dec >= self.cfg.max_burst:
                return ActionCommand(
                    button=None, reason="dec_burst_full", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if (snap.now - self.last_tx_t) < (
                self.cfg.curve_set_minus_interval_s
                if decision.source in ("sccVision", "sccMap")
                else self.cfg.set_minus_interval_s
            ):
                return ActionCommand(
                    button=None, reason="dec_pacing", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            self.pending_dec += 1
            self._dec_ts.append(snap.now)
            self.last_tx_t = snap.now
            if decision.source != "autospeed":
                self._last_auto_dec_t = snap.now
            self._refresh_oldest()
            return ActionCommand(
                button="set_dec",
                reason=decision.reason or "step_down",
                target_mph=effective_target,
                saved_mph=self.v_cruise_saved_mph,
                source=decision.source,
                pending_dec=self.pending_dec,
                pending_inc=self.pending_inc,
            )

        if err > 0:
            if abs(snap.lat_accel_ms2) > self.cfg.recovery_max_lat_accel_ms2:
                return ActionCommand(
                    button=None, reason="recovery_gated_lat_accel", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            fast_lead_recover = (
                decision.lead_pulling_away
                and not decision.reduction_active
                and (snap.now - self._last_auto_dec_t) >= self.cfg.lead_accel_min_dec_gap_s
            )
            closing_blocked = 0.0 < decision.ttc_s <= self.cfg.recovery_hold_lead_ttc_s
            dwell_blocked = self.cfg.recovery_dwell_s > 0.0 and decision.source != "antiSurge" and (
                snap.now - max(self._last_auto_dec_t, self._last_hold_band_t)
            ) < self.cfg.recovery_dwell_s
            if closing_blocked and not fast_lead_recover:
                return ActionCommand(
                    button=None, reason="recovery_held_closing_lead", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if dwell_blocked and not fast_lead_recover:
                return ActionCommand(
                    button=None, reason="recovery_dwell", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if self.pending_dec > 0:
                return ActionCommand(
                    button=None, reason="wait_dec_ack_before_inc", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if self.pending_inc >= self.cfg.max_burst:
                return ActionCommand(
                    button=None, reason="inc_burst_full", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            if (snap.now - self.last_tx_t) < self.cfg.set_plus_interval_s:
                return ActionCommand(
                    button=None, reason="inc_pacing", target_mph=effective_target,
                    saved_mph=self.v_cruise_saved_mph, source=decision.source,
                    pending_dec=self.pending_dec, pending_inc=self.pending_inc,
                )
            self.pending_inc += 1
            self._inc_ts.append(snap.now)
            self.last_tx_t = snap.now
            self._refresh_oldest()
            return ActionCommand(
                button="set_inc",
                reason="recover_lead_accel" if (fast_lead_recover and (closing_blocked or dwell_blocked)) else "recover_to_saved",
                target_mph=effective_target,
                saved_mph=self.v_cruise_saved_mph,
                source=decision.source,
                pending_dec=self.pending_dec,
                pending_inc=self.pending_inc,
            )

        return ActionCommand(
            button=None,
            reason="on_target",
            target_mph=effective_target,
            saved_mph=self.v_cruise_saved_mph,
            source=decision.source,
            pending_dec=self.pending_dec,
            pending_inc=self.pending_inc,
        )


def decode_18a_gap(data: bytes) -> tuple[bool, int]:
    """Decode (AccTGap_B_Dsply popup_open, AccTGap_D_Dsply bars 1..4) from 0x18A ACCDATA_3."""
    if len(data) < 5:
        return False, 0
    b4 = data[4]
    popup_open = bool((b4 >> 3) & 0x01)
    bars = b4 & 0x07
    return popup_open, (bars if 1 <= bars <= 4 else 0)


def decode_3b3_light(data: bytes) -> int | None:
    """Decode the truck's ambient light sensor (Litval) from 0x3B3 BodyInfo_3_FD1: 5 day, 4..1 twilight, 0 night.

    Display data for --live-state only. 254 (unknown), 255 (invalid) and unassigned values read as None.
    """
    if len(data) < 6:
        return None
    return data[5] if data[5] <= 5 else None


def validate_gap_bands(edges: tuple[float, ...], bars: tuple[int, ...], hysteresis_mph: float) -> None:
    """Raise ValueError unless (edges, bars) is a table the two-edge band machine can run."""
    if len(edges) != 2:
        raise ValueError(f"gap band edges: need exactly 2, got {len(edges)}")
    if len(bars) != 3:
        raise ValueError(f"gap band bars: need exactly 3, got {len(bars)}")
    if not all(1 <= int(b) <= 4 and int(b) == b for b in bars):
        raise ValueError(f"gap band bars must be integers 1..4, got {bars}")
    lo, hi = edges
    if not 0.0 < lo < hi:
        raise ValueError(f"gap band edges must be positive and ascending, got {edges}")
    if hi - lo < 2.0 * hysteresis_mph:
        raise ValueError(f"gap band edges {edges} must be >= 2 x hysteresis ({hysteresis_mph:g} mph) apart")


def parse_gap_band_arg(text: str, kind: type) -> tuple:
    try:
        return tuple(kind(x) for x in text.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"expected comma-separated {kind.__name__}s, got {text!r}") from exc


class DynamicGapController:
    """Closed-loop dynamic ACC follow-gap controller via 0x083 gap_toggle + 0x18A readout.

    - Three speed bands split at `gap_band_edges_mph` (default 35 / 55 mph), each mapped to a bar by
      `gap_band_bars` (default city 1, suburban 2, highway 2) with +-5 mph hysteresis and 8 s persistence.
    - Rain (active front wipers): +`gap_rain_extra_bars` (default 1, capped at Bar 4), held for 45 s between wipes.
    - Highway same-speed cut-in (>=50 mph, |vEgo-vLead|<=3.5 mph, dry only, 0.20 s persist):
      triggers on tight headway (<1.00 s) or sudden cut-in (<1.25 s after >=8 m drop in 2 s),
      temporarily dropping to Bar 1 for 8 s to avoid gap-rebuilding brake checks.
    - Any physical steering-wheel gap_toggle press pauses automatic changes for 60 s.
    """

    def __init__(self, cfg: DaemonConfig):
        validate_gap_bands(cfg.gap_band_edges_mph, cfg.gap_band_bars, cfg.gap_hysteresis_mph)
        self.cfg = cfg
        self.speed_band: int | None = None
        self.desired_bar: int | None = None
        self._pending_band: int | None = None
        self._pending_band_since: float | None = None
        self._rain_until: float = -1e9
        self._cutin_until: float = -1e9
        self._cutin_since: float | None = None
        self._lead_d_hist: collections.deque[tuple[float, float]] = collections.deque()
        self._driver_pause_until: float = -1e9
        self._next_change_allowed_t: float = -1e9
        self._fail_cooldown_until: float = -1e9
        self._active_target_bar: int | None = None
        self._presses_in_transition: int = 0
        self._last_press_t: float = -1e9
        self._below_gap_floor: bool = False

    def reset(self) -> None:
        self.speed_band = None
        self.desired_bar = None
        self._pending_band = None
        self._pending_band_since = None
        self._cutin_until = -1e9
        self._cutin_since = None
        self._lead_d_hist.clear()
        self._driver_pause_until = -1e9
        self._active_target_bar = None
        self._presses_in_transition = 0
        self._below_gap_floor = False

    def on_physical_gap(self, now: float) -> None:
        """Pause automatic gap changes after a physical steering-wheel gap press."""
        self._driver_pause_until = max(self._driver_pause_until, now + self.cfg.gap_driver_yield_s)
        self._active_target_bar = None
        self._presses_in_transition = 0

    def tx_rollback_state(self) -> tuple[float, int, int | None]:
        return (self._last_press_t, self._presses_in_transition, self._active_target_bar)

    def rollback_tx(self, prev_state: tuple[float, int, int | None]) -> None:
        self._last_press_t, self._presses_in_transition, self._active_target_bar = prev_state

    def debug_snapshot(self, now: float, bars: int) -> tuple[Any, ...]:
        return (
            bars, self.desired_bar, self.speed_band,
            now < self._rain_until, now < self._cutin_until, self._below_gap_floor,
        )

    def _update_speed_band(self, v_mph: float, now: float) -> int:
        c_max, h_min = self.cfg.gap_band_edges_mph
        hyst = self.cfg.gap_hysteresis_mph

        if self.speed_band is None:
            if v_mph <= c_max:
                self.speed_band = 1
            elif v_mph >= h_min:
                self.speed_band = 3
            else:
                self.speed_band = 2
            return self.speed_band

        cand = self.speed_band
        if self.speed_band == 1:
            if v_mph >= h_min + hyst:
                cand = 3
            elif v_mph >= c_max + hyst:
                cand = 2
        elif self.speed_band == 2:
            if v_mph <= c_max - hyst:
                cand = 1
            elif v_mph >= h_min + hyst:
                cand = 3
        elif self.speed_band == 3:
            if v_mph <= c_max - hyst:
                cand = 1
            elif v_mph <= h_min - hyst:
                cand = 2

        if cand != self.speed_band:
            if self._pending_band != cand:
                self._pending_band = cand
                self._pending_band_since = now
            elif self._pending_band_since is not None and (now - self._pending_band_since) >= self.cfg.gap_band_persist_s:
                self.speed_band = cand
                self._pending_band = None
                self._pending_band_since = None
        else:
            self._pending_band = None
            self._pending_band_since = None
        return self.speed_band

    def step(self, snap: VehicleSnapshot, busy_with_speed: bool = False) -> ActionCommand | None:
        if not self.cfg.enable_dynamic_gap:
            return None

        if snap.wiper_stat in ACTIVE_RAIN_WIPER_STATES:
            self._rain_until = max(self._rain_until, snap.now + self.cfg.gap_rain_hold_s)

        if "gap_toggle" in snap.physical_rx_buttons:
            self.on_physical_gap(snap.now)
            return None

        if not snap.cruise_enabled:
            self.reset()
            return None

        if snap.brake_pressed or snap.gas_pressed or snap.standstill:
            self._active_target_bar = None
            self._presses_in_transition = 0
            return None

        if snap.gap_bars not in (1, 2, 3, 4):
            return None

        v_mph = snap.v_ego_ms * MS_TO_MPH
        band = self._update_speed_band(v_mph, snap.now)
        rain_active = snap.now < self._rain_until

        if v_mph < self.cfg.gap_min_change_mph:
            self._below_gap_floor = True
        elif v_mph >= self.cfg.gap_min_change_mph + self.cfg.gap_min_change_hyst_mph:
            self._below_gap_floor = False
        if self._below_gap_floor:
            if self._presses_in_transition > 0:
                self._next_change_allowed_t = max(
                    self._next_change_allowed_t, snap.now + self.cfg.gap_change_cooldown_s
                )
            self._active_target_bar = None
            self._presses_in_transition = 0
            self.desired_bar = None
            return None

        band_bar = self.cfg.gap_band_bars[band - 1]
        base_target = min(4, band_bar + (self.cfg.gap_rain_extra_bars if rain_active else 0))

        while self._lead_d_hist and (snap.now - self._lead_d_hist[0][0]) > self.cfg.gap_cutin_jump_window_s:
            self._lead_d_hist.popleft()
        cur_d_m = snap.lead_d_rel_m if (snap.lead_status and snap.lead_d_rel_m > 1.0) else 255.0
        d_prev_max = max((h[1] for h in self._lead_d_hist), default=cur_d_m)
        d_drop_m = (d_prev_max - cur_d_m) if cur_d_m < 250.0 else 0.0
        self._lead_d_hist.append((snap.now, cur_d_m))

        lead_mph = snap.lead_v_ms * MS_TO_MPH
        thw_s = (cur_d_m / max(snap.v_ego_ms, 0.1)) if cur_d_m < 250.0 else 99.0
        if rain_active and self.cfg.gap_cutin_inhibit_in_rain:
            self._cutin_since = None
            self._cutin_until = -1e9
        else:
            cutin_cond = (
                v_mph >= self.cfg.gap_cutin_min_v_mph
                and snap.lead_status
                and cur_d_m < 250.0
                and abs(v_mph - lead_mph) <= self.cfg.gap_cutin_max_dv_mph
                and (
                    thw_s < self.cfg.gap_cutin_max_thw_s
                    or (thw_s < self.cfg.gap_cutin_jump_thw_s and d_drop_m >= self.cfg.gap_cutin_jump_drop_m)
                )
            )
            if cutin_cond:
                if self._cutin_since is None:
                    self._cutin_since = snap.now
                if (snap.now - self._cutin_since) >= self.cfg.gap_cutin_persist_s and snap.gap_bars > 1:
                    self._cutin_until = max(self._cutin_until, snap.now + self.cfg.gap_cutin_hold_s)
            else:
                self._cutin_since = None

        cutin_active = snap.now < self._cutin_until
        desired = 1 if cutin_active else base_target
        self.desired_bar = desired

        if snap.now < self._driver_pause_until:
            self._active_target_bar = None
            self._presses_in_transition = 0
            return None

        if snap.gap_bars == desired:
            if self._active_target_bar is not None:
                self._active_target_bar = None
                self._presses_in_transition = 0
                self._next_change_allowed_t = snap.now + self.cfg.gap_change_cooldown_s
            return None

        if busy_with_speed:
            return None

        # Hard failure backoff: cut-in mode must NEVER bypass gap_max_presses_per_change cooldown.
        if snap.now < self._fail_cooldown_until:
            return None

        if self._active_target_bar != desired:
            if not cutin_active and snap.now < self._next_change_allowed_t:
                return None
            if self._active_target_bar is None:
                self._presses_in_transition = 0
            self._active_target_bar = desired

        if self._presses_in_transition >= self.cfg.gap_max_presses_per_change:
            self._active_target_bar = None
            self._presses_in_transition = 0
            self._fail_cooldown_until = snap.now + self.cfg.gap_fail_cooldown_s
            return None

        if (snap.now - self._last_press_t) < self.cfg.gap_press_interval_s:
            return None

        self._last_press_t = snap.now
        self._presses_in_transition += 1
        rain_boost = rain_active and self.cfg.gap_rain_extra_bars > 0
        why = "cutin_drop" if cutin_active else ("rain_boost" if rain_boost else f"band_{band}_bar_{band_bar}")
        return ActionCommand(
            button="gap_toggle",
            reason=f"gap_{snap.gap_bars}_to_{desired}:{why}",
            target_mph=snap.cluster_mph,
            saved_mph=snap.cluster_mph,
            source="dynamicGap",
        )


def resolve_param_path(name_or_path: str) -> str | None:
    """A param name -> its file, as openpilot's Params reports it; a value with '/' is a path."""
    if not name_or_path:
        return None
    if "/" in name_or_path:
        return name_or_path
    from openpilot.common.params import Params  # device only; sys.path is set up by run_daemon
    return str(Params().get_param_path(name_or_path))


class DashcamLock:
    """Obeys BluePilot's 'enable sunnypilot' switch (OpenpilotEnabledToggle).

    While the param reads '0', the daemon sends nothing at all. Changes take effect only with
    cruise off or at a standstill so toggling mid-drive never drops state abruptly. A missing param
    counts as ON (openpilot's default); transient I/O errors keep the last value.
    """

    def __init__(
        self,
        transport: BoundedButtonTransport,
        gap_ctrl: DynamicGapController | None = None,
        op_param_path: str | None = None,
    ):
        self.transport = transport
        self.gap_ctrl = gap_ctrl
        self.op_param_path = op_param_path
        self.op_switch_on = self._read_op_switch(True)
        self.dashcam = not self.op_switch_on
        self._next_poll_t = -1e9
        self.errors = 0

    @staticmethod
    def can_apply(snap: VehicleSnapshot) -> bool:
        return (not snap.cruise_enabled) or snap.standstill

    @property
    def waiting(self) -> bool:
        return self.dashcam == self.op_switch_on

    def _read_op_switch(self, default: bool) -> bool:
        if not self.op_param_path:
            return True
        try:
            with open(self.op_param_path, "rb") as fp:
                raw = fp.read().strip()
        except FileNotFoundError:
            return True
        except OSError:
            return default
        return raw != b"0"

    def poll(self, snap: VehicleSnapshot) -> list[dict[str, Any]]:
        if snap.now < self._next_poll_t or not self.op_param_path:
            return []
        self._next_poll_t = snap.now + DASHCAM_POLL_S
        try:
            self.op_switch_on = self._read_op_switch(self.op_switch_on)
            want_dashcam = not self.op_switch_on
            if want_dashcam == self.dashcam or not self.can_apply(snap):
                return []
            self.dashcam = want_dashcam
            self.transport.reset()
            self.transport._clear_memory("dashcam")
            if self.gap_ctrl is not None:
                self.gap_ctrl.reset()
            return [{
                "event": "dashcam", "on": self.dashcam, "cruise": snap.cruise_enabled,
                "standstill": snap.standstill, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
            }]
        except Exception:
            self.errors += 1
            return []

    def step(self, snap: VehicleSnapshot) -> ActionCommand:
        if self.dashcam:
            self.transport.events = []
            self.transport.debug_events = []
            self.transport.last_decision = None
            return ActionCommand(
                button=None,
                reason="dashcam",
                target_mph=snap.cluster_mph,
                saved_mph=self.transport.v_cruise_saved_mph or snap.cluster_mph,
            )
        return self.transport.step(snap)


# Optional local file IPC (--live-state / --control). Inert unless explicitly enabled by CLI flags.
# Feature keys match the external companion/dash protocol; unimplemented entries report available=False.
RUNTIME_FEATURES: dict[str, tuple[str | None, str | None]] = {
    "leadPrebrake": ("enable_lead_prebrake", "leadPrebrake"),
    "antiSurge": ("enable_antisurge", "antiSurge"),
    "vtsc": ("enable_vtsc", "sccVision"),
    "mtsc": ("enable_mtsc", "sccMap"),
    "autospeed": ("enable_autospeed", "autospeed"),
    "autospeedModel": ("enable_autospeed_model", None),
    "sla": (None, None),
    "alphaHint": (None, None),
    "autoResume": ("enable_auto_resume", None),
    "savedRestore": ("enable_saved_restore", None),
    "dynamicGap": ("enable_dynamic_gap", None),
}

# Mapping from runtime feature name -> openpilot Params key (params_keys.h / sunnylink cruise.yaml).
# Vision/Map curve slow-downs follow sunnypilot's SmartCruiseControlVision / SmartCruiseControlMap directly.
AICBM_FEATURE_PARAMS: dict[str, str] = {
    "leadPrebrake": "AicbmLeadPrebrake",
    "antiSurge": "AicbmAntiSurge",
    "dynamicGap": "AicbmDynamicGap",
    "autoResume": "AicbmAutoResume",
    "savedRestore": "AicbmSavedRestore",
    "autospeed": "AicbmAutospeed",
    "autospeedModel": "AicbmAutospeedModel",
}

AICBM_TRANSPORTS: dict[int, str] = {
    0: "slcan",  # Hardware (USB CAN) — default, road-tested on 2025 Maverick
    1: "panda",  # Software (Panda) — untested on-road, requires ShowAdvancedControls=1
}

# Tier-1 sunnylink presets (int enum -> dict of DaemonConfig overrides). Every preset preserves safety invariants.
AICBM_GAP_PROFILES: dict[int, tuple[int, int, int]] = {
    0: (1, 2, 2),  # Close (default)
    1: (1, 2, 3),  # Balanced
    2: (2, 3, 4),  # Relaxed
}
AICBM_GAP_CUSTOM = 3  # AicbmGapProfile value that takes its bars from AICBM_GAP_BAND_PARAMS
AICBM_GAP_RAIN_MAX = 3
AICBM_PREBRAKE_FEELS: dict[int, dict[str, float]] = {
    0: {  # Gentle
        "lead_prebrake_max_ttc_s": 18.0,
        "recovery_hold_lead_ttc_s": 26.0,
        "lead_prebrake_comfort_decel": 1.15,
        "lead_prebrake_a_req_thresh": 1.15,
        "lead_prebrake_max_drop_mph_s": 2.0,
    },
    1: {  # Balanced (default)
        "lead_prebrake_max_ttc_s": 22.0,
        "recovery_hold_lead_ttc_s": 30.0,
        "lead_prebrake_comfort_decel": 0.95,
        "lead_prebrake_a_req_thresh": 0.95,
        "lead_prebrake_max_drop_mph_s": 2.5,
    },
    2: {  # Early
        "lead_prebrake_max_ttc_s": 26.0,
        "recovery_hold_lead_ttc_s": 34.0,
        "lead_prebrake_comfort_decel": 0.80,
        "lead_prebrake_a_req_thresh": 0.80,
        "lead_prebrake_max_drop_mph_s": 3.0,
    },
}
AICBM_CURVE_AMOUNTS = (CURVE_A_LITTLE, CURVE_MEDIUM, CURVE_A_LOT)  # AicbmCurveFeel values


def _parse_param_int(raw: bytes | object, lo: int, hi: int) -> int | None:
    """Openpilot INT param within [lo, hi]; anything else (missing, empty, corrupt, out of range) -> None."""
    if not isinstance(raw, bytes):
        return None
    try:
        val = int(raw.decode("ascii"))
    except (ValueError, UnicodeDecodeError):
        return None
    return val if lo <= val <= hi else None


def resolve_gap_bars(profile_raw: bytes | object, band_raws: tuple[bytes | object, ...]) -> tuple[int, tuple[int, int, int]] | None:
    """(profile index, bars) for a valid AicbmGapProfile, else None. A bad Custom row falls back to its default bar."""
    idx = _parse_param_int(profile_raw, 0, AICBM_GAP_CUSTOM)
    if idx is None:
        return None
    if idx != AICBM_GAP_CUSTOM:
        return idx, AICBM_GAP_PROFILES[idx]
    city, suburban, highway = (
        _parse_param_int(raw, 1, 4) or dflt for raw, dflt in zip(band_raws, DaemonConfig.gap_band_bars, strict=False)
    )
    return idx, (city, suburban, highway)


def apply_aicbm_preset(cfg: DaemonConfig, param_key: str, raw: bytes) -> str | None:
    """Apply a Tier-1 A-ICBM preset param to `cfg`. Returns a log label if valid, else None."""
    try:
        idx = int(raw.decode("ascii"))
    except (ValueError, UnicodeDecodeError):
        return None
    if param_key == AICBM_PREBRAKE_FEEL_PARAM:
        vals = AICBM_PREBRAKE_FEELS.get(idx)
        if vals is None:
            return None
        for k, v in vals.items():
            setattr(cfg, k, v)
        return f"prebrakeFeel={idx}"
    if param_key == AICBM_CURVE_FEEL_PARAM:
        if idx not in AICBM_CURVE_AMOUNTS:
            return None
        cfg.curve_amount = idx
        return f"curveFeel={idx}"
    return None


# Validated numeric bounds for optional /data/aicbm_tuning.json overrides: key -> (type, min, max).
AICBM_TUNING_SCALARS: dict[str, tuple[type, float, float]] = {
    "floor_mph": (int, 15, 35),
    "curve_max_drop_frac": (float, 0.10, 0.50),
    "curve_min_drop_mph": (int, 1, 10),
    "curve_entry_persist_s": (float, 0.05, 2.0),
    "curve_below_limit_mph": (int, 0, 99),
    "curve_below_current_mph": (int, 0, 99),
    "curve_set_minus_interval_s": (float, 0.10, 1.00),
    "recovery_max_lat_accel_ms2": (float, 0.25, 2.0),
    "recovery_hold_lead_ttc_s": (float, 10.0, 60.0),
    "recovery_dwell_s": (float, 0.5, 10.0),
    "lead_prebrake_max_d_m": (float, 50.0, 200.0),
    "lead_prebrake_max_ttc_s": (float, 8.0, 35.0),
    "lead_prebrake_min_v_rel_ms": (float, 1.0, 10.0),
    "lead_prebrake_a_req_thresh": (float, 0.30, 2.50),
    "lead_prebrake_comfort_decel": (float, 0.30, 2.50),
    "lead_prebrake_max_drop_mph_s": (float, 0.5, 6.0),
    "lead_follow_cap_margin_mph": (int, 0, 10),
    "antisurge_min_gap_mph": (float, 1.0, 10.0),
    "antisurge_signal_min_v_mph": (float, 15.0, 60.0),
    "antisurge_ramp_base_mph_s": (float, 0.5, 5.0),
    "antisurge_ramp_max_mph_s": (float, 1.0, 5.0),
    "auto_resume_standstill_s": (float, 0.5, 10.0),
    "saved_restore_expiry_s": (float, 30.0, 600.0),
    "autospeed_lead_inhibit_d_m": (float, 40.0, 200.0),
    "autospeed_tau_down_s": (float, 0.2, 5.0),
    "autospeed_tau_up_s": (float, 0.2, 5.0),
    "gap_rain_hold_s": (float, 10.0, 180.0),
    "gap_cutin_min_v_mph": (float, 35.0, 75.0),
    "gap_cutin_hold_s": (float, 2.0, 20.0),
}

AICBM_TUNING_BOOLS: tuple[str, ...] = (
    "gap_cutin_inhibit_in_rain",
)


def load_aicbm_tuning(cfg: DaemonConfig, path: str | None) -> tuple[list[str], list[str]]:
    """Load optional deep-tuning JSON overrides into `cfg` with strict type/range & cross-field checks. Never raises."""
    if not path:
        return [], []
    try:
        with open(path, encoding="utf-8") as fp:
            raw = json.load(fp)
    except FileNotFoundError:
        return [], []
    except (OSError, ValueError) as exc:
        return [], [f"unreadable tuning file ({exc})"]
    if not isinstance(raw, dict):
        return [], ["tuning file root must be a JSON object"]

    applied: list[str] = []
    warnings: list[str] = []
    for k, v in raw.items():
        if k in AICBM_TUNING_SCALARS:
            typ, lo, hi = AICBM_TUNING_SCALARS[k]
            if isinstance(v, bool):
                warnings.append(f"{k}: bool not allowed")
                continue
            if typ is int:
                if not isinstance(v, int):
                    warnings.append(f"{k}: expected int")
                    continue
                val: Any = int(v)
            else:
                if not isinstance(v, (int, float)) or not math.isfinite(float(v)):
                    warnings.append(f"{k}: expected finite number")
                    continue
                val = float(v)
            if val < lo or val > hi:
                warnings.append(f"{k}: {val} outside [{lo}, {hi}]")
                continue
            setattr(cfg, k, val)
            applied.append(f"{k}={val}")
        elif k in AICBM_TUNING_BOOLS:
            if not isinstance(v, bool):
                warnings.append(f"{k}: expected bool")
                continue
            setattr(cfg, k, v)
            applied.append(f"{k}={v}")
        elif k == "gap_band_edges_mph":
            min_edge = cfg.gap_hysteresis_mph
            min_span = 2.0 * cfg.gap_hysteresis_mph
            if (
                isinstance(v, list)
                and len(v) == 2
                and all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(float(x)) for x in v)
                and float(v[0]) >= min_edge
                and (float(v[1]) - float(v[0])) >= min_span
                and float(v[1]) <= 100.0
            ):
                cfg.gap_band_edges_mph = (float(v[0]), float(v[1]))
                applied.append(f"{k}={cfg.gap_band_edges_mph}")
            else:
                warnings.append(
                    f"{k}: expected [lo, hi] with lo >= {min_edge:.0f}, hi - lo >= {min_span:.0f}, hi <= 100"
                )
        elif k == "gap_band_bars":
            if (
                isinstance(v, list)
                and len(v) == 3
                and all(isinstance(x, int) and not isinstance(x, bool) and 1 <= x <= 4 for x in v)
            ):
                cfg.gap_band_bars = (int(v[0]), int(v[1]), int(v[2]))
                applied.append(f"{k}={cfg.gap_band_bars}")
            else:
                warnings.append(f"{k}: expected 3 ints each in 1..4")
        else:
            warnings.append(f"{k}: unknown tuning key")

    # Cross-field safety/anti-chatter invariants
    min_hold_ttc = cfg.lead_prebrake_max_ttc_s + AICBM_HYSTERESIS_MIN_GAP_S
    if cfg.recovery_hold_lead_ttc_s < min_hold_ttc:
        cfg.recovery_hold_lead_ttc_s = min_hold_ttc
        warnings.append(
            f"recovery_hold_lead_ttc_s raised to {min_hold_ttc:.1f}s " +
            f"(must exceed lead_prebrake_max_ttc_s by >= {AICBM_HYSTERESIS_MIN_GAP_S:.0f}s)"
        )
    if cfg.antisurge_ramp_max_mph_s < cfg.antisurge_ramp_base_mph_s:
        cfg.antisurge_ramp_max_mph_s = cfg.antisurge_ramp_base_mph_s
        warnings.append(
            f"antisurge_ramp_max_mph_s raised to {cfg.antisurge_ramp_max_mph_s:.2f} " +
            "(must be >= antisurge_ramp_base_mph_s)"
        )
    return applied, warnings


_PARAM_MISSING = object()
_PARAM_ERROR = object()


def _read_param_raw(params_dir: str, key: str) -> bytes | object:
    """Read a param file from `params_dir`, distinguishing missing vs transient I/O errors."""
    try:
        with open(os.path.join(params_dir, key), "rb") as fp:
            return fp.read().strip()
    except FileNotFoundError:
        return _PARAM_MISSING
    except OSError:
        return _PARAM_ERROR


def _parse_param_bool(raw: bytes | object) -> bool | None:
    """Strict openpilot BOOL parser: b'1' -> True, b'0' -> False, anything else (empty/corrupt) -> None."""
    if raw == b"1":
        return True
    if raw == b"0":
        return False
    return None


def _fsync_dir(path: str) -> None:
    try:
        dir_fd = os.open(path, os.O_RDONLY)
        try:
            os.fsync(dir_fd)
        finally:
            os.close(dir_fd)
    except OSError:
        pass


def _write_param_atomic(params_dir: str, key: str, value: bytes) -> bool:
    """Atomically write a param value matching openpilot Params::put (realpath, .lock, fsync_dir). Never raises."""
    if not params_dir or not os.path.isdir(params_dir):
        return False
    real_dir = os.path.realpath(params_dir)
    target = os.path.join(real_dir, key)
    parent = os.path.dirname(real_dir)
    # Match params.cc: temp file & .lock live in params_path (/data/params), one level above d/.
    use_parent = bool(parent and os.path.isdir(parent) and os.access(parent, os.W_OK))
    tmp_dir = parent if use_parent else real_dir
    tmp_path = os.path.join(tmp_dir, f".aicbm_tmp_{key}_{os.getpid()}")
    lock_fd: int | None = None
    try:
        fd = os.open(tmp_path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
        try:
            os.write(fd, value)
            os.fsync(fd)
        finally:
            os.close(fd)
        if use_parent:
            try:
                lock_fd = os.open(os.path.join(parent, ".lock"), os.O_CREAT | os.O_RDWR, 0o644)
                fcntl.flock(lock_fd, fcntl.LOCK_EX)
            except OSError:
                if lock_fd is not None:
                    os.close(lock_fd)
                    lock_fd = None
        os.replace(tmp_path, target)
        _fsync_dir(real_dir)
        return True
    except OSError:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        return False
    finally:
        if lock_fd is not None:
            try:
                fcntl.flock(lock_fd, fcntl.LOCK_UN)
            except OSError:
                pass
            try:
                os.close(lock_fd)
            except OSError:
                pass


class AicbmParamsSync:
    """Two-way sync between A-ICBM runtime config and openpilot Params (/data/params/d/Aicbm*).

    - Reads Aicbm* params at boot (when present on disk; missing files preserve CLI defaults) and polls at 1 Hz.
    - Enforces the same safety gates as RuntimeControl / DashcamLock: turning OFF applies immediately;
      turning ON applies only with cruise off or at standstill (except autospeed ON, which is allowed moving).
    - Strict BOOL parsing (b'1'/b'0' only) and fail-closed OSError handling prevent corrupt/transient reads
      from silently enabling features or overriding AicbmEnabled=0.
    - Persists feature toggles and autospeed_offset_mph written via companion --control back to Params
      so sunnylink and companion stay in sync. Ephemeral controls (paused, cruise_mph) are never persisted.
    """

    def __init__(self, cfg: DaemonConfig, params_dir: str | None = None, initial_debug: bool = False):
        self.cfg = cfg
        self.params_dir = params_dir or None
        self.enabled: bool = True
        self.waiting_enable: bool = False
        self._cli_debug: bool = bool(initial_debug)
        self._param_debug: bool = False
        self.pending_features: dict[str, bool] = {}
        self.transport_restart_requested: bool = False
        self._pending_transport_restart: bool = False
        self._startup_transport_eff: str | None = None
        self._last_raw: dict[str, bytes | object] = {}
        self._next_poll_t = -1e9
        self.errors = 0

    @property
    def debug(self) -> bool:
        return self._cli_debug or self._param_debug

    def _active_dir(self) -> str | None:
        if self.params_dir and os.path.isdir(self.params_dir):
            return self.params_dir
        return None

    def load_initial(self) -> list[str]:
        """Load any existing Aicbm* param files from params_dir into cfg/state. Returns applied summaries."""
        pdir = self._active_dir()
        if pdir is None:
            return []
        applied: list[str] = []

        raw_en = _read_param_raw(pdir, AICBM_ENABLED_PARAM)
        if raw_en is _PARAM_ERROR:
            self.errors += 1
        else:
            self._last_raw[AICBM_ENABLED_PARAM] = raw_en
            if raw_en is _PARAM_MISSING:
                # Match params_keys.h default ("0"): strictly opt-in when params_dir is active.
                self.enabled = False
                applied.append("enabled=False(default)")
            else:
                parsed_en = _parse_param_bool(raw_en)
                if parsed_en is not None:
                    self.enabled = parsed_en
                    applied.append(f"enabled={self.enabled}")

        for feat_name, pkey in AICBM_FEATURE_PARAMS.items():
            raw = _read_param_raw(pdir, pkey)
            if raw is _PARAM_ERROR:
                self.errors += 1
                continue
            self._last_raw[pkey] = raw
            val = _parse_param_bool(raw)
            if val is not None:
                attr = RUNTIME_FEATURES[feat_name][0]
                if attr is not None:
                    setattr(self.cfg, attr, val)
                    applied.append(f"{feat_name}={val}")

        raw_off = _read_param_raw(pdir, AICBM_OFFSET_PARAM)
        if raw_off is _PARAM_ERROR:
            self.errors += 1
        else:
            self._last_raw[AICBM_OFFSET_PARAM] = raw_off
            if isinstance(raw_off, bytes):
                try:
                    off = int(raw_off.decode("ascii"))
                    if AUTOSPEED_OFFSET_MIN <= off <= AUTOSPEED_OFFSET_MAX:
                        self.cfg.autospeed_limit_offset_mph = off
                        applied.append(f"offset={off:+d}")
                except (ValueError, UnicodeDecodeError):
                    pass

        raw_dbg = _read_param_raw(pdir, AICBM_DEBUG_PARAM)
        if raw_dbg is _PARAM_ERROR:
            self.errors += 1
        else:
            self._last_raw[AICBM_DEBUG_PARAM] = raw_dbg
            parsed_dbg = _parse_param_bool(raw_dbg)
            if parsed_dbg is not None:
                self._param_debug = parsed_dbg
                applied.append(f"debug={self.debug}")

        applied.extend(self._sync_road_offsets(pdir))
        applied.extend(self._sync_gap_params(pdir))
        for pkey in (AICBM_PREBRAKE_FEEL_PARAM, AICBM_CURVE_FEEL_PARAM):
            raw_p = _read_param_raw(pdir, pkey)
            if raw_p is _PARAM_ERROR:
                self.errors += 1
                continue
            self._last_raw[pkey] = raw_p
            if isinstance(raw_p, bytes):
                lbl = apply_aicbm_preset(self.cfg, pkey, raw_p)
                if lbl is not None:
                    applied.append(lbl)

        raw_tr = _read_param_raw(pdir, AICBM_TRANSPORT_PARAM)
        raw_adv = _read_param_raw(pdir, AICBM_ADVANCED_PARAM)
        if raw_tr is _PARAM_ERROR or raw_adv is _PARAM_ERROR:
            self.errors += 1
        else:
            self._last_raw[AICBM_TRANSPORT_PARAM] = raw_tr
            self._last_raw[AICBM_ADVANCED_PARAM] = raw_adv
            self._startup_transport_eff = read_transport_param(pdir)

        return applied

    def _sync_road_offsets(self, pdir: str) -> list[str]:
        """Apply the street/highway offsets if their settings changed. A bad value keeps its default."""
        keys = (AICBM_OFFSET_MODE_PARAM, *AICBM_OFFSET_ROAD_PARAMS)
        raws = [_read_param_raw(pdir, k) for k in keys]
        if any(r is _PARAM_ERROR for r in raws):
            self.errors += 1
            return []
        if all(k in self._last_raw and self._last_raw[k] == r for k, r in zip(keys, raws, strict=True)):
            return []
        self._last_raw.update(zip(keys, raws, strict=True))
        offsets = None
        if _parse_param_int(raws[0], 0, 1) == 1:
            street, highway = (_parse_param_int(r, AUTOSPEED_OFFSET_MIN, AUTOSPEED_OFFSET_MAX) for r in raws[1:])
            offsets = (3 if street is None else street, 5 if highway is None else highway)
        if offsets == self.cfg.autospeed_road_offsets_mph:
            return []
        self.cfg.autospeed_road_offsets_mph = offsets
        return ["offset=one" if offsets is None else f"offset={offsets[0]:+d}/{offsets[1]:+d}(street/highway)"]

    def _sync_gap_params(self, pdir: str) -> list[str]:
        """Apply gap settings that changed since the last read. Unchanged params never undo a tuning-file override."""
        applied: list[str] = []
        profile_raw = _read_param_raw(pdir, AICBM_GAP_PROFILE_PARAM)
        band_raws = tuple(_read_param_raw(pdir, k) for k in AICBM_GAP_BAND_PARAMS)
        if profile_raw is _PARAM_ERROR or any(r is _PARAM_ERROR for r in band_raws):
            self.errors += 1
        else:
            profile_changed = profile_raw != self._last_raw.get(AICBM_GAP_PROFILE_PARAM)
            bands_changed = band_raws != tuple(self._last_raw.get(k) for k in AICBM_GAP_BAND_PARAMS)
            self._last_raw[AICBM_GAP_PROFILE_PARAM] = profile_raw
            self._last_raw.update(zip(AICBM_GAP_BAND_PARAMS, band_raws, strict=False))
            resolved = resolve_gap_bars(profile_raw, band_raws)
            if resolved is not None and (profile_changed or (bands_changed and resolved[0] == AICBM_GAP_CUSTOM)):
                idx, bars = resolved
                self.cfg.gap_band_bars = bars
                applied.append(f"gapProfile={idx}({bars[0]}/{bars[1]}/{bars[2]})")

        rain_raw = _read_param_raw(pdir, AICBM_GAP_RAIN_PARAM)
        if rain_raw is _PARAM_ERROR:
            self.errors += 1
        elif rain_raw != self._last_raw.get(AICBM_GAP_RAIN_PARAM):
            self._last_raw[AICBM_GAP_RAIN_PARAM] = rain_raw
            extra = _parse_param_int(rain_raw, 0, AICBM_GAP_RAIN_MAX)
            if extra is not None:
                self.cfg.gap_rain_extra_bars = extra
                applied.append(f"gapRain=+{extra}")
        return applied

    def persist_feature(self, name: str, on: bool) -> bool:
        pkey = AICBM_FEATURE_PARAMS.get(name)
        pdir = self._active_dir()
        if not pkey or pdir is None:
            return False
        raw = b"1" if on else b"0"
        if _write_param_atomic(pdir, pkey, raw):
            self._last_raw[pkey] = raw
            self.pending_features.pop(name, None)
            return True
        self.errors += 1
        return False

    def persist_offset(self, offset_mph: int) -> bool:
        pdir = self._active_dir()
        if pdir is None:
            return False
        raw = str(int(offset_mph)).encode("ascii")
        if _write_param_atomic(pdir, AICBM_OFFSET_PARAM, raw):
            self._last_raw[AICBM_OFFSET_PARAM] = raw
            return True
        self.errors += 1
        return False

    def poll(self, snap: VehicleSnapshot, rt_ctrl: RuntimeControl) -> list[dict[str, Any]]:
        """Poll Aicbm* param files at most once per AICBM_PARAMS_POLL_S. Never raises."""
        if not self.params_dir or snap.now < self._next_poll_t:
            return []
        self._next_poll_t = snap.now + AICBM_PARAMS_POLL_S
        pdir = self._active_dir()
        if pdir is None:
            return []
        events: list[dict[str, Any]] = []
        applied: list[str] = []
        try:
            # 1. Master AicbmEnabled toggle (transient OSError preserves prior state; missing defaults to False/opt-in)
            raw_en = _read_param_raw(pdir, AICBM_ENABLED_PARAM)
            if raw_en is _PARAM_ERROR:
                self.errors += 1
            elif raw_en != self._last_raw.get(AICBM_ENABLED_PARAM):
                self._last_raw[AICBM_ENABLED_PARAM] = raw_en
                want_en: bool | None = False if raw_en is _PARAM_MISSING else _parse_param_bool(raw_en)
                if want_en is False:
                    self.waiting_enable = False
                    if self.enabled:
                        self.enabled = False
                        rt_ctrl.transport.reset()
                        rt_ctrl.transport._clear_memory("aicbm_disabled")
                        if rt_ctrl.gap_ctrl is not None:
                            rt_ctrl.gap_ctrl.reset()
                        events.append({
                            "event": "aicbm_enabled", "on": False, "cruise": snap.cruise_enabled,
                            "standstill": snap.standstill, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
                        })
                elif want_en is True and not self.enabled:
                    if rt_ctrl.can_enable(snap):
                        self.enabled = True
                        self.waiting_enable = False
                        rt_ctrl.transport.reset()
                        if rt_ctrl.gap_ctrl is not None:
                            rt_ctrl.gap_ctrl.reset()
                        events.append({
                            "event": "aicbm_enabled", "on": True, "cruise": snap.cruise_enabled,
                            "standstill": snap.standstill, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
                        })
                    else:
                        self.waiting_enable = True
            elif self.waiting_enable and not self.enabled and rt_ctrl.can_enable(snap):
                self.enabled = True
                self.waiting_enable = False
                rt_ctrl.transport.reset()
                if rt_ctrl.gap_ctrl is not None:
                    rt_ctrl.gap_ctrl.reset()
                events.append({
                    "event": "aicbm_enabled", "on": True, "cruise": snap.cruise_enabled,
                    "standstill": snap.standstill, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
                })

            # 2. Per-feature toggles (strict b"1"/b"0" parsing; empty/corrupt/error ignored)
            for feat_name, pkey in AICBM_FEATURE_PARAMS.items():
                raw = _read_param_raw(pdir, pkey)
                if raw is _PARAM_ERROR:
                    self.errors += 1
                    continue
                if raw != self._last_raw.get(pkey):
                    self._last_raw[pkey] = raw
                    want = _parse_param_bool(raw)
                    if want is None:
                        continue
                    attr = RUNTIME_FEATURES[feat_name][0]
                    if attr is None:
                        continue
                    if want == bool(getattr(self.cfg, attr)):
                        self.pending_features.pop(feat_name, None)
                        continue
                    if not want:
                        self.pending_features.pop(feat_name, None)
                        rt_ctrl._disable(feat_name, snap)
                        applied.append(f"{feat_name}:off")
                    elif rt_ctrl.available.get(feat_name, False):
                        if feat_name == "autospeed" or rt_ctrl.can_enable(snap):
                            self.pending_features.pop(feat_name, None)
                            rt_ctrl._clean_arbitrator(feat_name)
                            setattr(self.cfg, attr, True)
                            applied.append(f"{feat_name}:on")
                        else:
                            self.pending_features[feat_name] = True

            # Retry any features waiting for cruise-off / standstill
            if self.pending_features and rt_ctrl.can_enable(snap):
                for feat_name in list(self.pending_features):
                    self.pending_features.pop(feat_name, None)
                    attr = RUNTIME_FEATURES[feat_name][0]
                    if attr is not None and rt_ctrl.available.get(feat_name, False) and not bool(getattr(self.cfg, attr)):
                        rt_ctrl._clean_arbitrator(feat_name)
                        setattr(self.cfg, attr, True)
                        applied.append(f"{feat_name}:on")

            # 3. Autospeed speed-limit offset
            raw_off = _read_param_raw(pdir, AICBM_OFFSET_PARAM)
            if raw_off is _PARAM_ERROR:
                self.errors += 1
            elif raw_off != self._last_raw.get(AICBM_OFFSET_PARAM):
                self._last_raw[AICBM_OFFSET_PARAM] = raw_off
                if isinstance(raw_off, bytes):
                    try:
                        off = int(raw_off.decode("ascii"))
                        if AUTOSPEED_OFFSET_MIN <= off <= AUTOSPEED_OFFSET_MAX and off != self.cfg.autospeed_limit_offset_mph:
                            self.cfg.autospeed_limit_offset_mph = off
                            rt_ctrl.transport._as_applied_sl_target = None
                            rt_ctrl.transport._as_sl_candidate = None
                            applied.append(f"offset:{off:+d}")
                    except (ValueError, UnicodeDecodeError):
                        pass

            road_applied = self._sync_road_offsets(pdir)
            if road_applied:
                rt_ctrl.transport._as_applied_sl_target = None
                rt_ctrl.transport._as_sl_candidate = None
                applied.extend(road_applied)

            # 4. Enhanced debug logging toggle (CLI --debug remains a floor)
            raw_dbg = _read_param_raw(pdir, AICBM_DEBUG_PARAM)
            if raw_dbg is _PARAM_ERROR:
                self.errors += 1
            elif raw_dbg != self._last_raw.get(AICBM_DEBUG_PARAM):
                self._last_raw[AICBM_DEBUG_PARAM] = raw_dbg
                want_dbg = _parse_param_bool(raw_dbg)
                if want_dbg is not None:
                    prev_eff = self.debug
                    self._param_debug = want_dbg
                    if self.debug != prev_eff:
                        applied.append(f"debug:{'on' if self.debug else 'off'}")

            # 5. Tier-1 presets (gap profile / custom bars / rain gap, pre-brake feel, curve amount)
            gap_applied = self._sync_gap_params(pdir)
            if gap_applied:
                if rt_ctrl.gap_ctrl is not None:
                    rt_ctrl.gap_ctrl._presses_in_transition = 0
                    rt_ctrl.gap_ctrl._active_target_bar = None
                applied.extend(gap_applied)
            for pkey in (AICBM_PREBRAKE_FEEL_PARAM, AICBM_CURVE_FEEL_PARAM):
                raw_p = _read_param_raw(pdir, pkey)
                if raw_p is _PARAM_ERROR:
                    self.errors += 1
                    continue
                if raw_p != self._last_raw.get(pkey):
                    self._last_raw[pkey] = raw_p
                    if isinstance(raw_p, bytes):
                        lbl = apply_aicbm_preset(self.cfg, pkey, raw_p)
                        if lbl is not None:
                            applied.append(lbl)

            # 6. Transport mode / ShowAdvancedControls gate change -> defer while driving/engaged, restart cleanly once safe
            raw_tr = _read_param_raw(pdir, AICBM_TRANSPORT_PARAM)
            raw_adv = _read_param_raw(pdir, AICBM_ADVANCED_PARAM)
            if raw_tr is _PARAM_ERROR or raw_adv is _PARAM_ERROR:
                self.errors += 1
            elif (
                raw_tr != self._last_raw.get(AICBM_TRANSPORT_PARAM)
                or raw_adv != self._last_raw.get(AICBM_ADVANCED_PARAM)
            ):
                self._last_raw[AICBM_TRANSPORT_PARAM] = raw_tr
                self._last_raw[AICBM_ADVANCED_PARAM] = raw_adv
                self._pending_transport_restart = (read_transport_param(pdir) != self._startup_transport_eff)
            if self._pending_transport_restart and rt_ctrl.can_enable(snap):
                self._pending_transport_restart = False
                self.transport_restart_requested = True
                applied.append("transport:restart")

            if applied:
                events.append({
                    "event": "aicbm_params", "applied": applied,
                    "pending": sorted(self.pending_features),
                    "features": rt_ctrl.effective(),
                })
        except Exception:
            self.errors += 1
        return events


def _r(x: float | None, nd: int = 1) -> float | None:
    if x is None:
        return None
    try:
        xf = float(x)
    except (TypeError, ValueError):
        return None
    return round(xf, nd) if math.isfinite(xf) else None


def build_live_state(
    t: float,
    snap: VehicleSnapshot,
    cmd: ActionCommand,
    dec: TargetDecision | None,
    transport: BoundedButtonTransport,
    gap_desired_bar: int | None,
    recent: list[dict[str, Any]],
    tx_count: int,
    mode: str,
    features: dict[str, bool],
    a_ego: float | None = None,
    control: dict[str, Any] | None = None,
    light: int | None = None,
) -> dict[str, Any]:
    """Build a JSON-serializable snapshot of daemon state for --live-state."""
    lead = snap.lead_status and snap.lead_d_rel_m < 250.0
    cand = dec.candidate if dec is not None else None
    saved_src = (
        "preset"
        if (not snap.cruise_enabled and transport._pending_cruise_mph is not None)
        else transport._saved_src
    )
    sl_valid = snap.speed_limit_valid and snap.speed_limit_mph > 0
    sl_mph = snap.speed_limit_mph if sl_valid else None
    off = transport.cfg.limit_offset_for(snap.speed_limit_mph if sl_valid else 0)
    off_s = f"{off:+d}" if off != 0 else "+0"
    as_on = bool(features.get("autospeed"))
    if as_on:
        if cmd.source == "autospeed":
            as_mph: int | None = cmd.target_mph
            as_why: str | None = "slowing for road"
        elif sl_mph is not None:
            as_mph = max(transport.cfg.floor_mph, min(CRUISE_MPH_MAX, sl_mph + off))
            as_why = f"{sl_mph} limit {off_s}"
        else:
            as_mph = cmd.saved_mph if cmd.saved_mph > 0 else None
            as_why = f"no limit · holding {as_mph}" if as_mph is not None else "waiting for speed limit"
    else:
        as_mph = None
        as_why = None
    return {
        "t": round(t, 2),
        "wall": round(time.time(), 2),  # noqa: TID251  (a wall-clock stamp for people reading the file)
        "mode": mode,
        "features": features,
        "engaged": snap.cruise_enabled,
        "available": snap.cruise_available,
        "v_mph": _r(snap.v_ego_ms * MS_TO_MPH),
        "cluster_mph": snap.cluster_mph,
        "saved_mph": cmd.saved_mph,
        "saved_src": saved_src,
        "target_mph": cmd.target_mph,
        "source": cmd.source,
        "reason": cmd.reason,
        "auto_speed": {
            "mph": as_mph,
            "offset_mph": off,
            "limit_mph": sl_mph,
            "why": as_why,
            "next": None,
        },
        "decision": None if dec is None else {
            "target_mph": dec.target_mph, "source": dec.source, "reduction_active": dec.reduction_active,
            "reason": dec.reason, "ttc_s": _r(dec.ttc_s), "v_rel_ms": _r(dec.v_rel_ms, 2),
        },
        "lead": None if not lead else {
            "d_m": _r(snap.lead_d_rel_m), "v_mph": _r(snap.lead_v_ms * MS_TO_MPH),
        },
        "hold_target_mph": transport.hold_target_mph,
        "hold_source": transport.hold_source,
        "pending_dec": transport.pending_dec,
        "pending_inc": transport.pending_inc,
        "ack_stalled": transport.ack_stalled,
        "driver_yield_s": _r(max(0.0, transport.driver_yield_until - snap.now)),
        "blinker": "L" if snap.left_blinker else ("R" if snap.right_blinker else ""),
        "gas": snap.gas_pressed,
        "brake": snap.brake_pressed,
        "standstill": snap.standstill,
        "lat_accel": _r(snap.lat_accel_ms2, 2),
        "gap_bars": snap.gap_bars,
        "gap_desired": gap_desired_bar,
        "driver_buttons": list(snap.physical_rx_buttons),
        "tx_count": tx_count,
        "recent": list(recent),
        "a_ego": _r(a_ego, 2),
        "curve": {
            "vision_on": snap.scc_vision_enabled, "vision_active": snap.scc_vision_active,
            "vision_mph": _r(snap.scc_vision_v_target_ms * MS_TO_MPH) if snap.scc_vision_v_target_ms < V_UNSET_MS else None,
            # the speed A-ICBM slows to; vision_mph is sunnypilot's own
            "vision_used_mph": (_r(vision_curve_speed(snap, transport.cfg.curve_amount) * MS_TO_MPH)
                                if snap.scc_vision_v_target_ms < V_UNSET_MS else None),
            "map_on": snap.scc_map_enabled, "map_active": snap.scc_map_active,
            "map_mph": _r(snap.scc_map_v_target_ms * MS_TO_MPH) if snap.scc_map_v_target_ms < V_UNSET_MS else None,
        },
        "prebrake": None if not cand else {"a_req": cand.get("a_req"), "suppressed": cand.get("suppressed")},
        "light": light,
        "control": control,
    }


class LiveStateWriter:
    """Atomically writes daemon live state as JSON at most `hz` times/s. Inert when path is unset."""

    def __init__(self, path: str | None, hz: float = 4.0):
        self.path = path
        self.interval = 1.0 / hz if hz > 0 else 0.0
        self.last_t = -1e9
        self.errors = 0

    def due(self, now: float) -> bool:
        return bool(self.path) and (now - self.last_t) >= self.interval

    def write(self, now: float, state: dict[str, Any]) -> bool:
        if not self.path:
            return False
        self.last_t = now
        try:
            tmp = f"{self.path}.tmp"
            with open(tmp, "w", encoding="utf-8") as fp:
                json.dump(state, fp, separators=(",", ":"))
            os.replace(tmp, self.path)
            return True
        except Exception:
            self.errors += 1
            return False


class RuntimeControl:
    """Optional runtime control via a local JSON request file (--control) and A-ICBM Params sync.

    Safety rules:
      - Pause / feature OFF: accepted anytime.
      - Resume / feature ON: accepted only with cruise off or at standstill (never queued; autospeed ON allowed moving).
      - cruise_mph (Option A): accepted only while engaged, not paused/dashcam-locked/disabled, and within
        [floor_mph, CRUISE_MPH_MAX]; updates saved cruise speed so normal Set+/Set- transport walks to it.
      - Persistence: when `params_sync` is active, accepted feature toggles and `autospeed_offset_mph`
        persist to openpilot Params (/data/params/d/Aicbm*); `paused` and `cruise_mph` remain strictly ephemeral.
    """

    def __init__(
        self,
        cfg: DaemonConfig,
        transport: BoundedButtonTransport,
        gap_ctrl: DynamicGapController | None = None,
        path: str | None = None,
        dashcam_lock: DashcamLock | None = None,
        params_sync: AicbmParamsSync | None = None,
        can_subscribed: bool | None = None,
    ):
        self.cfg = cfg
        self.transport = transport
        self.gap_ctrl = gap_ctrl
        self.path = path
        self.dashcam_lock = dashcam_lock if dashcam_lock is not None else DashcamLock(transport, gap_ctrl, None)
        self.params_sync = params_sync
        self.boot = {
            k: (bool(getattr(cfg, attr)) if attr is not None else False)
            for k, (attr, _) in RUNTIME_FEATURES.items()
        }
        self.available = {k: (attr is not None) for k, (attr, _) in RUNTIME_FEATURES.items()}
        # Dynamic gap requires the `can` subscription chosen at start-up.
        self.available["dynamicGap"] = self.boot["dynamicGap"] if can_subscribed is None else bool(can_subscribed)
        self.paused = False
        self.seq = 0
        self.last: dict[str, Any] | None = None
        self.errors = 0
        self._next_poll_t = -1e9
        self._last_reduction_src = ""
        # Ignore any request file left over from before this daemon start.
        req = self._read()
        if req is not None:
            try:
                self.seq = int(req.get("seq", 0) or 0)
            except (TypeError, ValueError):
                self.seq = 0

    def effective(self) -> dict[str, bool]:
        return {
            k: (bool(getattr(self.cfg, attr)) if attr is not None else False)
            for k, (attr, _) in RUNTIME_FEATURES.items()
        }

    @staticmethod
    def can_enable(snap: VehicleSnapshot) -> bool:
        return (not snap.cruise_enabled) or snap.standstill

    @property
    def aicbm_disabled(self) -> bool:
        return self.params_sync is not None and not self.params_sync.enabled

    @property
    def quiet(self) -> bool:
        return self.paused or self.dashcam_lock.dashcam or self.aicbm_disabled

    def observe(self, dec: TargetDecision | None) -> None:
        if dec is not None and dec.reduction_active:
            self._last_reduction_src = dec.source

    def step(self, snap: VehicleSnapshot) -> ActionCommand:
        if self.quiet:
            self.transport.events = []
            self.transport.debug_events = []
            self.transport.last_decision = None
            reason = (
                "dashcam" if self.dashcam_lock.dashcam
                else ("aicbm_disabled" if self.aicbm_disabled else "paused")
            )
            return ActionCommand(
                button=None,
                reason=reason,
                target_mph=snap.cluster_mph,
                saved_mph=self.transport.v_cruise_saved_mph or snap.cluster_mph,
            )
        cmd = self.transport.step(snap)
        self.observe(self.transport.last_decision)
        return cmd

    def state(self, snap: VehicleSnapshot) -> dict[str, Any]:
        eff = self.effective()
        return {
            "enabled": bool(self.path),
            "paused": self.paused,
            "dashcam": self.dashcam_lock.dashcam,
            "dashcam_waiting": self.dashcam_lock.waiting,
            "aicbm_enabled": not self.aicbm_disabled,
            "aicbm_waiting": bool(self.params_sync.waiting_enable) if self.params_sync is not None else False,
            "seq": self.seq,
            "can_enable": self.can_enable(snap),
            "features": {k: {"on": eff[k], "boot": self.boot[k], "available": self.available[k]} for k in eff},
            "last": self.last,
        }

    def _read(self) -> dict[str, Any] | None:
        if not self.path:
            return None
        try:
            with open(self.path, encoding="utf-8") as fp:
                req = json.load(fp)
            return req if isinstance(req, dict) else None
        except (OSError, ValueError):
            return None

    def poll(self, snap: VehicleSnapshot) -> list[dict[str, Any]]:
        """Poll dashcam lock, A-ICBM params, then (once per CONTROL_POLL_S) the control request file. Never raises."""
        out: list[dict[str, Any]] = []
        try:
            out = self.dashcam_lock.poll(snap)
        except Exception:
            self.errors += 1
        if self.params_sync is not None:
            try:
                out = out + self.params_sync.poll(snap, self)
            except Exception:
                self.errors += 1
        if not self.path or snap.now < self._next_poll_t:
            return out
        self._next_poll_t = snap.now + CONTROL_POLL_S
        try:
            req = self._read()
            if req is None or int(req.get("seq", 0) or 0) <= self.seq:
                return out
            return out + self.apply(req, snap)
        except Exception:
            self.errors += 1
            return out

    def apply(self, req: dict[str, Any], snap: VehicleSnapshot) -> list[dict[str, Any]]:
        seq = int(req.get("seq", 0) or 0)
        accepted: list[str] = []
        rejected: list[dict[str, str]] = []

        if "paused" in req and bool(req["paused"]) != self.paused:
            if req["paused"]:
                self.paused = True
                accepted.append("pause")
            elif self.can_enable(snap):
                self.paused = False
                self.transport.reset()
                if self.gap_ctrl is not None:
                    self.gap_ctrl.reset()
                accepted.append("resume")
            else:
                rejected.append({"name": "resume", "why": "cruise is on: resume with cruise off or stopped"})

        feats = req.get("features") or {}
        if not isinstance(feats, dict):
            feats = {}
        for name, want in feats.items():
            if name not in RUNTIME_FEATURES:
                rejected.append({"name": str(name)[:40], "why": "unknown feature"})
                continue
            attr = RUNTIME_FEATURES[name][0]
            if attr is None:
                if bool(want):
                    rejected.append({"name": name, "why": "not available on this daemon"})
                continue
            if bool(want) == bool(getattr(self.cfg, attr)):
                if not want and self.params_sync is not None and name in self.params_sync.pending_features:
                    self.params_sync.persist_feature(name, False)
                    accepted.append(f"{name}:off")
                continue
            if not want:
                self._disable(name, snap)
                if self.params_sync is not None:
                    self.params_sync.persist_feature(name, False)
                accepted.append(f"{name}:off")
            elif not self.available[name]:
                rejected.append({"name": name, "why": "needs a daemon restart with it on"})
            elif name != "autospeed" and not self.can_enable(snap):
                rejected.append({"name": name, "why": "cruise is on: turn on with cruise off or stopped"})
            else:
                self._clean_arbitrator(name)
                setattr(self.cfg, attr, True)
                if self.params_sync is not None:
                    self.params_sync.persist_feature(name, True)
                accepted.append(f"{name}:on")

        if "cruise_mph" in req:
            raw_mph = req["cruise_mph"]
            if not isinstance(raw_mph, int) or isinstance(raw_mph, bool):
                rejected.append({"name": "cruise", "why": "cruise_mph must be an integer"})
            elif self.paused:
                rejected.append({"name": "cruise", "why": "A-ICBM is paused"})
            elif self.dashcam_lock.dashcam:
                rejected.append({"name": "cruise", "why": "dashcam lock is active"})
            elif self.aicbm_disabled:
                rejected.append({"name": "cruise", "why": "A-ICBM is disabled"})
            elif raw_mph < self.cfg.floor_mph:
                rejected.append({"name": "cruise", "why": f"below {self.cfg.floor_mph} mph floor"})
            elif raw_mph > CRUISE_MPH_MAX:
                rejected.append({"name": "cruise", "why": f"above {CRUISE_MPH_MAX} mph max"})
            elif not snap.cruise_enabled:
                self.transport.set_pending_cruise(raw_mph, snap.now)
                accepted.append(f"cruise:{raw_mph}")
            else:
                self.transport.clear_pending_cruise()
                self.transport.v_cruise_saved_mph = raw_mph
                self.transport._saved_src = "control"
                if self.transport.hold_target_mph is not None and raw_mph < self.transport.hold_target_mph:
                    self.transport.hold_target_mph = raw_mph
                elif self.transport.arbitrator._autospeed_active and raw_mph > (self.transport.hold_target_mph or 0):
                    self.transport.arbitrator._autospeed_override_floor_mph = raw_mph
                    self.transport.hold_target_mph = raw_mph
                if self.transport.override_slowdown_event and raw_mph < snap.cluster_mph:
                    self.transport.override_slowdown_event = False
                accepted.append(f"cruise:{raw_mph}")

        if "autospeed_offset_mph" in req:
            raw_off = req["autospeed_offset_mph"]
            if not isinstance(raw_off, int) or isinstance(raw_off, bool):
                rejected.append({"name": "autospeed_offset", "why": "autospeed_offset_mph must be an integer"})
            elif self.paused:
                rejected.append({"name": "autospeed_offset", "why": "A-ICBM is paused"})
            elif self.dashcam_lock.dashcam:
                rejected.append({"name": "autospeed_offset", "why": "dashcam lock is active"})
            elif self.aicbm_disabled:
                rejected.append({"name": "autospeed_offset", "why": "A-ICBM is disabled"})
            elif self.cfg.autospeed_road_offsets_mph is not None:
                rejected.append({"name": "autospeed_offset", "why": "street and highway offsets are on: change them in sunnylink"})
            elif raw_off < AUTOSPEED_OFFSET_MIN or raw_off > AUTOSPEED_OFFSET_MAX:
                rejected.append({
                    "name": "autospeed_offset",
                    "why": f"offset must be {AUTOSPEED_OFFSET_MIN} to +{AUTOSPEED_OFFSET_MAX} mph",
                })
            else:
                self.cfg.autospeed_limit_offset_mph = raw_off
                self.transport._as_applied_sl_target = None
                self.transport._as_sl_candidate = None
                if self.params_sync is not None:
                    self.params_sync.persist_offset(raw_off)
                accepted.append(f"offset:{raw_off:+d}")

        self.seq = seq
        self.last = {"seq": seq, "accepted": accepted, "rejected": rejected}
        return [{
            "event": "control", "seq": seq, "accepted": accepted, "rejected": rejected,
            "paused": self.paused, "features": self.effective(),
            "cruise": snap.cruise_enabled, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
            "saved_mph": self.transport.v_cruise_saved_mph, "cluster_mph": snap.cluster_mph,
        }]

    def _clean_arbitrator(self, name: str) -> None:
        arb = self.transport.arbitrator
        if name in ("vtsc", "mtsc"):
            arb._curve_start_t, arb._curve_last_seen_t, arb._curve_active = None, -1e9, False
        elif name == "leadPrebrake":
            arb._lead_prebrake_start_t = None
            arb._pb_target_mph = None
            arb._pb_last_t = -1e9
            arb.reset_lead_accel()
        elif name == "antiSurge":
            arb._antisurge_active = False
            arb._antisurge_cap_mph = 255.0
            arb._antisurge_saved_mph = 0
            arb._antisurge_trg = ""
            arb._lead_left_since = None
        elif name == "autospeed":
            arb.reset_autospeed()
            self.transport._as_applied_sl_target = None
            self.transport._as_sl_candidate = None

    def _disable(self, name: str, snap: VehicleSnapshot) -> None:
        attr, src = RUNTIME_FEATURES[name]
        if attr is None:
            return
        setattr(self.cfg, attr, False)
        tp = self.transport
        if src is not None:
            self._clean_arbitrator(name)
            holding = tp.hold_source == src or self._last_reduction_src == src
            if holding:
                tp.hold_target_mph = None
                tp.hold_source = ""
                tp._lower_candidate_target = None
                tp._lower_candidate_since = 0.0
                if snap.cruise_enabled and tp.v_cruise_saved_mph is not None:
                    landing = snap.cluster_mph - tp.pending_dec + tp.pending_inc
                    if landing < tp.v_cruise_saved_mph:
                        tp.v_cruise_saved_mph = max(self.cfg.floor_mph, landing)
                        tp._saved_src = "feature_off"
                self._last_reduction_src = ""
        elif name == "savedRestore":
            tp._clear_memory("feature_off")
        elif name == "autoResume":
            tp._standstill_since = None
            tp._standstill_lead_d_m = None
        elif name == "dynamicGap" and self.gap_ctrl is not None:
            self.gap_ctrl.reset()


def format_debug_transition(
    elapsed_s: float,
    prev_reason: str,
    cmd: ActionCommand,
    snap: VehicleSnapshot,
    dec: TargetDecision | None,
    transport: BoundedButtonTransport,
    gap_desired: int | None,
) -> str:
    """Format a compact diagnostic line for --debug state/reason transitions."""
    lead_s = f"{snap.lead_d_rel_m:.0f}m/{snap.lead_v_ms * MS_TO_MPH:.0f}mph" if snap.lead_status else "none"
    ttc_s = f"{dec.ttc_s:.1f}s" if (dec and dec.ttc_s > 0) else "-"
    hold_s = f"{transport.hold_target_mph}({transport.hold_source})" if transport.hold_target_mph is not None else "-"
    return (
        f"[DBG t={elapsed_s:6.1f}s] STATE {prev_reason or 'init'}->{cmd.reason} | " +
        f"v={snap.v_ego_ms * MS_TO_MPH:4.1f} clus={snap.cluster_mph} " +
        f"saved={cmd.saved_mph}({transport._saved_src}) tgt={cmd.target_mph}({cmd.source}) " +
        f"hold={hold_s} lead={lead_s} ttc={ttc_s} lat={snap.lat_accel_ms2:+.2f} " +
        f"gap={snap.gap_bars}->{gap_desired or '-'} debt=-{transport.pending_dec}/+{transport.pending_inc}"
    )


class CerealFreshness:
    """Monotonic freshness tracker for Cereal services, immune to short synchronous TX holds.

    Openpilot's SubMaster.alive timeout (~50 ms for 100 Hz services) is tighter than send_button()'s
    worst-case ~180 ms SCCM phase-lock + dual_hold window. Tracking last_rx_t on sm.updated[svc]
    with explicit timeouts safely above ~180 ms prevents false resets while still catching real
    radard/card/planner stalls.
    """

    def __init__(self) -> None:
        self.last_rx_t: dict[str, float] = {}

    def mark_updated(self, service: str, now: float) -> None:
        self.last_rx_t[service] = now

    def is_fresh(self, service: str, now: float, timeout_s: float) -> bool:
        t = self.last_rx_t.get(service)
        return t is not None and 0.0 <= (now - t) <= timeout_s


def extract_model_autospeed(mv: Any) -> tuple[float, float, bool]:
    """Extract (v_p20_3_10s_ms, desired_accel_ms2, should_stop) from cereal modelV2. Never raises."""
    if mv is None:
        return 255.0, 0.0, False
    try:
        vt = [float(x) for x in mv.velocity.t]
        vx = [float(x) for x in mv.velocity.x]
        if not vt or not vx:
            return 255.0, 0.0, False
        vals = sorted(v for tt, v in zip(vt, vx, strict=False) if 3.0 <= tt <= 10.0 and math.isfinite(v))
        if vals:
            idx = max(0, min(len(vals) - 1, int(0.2 * (len(vals) - 1))))
            v_p20 = max(0.0, vals[idx])
        else:
            v_p20 = max(0.0, vx[min(len(vx) - 1, 2)])
        a_des = float(mv.action.desiredAcceleration)
        if not math.isfinite(a_des):
            a_des = 0.0
        sstop = bool(mv.action.shouldStop)
        return v_p20, a_des, sstop
    except Exception:
        return 255.0, 0.0, False


def extract_model_v_p80(mv: Any) -> float:
    """Extract 80th-percentile predicted speed over 3..10 s from cereal modelV2 for snappy recovery."""
    if mv is None:
        return 255.0
    try:
        vt = [float(x) for x in mv.velocity.t]
        vx = [float(x) for x in mv.velocity.x]
        if not vt or not vx:
            return 255.0
        vals = sorted(v for tt, v in zip(vt, vx, strict=False) if 3.0 <= tt <= 10.0 and math.isfinite(v))
        if vals:
            idx = max(0, min(len(vals) - 1, int(0.8 * (len(vals) - 1))))
            return max(0.0, vals[idx])
        return max(0.0, vx[-1])
    except Exception:
        return 255.0


def extract_speed_limit_resolver(lp_sp: Any) -> tuple[bool, int, str]:
    """Extract (valid, mph, source) from longitudinalPlanSP.speedLimit.resolver. Never raises."""
    if lp_sp is None:
        return False, 0, ""
    try:
        res = lp_sp.speedLimit.resolver
        valid = bool(res.speedLimitValid)
        raw_ms = float(res.speedLimit)
        if valid and math.isfinite(raw_ms) and raw_ms > 0.5:
            return True, int(round(raw_ms * MS_TO_MPH)), str(res.source)
        return False, 0, str(res.source)
    except Exception:
        return False, 0, ""


def build_snapshot_from_cereal(
    now: float,
    cs: Any,
    cc: Any,
    lp_sp: Any,
    rs: Any,
    freshness: CerealFreshness,
    cluster_mph: int,
    gap_bars: int,
    gap_popup_open: bool,
    wiper_stat: int,
    phys_hits: list[str] | tuple[str, ...],
    dry_run: bool = False,
    mv: Any = None,
) -> VehicleSnapshot:
    """Assemble a VehicleSnapshot, failing safe to disengaged/absent on stale Cereal inputs."""
    cs_fresh = freshness.is_fresh("carState", now, CAR_STATE_STALE_S)
    cc_fresh = freshness.is_fresh("carControl", now, CAR_STATE_STALE_S)
    lp_fresh = freshness.is_fresh("longitudinalPlanSP", now, PLANNER_STALE_S)
    rs_fresh = freshness.is_fresh("radarState", now, PLANNER_STALE_S)
    gap_fresh = freshness.is_fresh("gap_18a", now, PLANNER_STALE_S)
    mv_fresh = mv is not None and freshness.is_fresh("modelV2", now, PLANNER_STALE_S)
    mv_p20, mv_ades, mv_stop = extract_model_autospeed(mv) if mv_fresh else (255.0, 0.0, False)
    mv_p80 = extract_model_v_p80(mv) if mv_fresh else 255.0
    sl_valid, sl_mph, sl_src = extract_speed_limit_resolver(lp_sp) if lp_fresh else (False, 0, "")

    scc_map = lp_sp.smartCruiseControl.map
    scc_vis = lp_sp.smartCruiseControl.vision
    lead_present = rs_fresh and bool(rs.leadOne.present)
    lead_a_raw = float(getattr(rs.leadOne, "aLeadK", 0.0)) if lead_present else 0.0
    lead_a = lead_a_raw if math.isfinite(lead_a_raw) else 0.0
    lead_tid = int(getattr(rs.leadOne, "radarTrackId", -1)) if lead_present else -1

    return VehicleSnapshot(
        now=now,
        v_ego_ms=float(cs.vEgo) if cs_fresh else 0.0,
        cluster_mph=cluster_mph if cs_fresh else 0,
        cruise_enabled=bool(cs.cruiseState.enabled) if cs_fresh else False,
        cruise_available=bool(cs.cruiseState.available) if cs_fresh else False,
        standstill=bool(cs.standstill) if cs_fresh else True,
        cruise_standstill=bool(cs.cruiseState.standstill) if cs_fresh else False,
        cc_resume=bool(cc.cruiseControl.resume) if cc_fresh else False,
        gas_pressed=bool(cs.gasPressed) if cs_fresh else False,
        brake_pressed=bool(cs.brakePressed) if cs_fresh else False,
        left_blinker=bool(cs.leftBlinker) if cs_fresh else False,
        right_blinker=bool(cs.rightBlinker) if cs_fresh else False,
        lat_accel_ms2=float(scc_vis.currentLateralAccel) if lp_fresh else 0.0,
        scc_map_enabled=bool(scc_map.enabled) if lp_fresh else False,
        scc_map_active=bool(scc_map.active) if lp_fresh else False,
        scc_map_v_target_ms=(float(scc_map.vTarget) if scc_map.vTarget > 0 else 255.0) if lp_fresh else 255.0,
        scc_vision_enabled=bool(scc_vis.enabled) if lp_fresh else False,
        scc_vision_active=bool(scc_vis.active) if lp_fresh else False,
        scc_vision_v_target_ms=(float(scc_vis.vTarget) if scc_vis.vTarget > 0 else 255.0) if lp_fresh else 255.0,
        scc_vision_entering=(str(scc_vis.state) == "entering") if lp_fresh else False,
        scc_vision_a_target_ms2=float(scc_vis.aTarget) if lp_fresh else 0.0,
        scc_vision_pred_lat_accel_ms2=float(scc_vis.maxPredictedLateralAccel) if lp_fresh else 0.0,
        lead_status=lead_present,
        lead_d_rel_m=float(rs.leadOne.dRel) if lead_present else 255.0,
        lead_v_ms=float(rs.leadOne.vLead) if lead_present else 0.0,
        lead_a_ms2=lead_a,
        lead_track_id=lead_tid,
        gap_bars=gap_bars if (gap_fresh or (dry_run and gap_bars > 0)) else 0,
        gap_popup_open=gap_popup_open if (gap_fresh or (dry_run and gap_bars > 0)) else False,
        wiper_stat=wiper_stat,
        speed_limit_valid=sl_valid,
        speed_limit_mph=sl_mph,
        speed_limit_source=sl_src,
        model_v_p20_ms=mv_p20,
        model_v_p80_ms=mv_p80,
        model_desired_accel=mv_ades,
        model_should_stop=mv_stop,
        physical_rx_buttons=tuple(phys_hits),
    )


def resolve_tx_mode(args: argparse.Namespace) -> bool:
    """Return dry_run (True = listen-only, False = live TX); fail loud on ambiguous flags."""
    if args.dry_run and args.live_tx:
        raise SystemExit("Refusing ambiguous flags: --dry-run cannot be combined with --live-tx.")
    if args.live_tx and not args.confirm_tx:
        raise SystemExit("Refusing live TX without BOTH --live-tx and --confirm-tx.")
    return not (args.live_tx and args.confirm_tx)


def resolve_dashcam_param(
    dashcam_lock_enabled: bool,
    param_arg: str,
    dry_run: bool,
    resolver: Callable[[str], str | None] = resolve_param_path,
) -> str | None:
    """Resolve the OpenpilotEnabledToggle path; fail closed in live-TX mode if lookup fails."""
    if not dashcam_lock_enabled:
        return None
    err_msg = ""
    try:
        path = resolver(param_arg or "")
    except Exception as exc:
        path = None
        err_msg = str(exc)
    if path:
        return path
    reason = err_msg or "empty param name/path"
    if not dry_run:
        raise SystemExit(
            f"Refusing live TX: --dashcam-lock could not resolve param {param_arg!r} ({reason}). " +
            "Pass --no-dashcam-lock to explicitly disable."
        )
    print(f"[AICBM] WARNING (dry-run): dashcam lock INACTIVE, could not resolve param {param_arg!r}: {reason}", flush=True)
    return None


def _fmt_v_target(enabled: bool, v_ms: float) -> str:
    return f"{int(enabled)}/{v_ms * MS_TO_MPH:.0f}" if v_ms < V_UNSET_MS else f"{int(enabled)}/-"


def find_acm_ports() -> list[str]:
    return sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/cu.usbmodem*"))


def autodetect_acm_port() -> str:
    candidates = find_acm_ports()
    if not candidates:
        raise SystemExit("No /dev/ttyACM* or /dev/cu.usbmodem* adapter found. Check RH02 PRO USB-C connection.")
    return candidates[0]


def read_transport_param(params_dir: str | None) -> str | None:
    """Read effective AicbmTransport ('slcan' or 'panda') from params_dir, or None if params_dir unavailable.

    Defaults to 'slcan' (Hardware USB CAN, matching params_keys.h default '0'). 'panda' (Software Panda,
    value '1') is locked behind ShowAdvancedControls == 1 so the untested software path cannot activate
    unless the user explicitly opts in via Developer -> Show Advanced Controls.
    """
    if not params_dir or not os.path.isdir(params_dir):
        return None
    raw = _read_param_raw(params_dir, AICBM_TRANSPORT_PARAM)
    if raw is _PARAM_MISSING:
        return "slcan"
    if not isinstance(raw, bytes):
        return "slcan"
    try:
        choice = AICBM_TRANSPORTS.get(int(raw.decode("ascii")), "slcan")
    except (ValueError, UnicodeDecodeError):
        return "slcan"
    if choice == "panda":
        raw_adv = _read_param_raw(params_dir, AICBM_ADVANCED_PARAM)
        if _parse_param_bool(raw_adv) is not True:
            return "slcan"
    return choice


def resolve_transport_policy(args: argparse.Namespace) -> str:
    """Resolve effective transport policy: 'auto', 'panda', or 'slcan'."""
    if args.port:
        return "slcan"
    choice = getattr(args, "transport", None)
    if choice in ("panda", "slcan"):
        return choice
    param_choice = read_transport_param(getattr(args, "params_dir", None))
    if param_choice in ("panda", "slcan"):
        return param_choice
    return "auto"


def resolve_transport(args: argparse.Namespace) -> tuple[str, str | None]:
    """Resolve active button transport: ('slcan', port) or ('panda', None)."""
    if args.port:
        return "slcan", args.port
    policy = resolve_transport_policy(args)
    if policy == "slcan":
        return "slcan", autodetect_acm_port()
    if policy == "panda":
        return "panda", None
    ports = find_acm_ports()
    if ports:
        return "slcan", ports[0]
    return "panda", None


def run_daemon(args: argparse.Namespace) -> int:
    sys.path[:0] = ["/data/openpilot", "/data/openpilot/openpilot"]
    import cereal.messaging as messaging

    dry_run = resolve_tx_mode(args)
    transport_policy = resolve_transport_policy(args)
    transport_mode, port = resolve_transport(args)
    auto_hotplug = (transport_policy == "auto")
    cfg = DaemonConfig(
        floor_mph=args.floor_mph,
        enable_vtsc=args.vtsc,
        enable_mtsc=args.mtsc,
        enable_lead_prebrake=args.lead_prebrake,
        enable_antisurge=args.antisurge,
        enable_auto_resume=args.auto_resume,
        enable_saved_restore=args.saved_restore,
        enable_dynamic_gap=args.dynamic_gap,
        enable_autospeed=args.autospeed,
        enable_autospeed_model=args.autospeed_model,
        gap_band_edges_mph=args.gap_band_edges,
        gap_band_bars=args.gap_band_bars,
    )
    # Precedence: CLI defaults -> sunnylink Params (incl. Tier-1 presets) -> /data/aicbm_tuning.json overrides
    params_sync = AicbmParamsSync(cfg, params_dir=args.params_dir, initial_debug=bool(args.debug))
    params_applied = params_sync.load_initial()
    tuning_applied, tuning_warnings = load_aicbm_tuning(cfg, args.tuning_file)
    debug = params_sync.debug
    transport = BoundedButtonTransport(cfg)
    try:
        gap_ctrl = DynamicGapController(cfg)
    except ValueError as exc:
        raise SystemExit(f"Refusing to start: {exc}") from exc
    link: SlcanHs2Link | PandaFordLink
    if transport_mode == "slcan":
        assert port is not None
        link = SlcanHs2Link(port=port, dry_run=dry_run, delay_ms=args.delay_ms)
    else:
        link = PandaFordLink(tx_path=args.panda_tx_path, dry_run=dry_run)

    running = True

    def _stop(_sig, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    services = ["carState", "carControl", "longitudinalPlanSP", "radarState"]
    # Panda mode MUST drain a non-conflated `can` socket so 100 Hz packets (and brief physical 0x083 button presses)
    # are never dropped between ~45 Hz daemon iterations.
    use_raw_can_sock = (transport_mode == "panda")
    can_wanted = (
        use_raw_can_sock
        or cfg.enable_dynamic_gap
        or bool(args.live_state)
        or bool(params_sync._active_dir())
    )
    if can_wanted and not use_raw_can_sock:
        services.append("can")

    op_param_path = resolve_dashcam_param(args.dashcam_lock, args.op_enabled_param or "", dry_run)
    dashcam_lock = DashcamLock(transport, gap_ctrl, op_param_path)
    rt_ctrl = RuntimeControl(
        cfg,
        transport,
        gap_ctrl=gap_ctrl,
        path=args.control,
        dashcam_lock=dashcam_lock,
        params_sync=params_sync,
        can_subscribed=can_wanted,
    )
    live_writer = LiveStateWriter(args.live_state, hz=args.live_state_hz)
    mode_tag = "dry-run" if dry_run else "live-tx"

    if transport_mode == "slcan":
        mode_str = "DRY-RUN (M1+O listen-only, ZERO TX)" if dry_run else "LIVE-TX (M0+O active HS2 injection)"
        target_str = f"slcan:{port}"
    else:
        mode_str = "DRY-RUN (panda bridge inactive, ZERO TX)" if dry_run else "LIVE-TX (Ford panda bridge via card.py)"
        target_str = f"panda:{args.panda_tx_path}"
    print(f"[AICBM] Starting on {target_str} | {mode_str} | floor={cfg.floor_mph} mph | debug={debug}", flush=True)
    print(
        f"[AICBM] Features: vtsc={cfg.enable_vtsc} mtsc={cfg.enable_mtsc} " +
        f"leadPrebrake={cfg.enable_lead_prebrake} antiSurge={cfg.enable_antisurge} " +
        f"autoResume={cfg.enable_auto_resume} savedRestore={cfg.enable_saved_restore} " +
        f"dynamicGap={cfg.enable_dynamic_gap} autospeed={cfg.enable_autospeed} " +
        f"autospeedModel={cfg.enable_autospeed_model} " +
        f"offset={cfg.autospeed_limit_offset_mph:+d} roadOffsets={cfg.autospeed_road_offsets_mph} " +
        f"aicbmEnabled={params_sync.enabled} dashcamLock={args.dashcam_lock}",
        flush=True,
    )
    if params_applied:
        print(f"[AICBM] A-ICBM Params ({args.params_dir}): {', '.join(params_applied)}", flush=True)
    if tuning_applied:
        print(f"[AICBM] A-ICBM Tuning ({args.tuning_file}): {', '.join(tuning_applied)}", flush=True)
    for w in tuning_warnings:
        print(f"[AICBM] WARNING tuning ({args.tuning_file}): {w}", flush=True)
    if args.live_state or args.control:
        print(
            f"[AICBM] IPC: live_state={args.live_state or 'off'} ({args.live_state_hz} Hz) " +
            f"control={args.control or 'off'}",
            flush=True,
        )

    sm = messaging.SubMaster(services)
    can_sock = messaging.sub_sock("can", conflate=False) if use_raw_can_sock else None
    model_sm = messaging.SubMaster(["modelV2"]) if cfg.enable_autospeed else None
    freshness = CerealFreshness()

    if dashcam_lock.dashcam:
        print("[AICBM] DASHCAM lock ON -- sending nothing", flush=True)
    if not params_sync.enabled:
        print("[AICBM] A-ICBM disabled via AicbmEnabled=0 -- sending nothing", flush=True)
    if debug:
        print(
            f"[DBG] config: services={services} delay_ms={args.delay_ms} " +
            f"gap_edges={cfg.gap_band_edges_mph} gap_bars={cfg.gap_band_bars} " +
            f"op_param={op_param_path} log_jsonl={args.log_jsonl}",
            flush=True,
        )

    log_fp = None
    exit_code = 0
    t_start = time.monotonic()
    last_status_t = t_start
    last_usb_check_t = t_start
    last_hb_t = -1e9
    hb_written = False
    last_reason = ""
    last_dbg_reason = ""
    last_dbg_phys: tuple[str, ...] = ()
    last_dbg_phys_t = -1e9
    last_dbg_probe_t = -1e9
    last_dbg_probe_jsonl_t = -1e9
    last_dbg_gap_snap: tuple[Any, ...] | None = None
    last_dbg_dashcam_waiting = False
    sim_cluster_mph: int | None = None
    last_real_cluster_mph: int | None = None
    live_gap_bars: int = 0
    live_gap_popup: bool = False
    live_light: int | None = None
    sim_gap_bars: int = 0
    sim_gap_popup: bool = False
    recent_tx: list[dict[str, Any]] = []

    try:
        log_fp = open(args.log_jsonl, "a", encoding="utf-8") if args.log_jsonl else None
        link.open()
        t_start = time.monotonic()
        last_status_t = t_start
        if args.heartbeat_path and not dry_run and params_sync.enabled:
            write_aicbm_heartbeat(args.heartbeat_path, transport_mode, t_start)
            last_hb_t = t_start
            hb_written = True

        while running:
            now = time.monotonic()
            elapsed = now - t_start
            if args.seconds > 0 and elapsed >= args.seconds:
                break
            if args.heartbeat_path and not dry_run:
                if params_sync.enabled:
                    if (now - last_hb_t) >= 1.0:
                        write_aicbm_heartbeat(args.heartbeat_path, transport_mode, now)
                        last_hb_t = now
                        hb_written = True
                elif hb_written:
                    clear_aicbm_heartbeat(args.heartbeat_path)
                    hb_written = False
            if auto_hotplug and transport_mode == "panda" and (now - last_usb_check_t) >= 5.0:
                last_usb_check_t = now
                if find_acm_ports():
                    print("[AICBM] USB slcan adapter detected; exiting to switch from panda to slcan.", flush=True)
                    exit_code = 3
                    break

            phys_hits = link.poll(timeout_s=0.02)
            sm.update(0)
            for svc in services:
                if sm.updated[svc]:
                    freshness.mark_updated(svc, now)

            mv = None
            if cfg.enable_autospeed:
                if model_sm is None:
                    model_sm = messaging.SubMaster(["modelV2"])
                    print("[AICBM] Autospeed enabled: subscribed to modelV2 lazily", flush=True)
                model_sm.update(0)
                if model_sm.updated["modelV2"]:
                    freshness.mark_updated("modelV2", now)
                mv = model_sm["modelV2"]

            can_batches: list[Any] = []
            if can_sock is not None:
                drained = messaging.drain_sock(can_sock)
                if drained:
                    freshness.mark_updated("can", now)
                    for msg in drained:
                        can_batches.append(msg.can)
            elif "can" in services and sm.updated["can"]:
                can_batches.append(sm["can"])

            for batch in can_batches:
                for frame in batch:
                    addr = frame.address  # one capnp field per frame: a second one doubles the cost of this loop
                    if addr == ADDR_18A:
                        if cfg.enable_dynamic_gap and frame.src == 2 and len(frame.dat) >= 5:
                            live_gap_popup, live_gap_bars = decode_18a_gap(bytes(frame.dat))
                            freshness.mark_updated("gap_18a", now)
                            if dry_run and sim_gap_bars == 0 and live_gap_bars > 0:
                                sim_gap_bars = live_gap_bars
                                sim_gap_popup = live_gap_popup
                    elif addr == ADDR_3B3 and frame.src == 0:
                        live_light = decode_3b3_light(bytes(frame.dat))
                        freshness.mark_updated("light_3b3", now)
                    elif addr == ADDR_083 and isinstance(link, PandaFordLink) and frame.src == 0 and len(frame.dat) == 8:
                        hits = link.ingest_083_frame(bytes(frame.dat), now)
                        if hits:
                            phys_hits.extend(hits)

            cs = sm["carState"]
            cc = sm["carControl"]
            lp_sp = sm["longitudinalPlanSP"]
            rs = sm["radarState"]

            real_cluster_mph = int(round(cs.cruiseState.speedCluster * MS_TO_MPH)) if cs.cruiseState.speedCluster > 0 else 0
            if dry_run:
                if not cs.cruiseState.enabled or real_cluster_mph != last_real_cluster_mph or sim_cluster_mph is None:
                    sim_cluster_mph = real_cluster_mph
                    last_real_cluster_mph = real_cluster_mph
                cluster_mph = sim_cluster_mph
            else:
                cluster_mph = real_cluster_mph

            snap = build_snapshot_from_cereal(
                now=now,
                cs=cs,
                cc=cc,
                lp_sp=lp_sp,
                rs=rs,
                freshness=freshness,
                cluster_mph=cluster_mph,
                gap_bars=sim_gap_bars if (dry_run and sim_gap_bars > 0) else live_gap_bars,
                gap_popup_open=sim_gap_popup if (dry_run and sim_gap_bars > 0) else live_gap_popup,
                wiper_stat=link.last_wiper_stat,
                phys_hits=phys_hits,
                dry_run=dry_run,
                mv=mv,
            )

            if debug and snap.physical_rx_buttons and (
                snap.physical_rx_buttons != last_dbg_phys or (now - last_dbg_phys_t) >= 0.5
            ):
                last_dbg_phys = snap.physical_rx_buttons
                last_dbg_phys_t = now
                print(
                    f"[DBG t={elapsed:6.1f}s] PHYS_RX buttons={','.join(snap.physical_rx_buttons)} " +
                    f"acc={int(snap.cruise_enabled)} clus={snap.cluster_mph}",
                    flush=True,
                )
            elif not snap.physical_rx_buttons:
                last_dbg_phys = ()

            ctrl_events = rt_ctrl.poll(snap)
            debug = params_sync.debug
            if params_sync.transport_restart_requested:
                print("[AICBM] AicbmTransport changed in Params; exiting for supervisor restart.", flush=True)
                exit_code = 3
                break
            if ctrl_events:
                for ev in ctrl_events:
                    if ev.get("event") == "dashcam":
                        print(f"[AICBM] DASHCAM lock {'ON -- sending nothing' if ev['on'] else 'off'}", flush=True)
                    elif ev.get("event") == "aicbm_enabled":
                        print(f"[AICBM] A-ICBM {'ENABLED' if ev['on'] else 'DISABLED -- sending nothing'}", flush=True)
                    elif ev.get("event") == "aicbm_params":
                        print(
                            f"[AICBM] AICBM_PARAMS applied={ev['applied']} pending={ev['pending']}",
                            flush=True,
                        )
                    elif ev.get("event") == "control":
                        print(
                            f"[AICBM] CONTROL seq={ev['seq']} ok={ev['accepted']} " +
                            f"rej={ev['rejected']} paused={ev['paused']}",
                            flush=True,
                        )
                    if log_fp:
                        log_fp.write(json.dumps({"t": round(elapsed, 3), **ev}) + "\n")
                if log_fp:
                    log_fp.flush()
            if debug:
                if dashcam_lock.waiting and not last_dbg_dashcam_waiting:
                    print(f"[DBG t={elapsed:6.1f}s] DASHCAM switch flipped, waiting for cruise off or standstill", flush=True)
                last_dbg_dashcam_waiting = dashcam_lock.waiting

            tp_prev = transport.tx_rollback_state()
            cmd = rt_ctrl.step(snap)
            dec = transport.last_decision

            if transport.events:
                for ev in transport.events:
                    if debug:
                        print(f"[DBG t={elapsed:6.1f}s] EVENT {json.dumps(ev)}", flush=True)
                    if log_fp:
                        log_fp.write(json.dumps({"t": round(elapsed, 3), **ev}) + "\n")
                if log_fp:
                    log_fp.flush()

            if debug and transport.debug_events:
                for ev in transport.debug_events:
                    print(
                        f"[DBG t={elapsed:6.1f}s] ACK clus {ev['prev_mph']}->{ev['cluster_mph']} " +
                        f"(delta={ev['delta']:+d} acked={ev['acked']} unexp={ev['unexplained']}) " +
                        f"saved={ev['saved_mph']}({ev['saved_src']}) debt=-{ev['pending_dec']}/+{ev['pending_inc']}",
                        flush=True,
                    )
                    if log_fp:
                        log_fp.write(json.dumps({"t": round(elapsed, 3), **ev}) + "\n")
                if log_fp:
                    log_fp.flush()

            if debug and dec is not None and dec.candidate is not None:
                if log_fp and (now - last_dbg_probe_jsonl_t) >= DEBUG_PROBE_JSONL_INTERVAL_S:
                    last_dbg_probe_jsonl_t = now
                    cand = {"t": round(elapsed, 3), "event": "prebrake_candidate", "saved_mph": transport.v_cruise_saved_mph}
                    cand.update(dec.candidate)
                    log_fp.write(json.dumps(cand) + "\n")
                    log_fp.flush()
                if (now - last_dbg_probe_t) >= 1.0:
                    last_dbg_probe_t = now
                    c = dec.candidate
                    print(
                        f"[DBG t={elapsed:6.1f}s] PREBRAKE_PROBE d={c['d_m']}m a_req={c['a_req']} " +
                        f"v={c['v_ego_mph']}/{c['v_lead_mph']}mph v_rel={c['v_rel_ms']}m/s " +
                        f"ttc={c['ttc_s']}s suppressed={c['suppressed']}",
                        flush=True,
                    )

            busy_speed = (
                cmd.button is not None
                or transport.pending_dec > 0
                or transport.pending_inc > 0
                or now < transport.driver_yield_until
            )
            gap_prev = gap_ctrl.tx_rollback_state()
            gap_cmd = None if rt_ctrl.quiet else gap_ctrl.step(snap, busy_with_speed=busy_speed)
            if debug and cfg.enable_dynamic_gap:
                gap_snap = gap_ctrl.debug_snapshot(now, snap.gap_bars)
                if gap_snap != last_dbg_gap_snap:
                    last_dbg_gap_snap = gap_snap
                    bars, des, band, rain_on, cutin_on, below_fl = gap_snap
                    print(
                        f"[DBG t={elapsed:6.1f}s] GAP bars={bars} desired={des or '-'} band={band or '-'} " +
                        f"rain={int(rain_on)} cutin={int(cutin_on)} below_floor={int(below_fl)} wiper={snap.wiper_stat}",
                        flush=True,
                    )

            if cmd.button is None and gap_cmd is not None:
                cmd = gap_cmd

            if cmd.button is not None:
                ok, tx_info, abort_hits = link.send_button(cmd.button, now, dual_hold=cmd.dual_hold)
                if ok and dry_run:
                    if sim_cluster_mph is not None:
                        if cmd.button == "set_dec":
                            sim_cluster_mph = max(cfg.floor_mph, sim_cluster_mph - 1)
                        elif cmd.button == "set_inc":
                            sim_cluster_mph += 1
                    if cmd.button == "gap_toggle" and sim_gap_bars in (1, 2, 3, 4):
                        if not sim_gap_popup:
                            sim_gap_popup = True
                        else:
                            sim_gap_bars = 4 if sim_gap_bars == 1 else (sim_gap_bars - 1)
                if not ok:
                    if cmd.button == "gap_toggle":
                        gap_ctrl.rollback_tx(gap_prev)
                    else:
                        transport.rollback_tx(cmd.button, tp_prev)
                if abort_hits:
                    abort_now = time.monotonic()
                    transport.on_physical_rx(abort_hits, abort_now, snap.cruise_enabled, snap.cluster_mph)
                    if "gap_toggle" in abort_hits:
                        gap_ctrl.on_physical_gap(abort_now)
                if args.live_state:
                    recent_tx.insert(0, {
                        "t": round(elapsed, 2), "button": cmd.button, "ok": ok, "info": tx_info,
                        "cluster_mph": snap.cluster_mph, "target_mph": cmd.target_mph,
                        "source": cmd.source, "reason": cmd.reason,
                    })
                    del recent_tx[LIVE_STATE_RECENT:]
                print(
                    f"[t={elapsed:6.1f}s] {cmd.button.upper():10s} ({tx_info}) | " +
                    f"v={snap.v_ego_ms * MS_TO_MPH:4.1f} clus={snap.cluster_mph} saved={cmd.saved_mph} " +
                    f"tgt={cmd.target_mph} src={cmd.source} ({cmd.reason}) " +
                    f"debt=-{transport.pending_dec}/+{transport.pending_inc}",
                    flush=True,
                )
                if log_fp:
                    log_fp.write(json.dumps({
                        "t": round(elapsed, 3), "event": "tx", "button": cmd.button,
                        "tx_info": tx_info, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
                        "cluster_mph": snap.cluster_mph, "saved_mph": cmd.saved_mph,
                        "target_mph": cmd.target_mph, "source": cmd.source, "reason": cmd.reason,
                        "pending_dec": transport.pending_dec, "pending_inc": transport.pending_inc,
                        "decision_target_mph": dec.target_mph if dec else None,
                        "v_rel_ms": dec.v_rel_ms if dec else None,
                        "ttc_s": dec.ttc_s if dec else None,
                        "hold_target_mph": transport.hold_target_mph,
                        "hold_source": transport.hold_source,
                        "saved_src": transport._saved_src,
                    }) + "\n")
                    log_fp.flush()
            else:
                log_reason = logged_reason(cmd.reason, snap.cruise_enabled)
                if debug and log_reason != last_dbg_reason:
                    print(
                        format_debug_transition(elapsed, last_dbg_reason, cmd, snap, dec, transport, gap_ctrl.desired_bar),
                        flush=True,
                    )
                    last_dbg_reason = log_reason
                if log_reason != last_reason and log_reason not in ("dec_pacing", "inc_pacing", "on_target"):
                    last_reason = log_reason
                    if log_fp:
                        log_fp.write(json.dumps({
                            "t": round(elapsed, 3), "event": "state", "reason": log_reason,
                            "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1), "cluster_mph": snap.cluster_mph,
                            "saved_mph": cmd.saved_mph, "target_mph": cmd.target_mph, "source": cmd.source,
                            "decision_target_mph": dec.target_mph if dec else None,
                            "v_rel_ms": dec.v_rel_ms if dec else None,
                            "ttc_s": dec.ttc_s if dec else None,
                            "hold_target_mph": transport.hold_target_mph,
                            "hold_source": transport.hold_source,
                            "saved_src": transport._saved_src,
                        }) + "\n")
                        log_fp.flush()

            if live_writer.due(now):
                a_ego = float(cs.aEgo) if freshness.is_fresh("carState", now, CAR_STATE_STALE_S) else None
                live_writer.write(now, build_live_state(
                    t=elapsed, snap=snap, cmd=cmd, dec=dec, transport=transport,
                    gap_desired_bar=gap_ctrl.desired_bar, recent=recent_tx,
                    tx_count=link.tx_count, mode=mode_tag, features=rt_ctrl.effective(),
                    a_ego=a_ego, control=rt_ctrl.state(snap),
                    light=live_light if freshness.is_fresh("light_3b3", now, LIGHT_STALE_S) else None,
                ))

            if (now - last_status_t) >= args.status_interval_s:
                last_status_t = now
                gap_str = f" gap={snap.gap_bars}->{gap_ctrl.desired_bar or '-'}(w={snap.wiper_stat})" if cfg.enable_dynamic_gap else ""
                mtsc_str = f" mtsc={_fmt_v_target(snap.scc_map_enabled, snap.scc_map_v_target_ms)}" if cfg.enable_mtsc else ""
                vtsc_str = f" vtsc={_fmt_v_target(snap.scc_vision_enabled, snap.scc_vision_v_target_ms)}" if cfg.enable_vtsc else " vtsc=off"
                print(
                    f"[STAT t={elapsed:6.1f}s] 0x083_rx={link.rx_083_count} tx={link.tx_count} " +
                    f"acc={int(snap.cruise_enabled)} v={snap.v_ego_ms * MS_TO_MPH:4.1f}mph " +
                    f"clus={snap.cluster_mph} saved={cmd.saved_mph} tgt={cmd.target_mph}({cmd.source})" +
                    f"{mtsc_str}{vtsc_str}{gap_str} reason={cmd.reason}",
                    flush=True,
                )
    except SlcanDisconnectedError as exc:
        print(f"[AICBM] Serial link lost ({exc}); exiting for supervisor restart.", flush=True)
        exit_code = 2
    finally:
        if hb_written:
            clear_aicbm_heartbeat(args.heartbeat_path)
        link.close()
        if log_fp:
            log_fp.close()
        print(f"[AICBM] Stopped cleanly. 0x083_rx={link.rx_083_count}, tx={link.tx_count}", flush=True)
    return exit_code


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="BluePilot A-ICBM (Advanced ICBM) daemon (Alpha)")
    p.add_argument("--transport", choices=("auto", "slcan", "panda"), default="auto",
                   help="Button transport: auto (slcan if USB adapter present, else Ford panda), slcan, or panda")
    p.add_argument("--port", default=None, help="Serial device path for slcan (forces --transport slcan)")
    p.add_argument("--panda-tx-path", default=PANDA_TX_PATH,
                   help=f"Short-TTL IPC path for Ford panda bridge in card.py (default: {PANDA_TX_PATH})")
    p.add_argument("--heartbeat-path", default=AICBM_HEARTBEAT_PATH,
                   help=f"Heartbeat file: which transport the daemon is running on (default: {AICBM_HEARTBEAT_PATH}; empty disables)")
    p.add_argument("--dry-run", action="store_true", help="Listen-only M1+O (default when --live-tx not set)")
    p.add_argument("--live-tx", action="store_true", help="Enable active HS2 CAN TX (requires --confirm-tx)")
    p.add_argument("--confirm-tx", action="store_true", help="Required safety confirmation with --live-tx")
    p.add_argument("--floor-mph", type=int, default=15, help="Minimum ACC set speed in mph (default: 15)")
    p.add_argument("--delay-ms", type=float, default=12.0, help="Post-RX TX delay in ms (default: 12)")
    p.add_argument("--seconds", type=float, default=0.0, help="Run for N seconds then exit (0 = indefinite)")
    p.add_argument("--status-interval-s", type=float, default=5.0, help="Heartbeat status print interval (s)")
    p.add_argument("--log-jsonl", default="/tmp/aicbm.jsonl", help="JSONL event log path (empty string disables)")
    p.add_argument("--debug", action=argparse.BooleanOptionalAction, default=False,
                   help="Enhanced diagnostic logging (state transitions, ACKs, physical RX, gap/prebrake probes)")

    # Uniform on/off feature flags
    p.add_argument("--vtsc", action=argparse.BooleanOptionalAction, default=True,
                   help="BluePilot Vision Turn Speed Control curve slowdown (default: on)")
    p.add_argument("--mtsc", action=argparse.BooleanOptionalAction, default=False,
                   help="BluePilot Map Turn Speed Control curve slowdown (default: off)")
    p.add_argument("--lead-prebrake", action=argparse.BooleanOptionalAction, default=False,
                   help="Smooth lead pre-braking + C1-C3 recovery hysteresis + traffic cap (default: off)")
    p.add_argument("--antisurge", action=argparse.BooleanOptionalAction, default=False,
                   help="Lane-change / lead-clear anti-surge ramp (default: off)")
    p.add_argument("--auto-resume", action=argparse.BooleanOptionalAction, default=False,
                   help="Standstill Res+ auto-resume on lead departure (default: off)")
    p.add_argument("--saved-restore", action=argparse.BooleanOptionalAction, default=False,
                   help="Restore pre-slowdown speed on Res after braking (default: off)")
    p.add_argument("--dynamic-gap", action=argparse.BooleanOptionalAction, default=False,
                   help="Dynamic ACC follow-gap switching via 0x18A + wipers + cut-in (default: off)")
    p.add_argument("--autospeed", action=argparse.BooleanOptionalAction, default=False,
                   help="Smoothed modelV2 scene-based speed control down to 15 mph floor (default: off)")
    p.add_argument("--autospeed-model", action=argparse.BooleanOptionalAction, default=True,
                   help="Auto Speed also slows for the model's predicted stops/turns (off = posted limit + offset only; default: on)")
    p.add_argument("--dashcam-lock", action=argparse.BooleanOptionalAction, default=True,
                   help="Obey BluePilot OpenpilotEnabledToggle dashcam switch (default: on)")
    p.add_argument("--op-enabled-param", default=OP_ENABLED_PARAM,
                   help="Param name or file path for --dashcam-lock (default: OpenpilotEnabledToggle)")

    p.add_argument("--gap-band-edges", type=lambda s: parse_gap_band_arg(s, float),
                   default=DaemonConfig.gap_band_edges_mph,
                   help="city|suburban and suburban|highway edges in mph (default: 35,55)")
    p.add_argument("--gap-band-bars", type=lambda s: parse_gap_band_arg(s, int),
                   default=DaemonConfig.gap_band_bars,
                   help="follow-gap bar for city,suburban,highway, each 1..4 (default: 1,2,2)")
    p.add_argument("--live-state", default=None,
                   help="Optional JSON file rewritten with live daemon state (default: off)")
    p.add_argument("--live-state-hz", type=float, default=4.0,
                   help="Max write rate for --live-state in Hz (default: 4.0)")
    p.add_argument("--control", default=None,
                   help="Optional JSON request file polled once/s for runtime pause/features/cruise_mph (default: off)")
    p.add_argument("--params-dir", default=AICBM_PARAMS_DIR,
                   help=f"openpilot params directory for Aicbm* two-way sync (default: {AICBM_PARAMS_DIR}; empty disables)")
    p.add_argument("--tuning-file", default=AICBM_TUNING_FILE,
                   help=f"Optional deep-tuning JSON file loaded at start (default: {AICBM_TUNING_FILE}; empty disables)")
    return p


if __name__ == "__main__":
    raise SystemExit(run_daemon(build_arg_parser().parse_args()))
