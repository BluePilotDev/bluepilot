"""A-ICBM's settings: the numbers it runs on (DaemonConfig), the Params that change them, and the optional tuning file."""
from __future__ import annotations

import dataclasses
import json
import math
from typing import Any

MS_TO_MPH = 2.2369362920544
MPH_TO_MS = 1.0 / MS_TO_MPH
V_UNSET_MS = 90.0  # > ~201 mph; sunnypilot V_CRUISE_UNSET is 255.0

AICBM_TUNING_FILE = "/data/aicbm_tuning.json"
AICBM_TRANSPORT_PARAM = "AicbmTransport"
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
CRUISE_MPH_MAX = 85
AUTOSPEED_OFFSET_MIN = -5
AUTOSPEED_OFFSET_MAX = 15
CURVE_A_LITTLE, CURVE_MEDIUM, CURVE_A_LOT = 0, 1, 2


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
    # Hysteresis: pre-brake fires at <= 22 s TTC; recovery waits until > 30 s TTC.
    recovery_hold_lead_ttc_s: float = 30.0
    # Dwell: wait 3 s after last Set- or closing-lead inside recovery_hold_lead_ttc_s before Set+.
    recovery_dwell_s: float = 3.0
    # Lead-speed cap: while a slower lead is closing, cap recovery to lead speed + margin.
    recovery_cap_to_closing_lead: bool = True
    hold_release_delay_s: float = 1.8
    curve_hold_release_delay_s: float = 3.0
    # Debounce downward ratchet before retaining as recovery hold (clicks are never delayed).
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
    # Auto Speed (speed-limit + offset road speed, open-road modelV2 slowdowns,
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
    # Saved-speed restore tuning
    saved_restore_min_gap_mph: int = 2
    saved_restore_expiry_s: float = 180.0
    saved_restore_res_window_s: float = 1.0
    saved_restore_cluster_tol_mph: int = 1
    # Lead pre-brake & traffic-speed recovery cap tuning. The TTC gate is 22 s (was 18: the 18-22 s band held 20
    # candidate groups in the daemon logs, nearly all of which fired again within a second anyway) and the target
    # glides down instead of stepping straight to v_safe: the drop rate is lead_prebrake_max_drop_mph_s at the
    # threshold, scaled up with a_req so a hard closure still falls at the 5 mph/s press pace.
    # From this speed up stock ACC alone handles cars ahead: no pre-braking, and a car ahead does not
    # hold back the way up to the saved speed.
    lead_prebrake_max_v_mph: int = 55
    # Above this speed only for a car going less than half ours, stopped or nearly so. ACC handles the rest: pre-braking
    # for a 40 mph car took the set speed from 60 to 39 where ACC alone would have eased off.
    lead_prebrake_moving_max_v_mph: int = 35
    lead_prebrake_slow_lead_frac: float = 0.5
    # The faster we go, the less far below our own speed it may set the speed, and the slower it gets there:
    # (mph, how far below in mph, mph/s), straight lines between. Below the first row there is no limit.
    lead_prebrake_fade: tuple[tuple[float, float, float], ...] = (
        (25.0, 10.0, 4.0), (30.0, 7.0, 3.0), (35.0, 4.0, 2.0), (40.0, 2.0, 1.4), (45.0, 1.0, 0.75), (50.0, 0.0, 0.5),
    )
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
    # noise jump while a real lead->far-car swap (30 -> 90 m on a recorded drive) still fires.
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
    auto_resume_persist_s: float = 0.3  # the reason to go has to last this long: one odd radar point must not start the truck
    auto_resume_lead_max_d_m: float = 30.0  # a lead beyond this only counts if it was seen closer during the stop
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

    def leaves_lead_to_acc(self, v_ego_ms: float) -> bool:
        return v_ego_ms * MS_TO_MPH >= self.lead_prebrake_max_v_mph

    def limit_offset_for(self, limit_mph: int) -> int:
        """Auto Speed's offset for a posted limit."""
        if self.autospeed_road_offsets_mph is None:
            return self.autospeed_limit_offset_mph
        return self.autospeed_road_offsets_mph[int(limit_mph >= AUTOSPEED_HIGHWAY_LIMIT_MPH)]


AICBM_TRANSPORTS: dict[int, str] = {
    0: "slcan",  # Hardware (USB CAN) — road-tested on 2025 Maverick
    1: "panda",  # Software (Panda) — default: needs no adapter. One low-speed drive
}

# sunnylink presets (int enum -> dict of DaemonConfig overrides). Every preset preserves safety invariants.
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


def in_range(val: Any, lo: int, hi: int) -> int | None:
    return val if isinstance(val, int) and lo <= val <= hi else None


def resolve_gap_bars(profile: Any, bands: tuple[Any, ...]) -> tuple[int, tuple[int, int, int]] | None:
    """(profile index, bars) for a valid AicbmGapProfile, else None. A bad Custom row falls back to its default bar."""
    idx = in_range(profile, 0, AICBM_GAP_CUSTOM)
    if idx is None:
        return None
    if idx != AICBM_GAP_CUSTOM:
        return idx, AICBM_GAP_PROFILES[idx]
    city, suburban, highway = (
        in_range(bar, 1, 4) or dflt for bar, dflt in zip(bands, DaemonConfig.gap_band_bars, strict=False)
    )
    return idx, (city, suburban, highway)


def apply_aicbm_preset(cfg: DaemonConfig, param_key: str, idx: int) -> str | None:
    """Apply an A-ICBM preset param to `cfg`. Returns a log label if valid, else None."""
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
    "lead_prebrake_max_v_mph": (int, 30, 99),
    "lead_prebrake_moving_max_v_mph": (int, 15, 99),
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
