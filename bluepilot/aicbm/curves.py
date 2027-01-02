"""Slowing for curves, from the speeds sunnypilot's Smart Cruise Control publishes for them."""
from __future__ import annotations

import math

from bluepilot.aicbm.car_data import VehicleSnapshot
from bluepilot.aicbm.config import CURVE_A_LITTLE, CURVE_A_LOT, MS_TO_MPH, V_UNSET_MS, DaemonConfig

# From sunnypilot's SmartCruiseControlVision (test_vision_constants_match_sunnypilot keeps them equal)
SCC_V_MIN_MS = 20.0 / 3.6
SCC_V_HORIZON_S = 4.0
SCC_V_LAT_ACCEL_MAX = 2.0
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


class CurveSlowdown:
    """15 mph floor, 30% max drop cap, and a minimum drop that has to last before the first press."""

    def __init__(self, cfg: DaemonConfig):
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self._start_t: float | None = None
        self._last_seen_t = -1e9
        self._active = False

    def update(self, snap: VehicleSnapshot, saved_mph: int) -> tuple[int, str, str] | None:
        curve_min_mph = max(self.cfg.floor_mph, int(round(saved_mph * (1.0 - self.cfg.curve_max_drop_frac))))
        # Floor: no more than curve_below_current_mph below the current speed and, only if the
        # tuning file asks for it, no lower than the posted limit minus curve_below_limit_mph. 99 = off.
        curve_floor_mph = curve_min_mph
        if self.cfg.curve_below_limit_mph < 99 and snap.speed_limit_valid and snap.speed_limit_mph > 0:
            curve_floor_mph = max(curve_floor_mph, snap.speed_limit_mph - self.cfg.curve_below_limit_mph)
        if self.cfg.curve_below_current_mph < 99:
            curve_floor_mph = max(curve_floor_mph, int(round(snap.v_ego_ms * MS_TO_MPH - self.cfg.curve_below_current_mph)))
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
            if self._active:
                self._last_seen_t = snap.now
                return c_tgt, c_src, c_rsn
            elif drop_mph >= self.cfg.curve_min_drop_mph:
                if self._start_t is None:
                    self._start_t = snap.now
                self._last_seen_t = snap.now
                if (snap.now - self._start_t) >= self.cfg.curve_entry_persist_s:
                    self._active = True
                    return c_tgt, c_src, c_rsn
            elif (snap.now - self._last_seen_t) > self.cfg.curve_entry_gap_tol_s:
                self._start_t = None
        elif (snap.now - self._last_seen_t) > self.cfg.curve_entry_gap_tol_s:
            self._start_t = None
            self._active = False
        return None
