"""Slowing early for a slower car ahead. Only for real slowdowns and stops: steady following is stock ACC's job,
and so is a car that is still moving along above 35 mph, and every car ahead on the highway. In between it fades out:
the faster we go, the less it may slow us (DaemonConfig.lead_prebrake_*)."""
from __future__ import annotations

import dataclasses
import itertools
import math
from typing import Any

from bluepilot.aicbm.car_data import VehicleSnapshot
from bluepilot.aicbm.config import MPH_TO_MS, MS_TO_MPH, DaemonConfig


@dataclasses.dataclass
class LeadView:
    """The car ahead as pre-braking sees it. The scheduler uses it too, to decide when speeding up can wait."""
    v_proj_ms: float = 0.0
    v_rel_ms: float = 0.0
    ttc_s: float = 0.0
    pulling_away: bool = False
    probe: dict[str, Any] | None = None  # for the log: a closing car, also when the time gate holds pre-braking back


class LeadPrebrake:
    def __init__(self, cfg: DaemonConfig):
        self.cfg = cfg
        self.lead = LeadView()
        self.reset()

    def reset(self) -> None:
        self._start_t: float | None = None
        self._target_mph: float | None = None
        self._target_t = -1e9
        self._below_mph = 0.0
        self._accel_ms2 = 0.0
        self._accel_t = -1e9
        self._prev_d_m = 255.0
        self._prev_v_ms = 0.0
        self._prev_track_id = -1

    def _update_accel(self, snap: VehicleSnapshot) -> float:
        """Asymmetric EMA on radar lead acceleration with instant reset on track swap / cut-in."""
        if (not snap.lead_status) or not (0.5 < snap.lead_d_rel_m < self.cfg.lead_prebrake_max_d_m):
            self._accel_ms2 = 0.0
            self._accel_t = snap.now
            self._prev_d_m = 255.0
            self._prev_v_ms = 0.0
            self._prev_track_id = -1
            return 0.0
        a_raw = snap.lead_a_ms2 if math.isfinite(snap.lead_a_ms2) else 0.0
        v_lc = max(0.0, snap.lead_v_ms)
        dt = snap.now - self._accel_t
        track_changed = (
            snap.lead_track_id >= 0
            and self._prev_track_id >= 0
            and snap.lead_track_id != self._prev_track_id
        )
        d_jumped = abs(snap.lead_d_rel_m - self._prev_d_m) > self.cfg.lead_accel_track_d_jump_m
        v_dropped = (self._prev_v_ms - v_lc) > self.cfg.lead_accel_track_v_drop_ms
        if dt <= 0.0 or dt > 1.0 or track_changed or d_jumped or v_dropped:
            # Conservative on new/swapped track: never carry prior positive accel onto a new lead.
            self._accel_ms2 = min(0.0, a_raw)
        else:
            tau = self.cfg.lead_accel_tau_up_s if a_raw > self._accel_ms2 else self.cfg.lead_accel_tau_down_s
            alpha = dt / (tau + dt) if (tau + dt) > 0.0 else 1.0
            self._accel_ms2 += alpha * (a_raw - self._accel_ms2)
        self._accel_t = snap.now
        self._prev_d_m = snap.lead_d_rel_m
        self._prev_v_ms = v_lc
        self._prev_track_id = snap.lead_track_id
        return self._accel_ms2

    def _glide(self, tgt: int, start_mph: int, a_req: float, now: float) -> int:
        """Rate-limit the pre-brake target so a gentle closure trims the set speed instead of taking a bite.

        Starting from start_mph (the current set speed), the presented target falls no faster than
        lead_prebrake_max_drop_mph_s scaled by max(1, a_req / lead_prebrake_a_req_thresh): at the threshold the set
        speed trims ~2.5 mph/s, and by a_req 1.9 it is back at the 5 mph/s press pace the old step to v_safe hit at
        once. The first tick always offers one press (start_mph - 1) so the ramp starts immediately.
        """
        if self._target_mph is None:
            self._target_mph = max(float(tgt), float(start_mph) - 1.0)
            self._target_t = now
            return int(self._target_mph)
        dt = min(max(now - self._target_t, 0.0), 0.5)
        self._target_t = now
        rate = self.cfg.lead_prebrake_max_drop_mph_s * max(1.0, a_req / max(self.cfg.lead_prebrake_a_req_thresh, 1e-6))
        if tgt >= self._target_mph:
            self._target_mph = float(tgt)
        else:
            self._target_mph = max(float(tgt), self._target_mph - rate * dt)
        return int(math.floor(self._target_mph))

    def _fade(self, tgt: int, v_ego_mph: float, dt: float) -> int:
        """Limit how far below our own speed the target goes, and how fast it gets there. It is measured from our speed,
        so it opens up by itself as the car slows."""
        fade = self.cfg.lead_prebrake_fade
        if not fade or v_ego_mph < fade[0][0]:
            self._below_mph = max(0.0, v_ego_mph - tgt)  # no limit here; if we speed up, the limit goes on from this
            return tgt
        below, rate = fade[-1][1:]
        for (v0, below0, rate0), (v1, below1, rate1) in itertools.pairwise(fade):
            if v_ego_mph < v1:
                x = (v_ego_mph - v0) / (v1 - v0)
                below, rate = below0 + x * (below1 - below0), rate0 + x * (rate1 - rate0)
                break
        self._below_mph = min(self._below_mph + rate * dt, below)
        return max(tgt, math.ceil(v_ego_mph - self._below_mph - 1e-6))

    def update(self, snap: VehicleSnapshot, saved_mph: int) -> tuple[int, str, str] | None:
        if self.cfg.leaves_lead_to_acc(snap.v_ego_ms):
            self.lead = LeadView()
            self.reset()
            return None
        self.lead = lead = LeadView(v_proj_ms=max(0.0, snap.lead_v_ms) if snap.lead_status else 0.0)
        press: tuple[int, str, str] | None = None
        v_ego_mph = snap.v_ego_ms * MS_TO_MPH
        a_lead_ema = self._update_accel(snap) if self.cfg.enable_lead_prebrake else 0.0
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
            lead.v_proj_ms = v_lead_eff
            lead.pulling_away = (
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
            lead.v_rel_ms = max(0.0, v_rel_closing)
            lead.ttc_s = ttc_s if ttc_s < 1e8 else 0.0
            ttc_ok = bool(lead.ttc_s) and lead.ttc_s <= self.cfg.lead_prebrake_max_ttc_s
            ours = (
                v_ego_mph < self.cfg.lead_prebrake_moving_max_v_mph
                or v_lead_clamped < self.cfg.lead_prebrake_slow_lead_frac * snap.v_ego_ms
            )
            closing_fast = closing_fast_raw and ttc_ok and ours
            close_slowing_lead = close_slowing_raw and ttc_ok and ours

            v_safe_sq = v_lead_eff * v_lead_eff + 2.0 * self.cfg.lead_prebrake_comfort_decel * max(0.0, stop_dist - 10.0)
            v_safe_mph = math.sqrt(max(0.0, v_safe_sq)) * MS_TO_MPH
            if close_slowing_raw:
                v_safe_mph = min(v_safe_mph, v_lead_mph)
            if (
                (closing_fast_raw or close_slowing_raw)
                and snap.v_ego_ms > self.cfg.floor_mph * MPH_TO_MS
                and v_safe_mph <= v_ego_mph + 1.0
            ):
                lead.probe = {
                    "d_m": round(snap.lead_d_rel_m, 1),
                    "a_req": round(a_req, 2),
                    "v_ego_mph": round(v_ego_mph, 1),
                    "v_lead_mph": round(v_lead_mph, 1),
                    "v_rel_ms": round(lead.v_rel_ms, 2),
                    "ttc_s": round(lead.ttc_s, 1) if lead.ttc_s else None,
                    "suppressed": "ttc_gate" if not ttc_ok else None if ours else "moving_car",
                }
            if snap.v_ego_ms > self.cfg.floor_mph * MPH_TO_MS and (closing_fast or close_slowing_lead):
                if self._start_t is None:
                    self._start_t = snap.now
                if (snap.now - self._start_t) >= self.cfg.lead_prebrake_persist_s:
                    lead_floor_mph = max(self.cfg.floor_mph, int(round(v_lead_mph)))
                    if v_safe_mph <= v_ego_mph + 1.0:
                        tgt = max(lead_floor_mph, int(math.floor(v_safe_mph)))
                        if tgt < saved_mph:
                            # An earlier slowdown can leave the set speed well below saved: ramping from saved
                            # would hold every Set- back until the ramp fell past the set speed.
                            start_mph = min(saved_mph, snap.cluster_mph) if snap.cluster_mph > 0 else saved_mph
                            dt = 0.0 if self._target_mph is None else min(max(snap.now - self._target_t, 0.0), 0.5)
                            tgt = self._fade(self._glide(tgt, start_mph, a_req, snap.now), v_ego_mph, dt)
                            if tgt < saved_mph:
                                press = (tgt, "leadPrebrake", f"d={snap.lead_d_rel_m:.0f}m a_req={a_req:.2f}")
            else:
                self._start_t = None
                self._target_mph = None
                self._below_mph = 0.0
        else:
            self._start_t = None
            self._target_mph = None
            self._below_mph = 0.0
        return press
