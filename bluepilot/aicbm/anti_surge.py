"""No surge when the road opens up: on a lane change, or when the car ahead leaves, the set speed ramps back from the current speed."""
from __future__ import annotations

import math

from bluepilot.aicbm.car_data import VehicleSnapshot
from bluepilot.aicbm.config import MS_TO_MPH, DaemonConfig


class AntiSurge:
    def __init__(self, cfg: DaemonConfig):
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self._active = False
        self._cap_mph = 255.0
        self._last_step_t = 0.0
        self._saved_mph = 0
        self._trigger = ""
        self._prev_lead_d_m = 0.0
        self._limit_ref_t = -1e9
        self._lead_left_since: float | None = None

    @staticmethod
    def _cap_for(v_mph: float) -> float:
        """Anti-surge set-speed cap: +0.5..+1.5 mph above v_ego (centered at +1 mph).

        Ford ACC cruises ~0.5-1 mph below its cluster set speed. Capping right at ceil(v - 0.1)
        caused ACC to back off on lane changes, which then tripped the blinker live-cap ratchet
        down another 1-2 mph (e.g. route 0000003c t=15350s: 71.1 -> 71 -> 70 -> 69.1 mph).
        Using floor(v + 0.5) + 1 keeps the cap at 71 when doing 70.0, holding speed without drag.
        """
        return float(math.floor(v_mph + 0.5) + 1)

    def _rate_mph_s(self, saved_mph: int) -> float:
        """Ramp-back rate: 3 mph/s at <= 45 mph saved, +0.04 mph/s per mph above, capped at 4 mph/s."""
        base = self.cfg.antisurge_ramp_base_mph_s
        rate = base + max(0.0, float(saved_mph) - self.cfg.antisurge_ramp_ref_mph) * self.cfg.antisurge_ramp_slope_mph_s_per_mph
        return min(rate, self.cfg.antisurge_ramp_max_mph_s)

    def update(self, snap: VehicleSnapshot, saved_mph: int) -> tuple[int, str, str] | None:
        if not self.cfg.enable_antisurge:
            return None
        v_ego_mph = snap.v_ego_ms * MS_TO_MPH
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
            if not self._active:
                self._active = True
                self._cap_mph = max(self.cfg.floor_mph, self._cap_for(v_ego_mph))
                self._last_step_t = snap.now
                self._saved_mph = saved_mph
                self._trigger = "blinker" if signal_cap else "lead_left"
        if self._active and saved_mph != self._saved_mph:
            self._active = False

        if self._active:
            catching = (
                snap.lead_status
                and snap.lead_d_rel_m < self.cfg.lead_follow_cap_max_d_m
                and self._cap_mph
                >= max(0.0, snap.lead_v_ms) * MS_TO_MPH + self.cfg.lead_follow_cap_margin_mph
            )
            if blinker:
                self._last_step_t = snap.now
                # Traffic can keep slowing while the signal is on: keep the cap at current speed.
                live_cap = max(self.cfg.floor_mph, self._cap_for(v_ego_mph))
                if live_cap < self._cap_mph:
                    self._cap_mph = live_cap
            elif catching:
                self._last_step_t = snap.now
            elif self._cap_mph > snap.cluster_mph:
                pass  # wait for the cluster ACK; the step timer keeps running so the rate stays honest
            elif (snap.now - self._last_step_t) >= (1.0 / self._rate_mph_s(saved_mph)):
                self._cap_mph += 1.0
                self._last_step_t = snap.now
            cap_int = int(self._cap_mph)
            if cap_int >= saved_mph:
                self._active = False
            else:
                return max(self.cfg.floor_mph, cap_int), "antiSurge", f"ramp={cap_int}mph trg={self._trigger}"
        return None
