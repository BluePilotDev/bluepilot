"""Auto Speed: the posted limit plus the driver's offset as cruise speed, and slowing for the road the driving model sees."""
from __future__ import annotations

from bluepilot.aicbm.car_data import VehicleSnapshot
from bluepilot.aicbm.config import CRUISE_MPH_MAX, MS_TO_MPH, V_UNSET_MS, DaemonConfig


class AutoSpeed:
    def __init__(self, cfg: DaemonConfig):
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self._reset_model()
        self.forget_limit()

    def _reset_model(self) -> None:
        self.active = False
        self.driver_floor_mph: int | None = None  # the driver sped up during a slowdown: no lower than this
        self._ema_mph: float | None = None
        self._last_t = -1e9
        self._hold_mph: int | None = None
        self._up_since: float | None = None

    def forget_limit(self) -> None:
        """Take up the posted limit again, as after a changed offset."""
        self._limit_applied_mph: int | None = None
        self._limit_next_mph: int | None = None
        self._limit_next_since = 0.0

    def driver_sped_up(self, floor_mph: int, now: float | None = None) -> None:
        self.driver_floor_mph = max(self.driver_floor_mph or 0, floor_mph)
        if now is not None:
            self._last_t = now

    def new_limit_speed(self, snap: VehicleSnapshot) -> int | None:
        """The cruise speed for a new posted limit or offset, once. In between, the driver's own changes stand."""
        if not (self.cfg.enable_autospeed and snap.speed_limit_valid and snap.speed_limit_mph > 0):
            self._limit_next_mph = None
            return None
        target = max(self.cfg.floor_mph, min(CRUISE_MPH_MAX, snap.speed_limit_mph + self.cfg.limit_offset_for(snap.speed_limit_mph)))
        if target == self._limit_applied_mph:
            self._limit_next_mph = None
            return None
        if self._limit_applied_mph is not None:  # a changed limit has to last
            if self._limit_next_mph != target:
                self._limit_next_mph, self._limit_next_since = target, snap.now
                return None
            if (snap.now - self._limit_next_since) < self.cfg.autospeed_limit_persist_s:
                return None
        self._limit_applied_mph, self._limit_next_mph, self.driver_floor_mph = target, None, None
        return target

    def update(self, snap: VehicleSnapshot, saved_mph: int) -> tuple[int, str, str] | None:
        v_ego_mph = snap.v_ego_ms * MS_TO_MPH
        lead_inhibit = (
            snap.lead_status
            and 0.5 < snap.lead_d_rel_m < self.cfg.autospeed_lead_inhibit_d_m
        )
        if self.cfg.enable_autospeed and lead_inhibit:
            # Stock Ford ACC + leadPrebrake own lead-car following: release cleanly so we never
            # drag Ford's set speed down behind a lead or pin pull-away acceleration.
            self._reset_model()
            self._ema_mph = float(saved_mph)
            self._last_t = snap.now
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
            if self._ema_mph is None or (snap.now - self._last_t) > 5.0:
                self._reset_model()
                self._ema_mph = float(saved_mph)
            else:
                dt = min(max(snap.now - self._last_t, 0.0), 0.5)
                if raw_down_mph < self._ema_mph:
                    raw_for_ema = raw_down_mph
                    tau = self.cfg.autospeed_tau_down_s
                elif raw_up_mph > self._ema_mph:
                    raw_for_ema = raw_up_mph
                    tau = self.cfg.autospeed_tau_up_s
                else:
                    raw_for_ema = self._ema_mph
                    tau = self.cfg.autospeed_tau_up_s
                alpha = dt / (tau + dt) if (tau + dt) > 0.0 else 1.0
                self._ema_mph += alpha * (raw_for_ema - self._ema_mph)
            self._last_t = snap.now
            ema = self._ema_mph

            if not self.active:
                min_drop = max(self.cfg.autospeed_entry_min_drop_mph, saved_mph * self.cfg.autospeed_entry_drop_frac)
                decel_thresh = (
                    self.cfg.autospeed_entry_decel_high
                    if saved_mph >= self.cfg.autospeed_high_speed_mph
                    else self.cfg.autospeed_entry_decel_low
                )
                if ema <= (saved_mph - min_drop) and (snap.model_desired_accel <= decel_thresh or snap.model_should_stop):
                    self.active = True
                    self._hold_mph = max(self.cfg.floor_mph, int(round(ema)))
                    self._up_since = None
                    self.driver_floor_mph = None
            else:
                assert self._hold_mph is not None
                fast_release = (
                    (not snap.model_should_stop)
                    and snap.model_desired_accel >= self.cfg.autospeed_release_accel_ms2
                    and (
                        raw_up_mph >= saved_mph - 2.0
                        or raw_up_mph >= self._hold_mph + 5.0
                        or v_ego_mph < 20.0
                    )
                )
                at_floor_tail = (
                    raw_down_mph <= self.cfg.floor_mph
                    and ema <= (self.cfg.floor_mph + 0.6)
                    and self._hold_mph > self.cfg.floor_mph
                )
                if fast_release:
                    self.active = False
                    self._hold_mph = None
                    self._up_since = None
                    self.driver_floor_mph = None
                    self._ema_mph = float(saved_mph)
                elif ema <= (self._hold_mph - self.cfg.autospeed_down_hyst_mph) or at_floor_tail:
                    self._hold_mph = (
                        self.cfg.floor_mph if at_floor_tail else max(self.cfg.floor_mph, int(round(ema)))
                    )
                    self._up_since = None
                elif ema >= (self._hold_mph + self.cfg.autospeed_up_hyst_mph):
                    if self._up_since is None:
                        self._up_since = snap.now
                    elif (snap.now - self._up_since) >= self.cfg.autospeed_up_dwell_s:
                        self._hold_mph = min(saved_mph, int(round(ema)))
                        self._up_since = None
                        if self._hold_mph >= saved_mph - 1:
                            self.active = False
                            self._hold_mph = None
                            self.driver_floor_mph = None
                else:
                    self._up_since = None

            if self.active and self._hold_mph is not None:
                tgt = self._hold_mph
                if self.driver_floor_mph is not None and not snap.model_should_stop:
                    tgt = max(tgt, self.driver_floor_mph)
                if tgt >= saved_mph:
                    self.active = False
                    self._hold_mph = None
                    self.driver_floor_mph = None
                else:
                    return max(self.cfg.floor_mph, tgt), "autospeed", f"ema={ema:.0f}mph{' stop' if snap.model_should_stop else ''}"
        else:
            self._reset_model()
        return None
