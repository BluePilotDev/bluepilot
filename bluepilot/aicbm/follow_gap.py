"""The follow gap: a bar for the road, more in rain, and less for a moment when a car cuts in at the same speed."""
from __future__ import annotations

import collections
from typing import Any

from bluepilot.aicbm.car_data import VehicleSnapshot
from bluepilot.aicbm.config import MS_TO_MPH, DaemonConfig, validate_gap_bands
from bluepilot.aicbm.scheduler import ActionCommand

# Verified in ford_lincoln_base_pt.dbc BO_ 131 Steering_Data_FD1 (WiprFront_D_Stat, byte 0 bits 3..0 [C][V]):
# 4=MAN_INT_ON, 5=MAN_LOW, 6=MAN_HIGH, 9=AUTO_LOW, 10=AUTO_HIGH (ignores 0..3 off, 7 mist, 8 wash, 15 nodata)
ACTIVE_RAIN_WIPER_STATES = frozenset({4, 5, 6, 9, 10})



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
        self._offered: tuple[int, int] = (0, 0)

    def reset(self) -> None:
        self.speed_band = None
        self.desired_bar = None
        self._pending_band = None
        self._pending_band_since = None
        self._cutin_until = -1e9
        self._cutin_since = None
        self._lead_d_hist.clear()
        self._driver_pause_until = -1e9
        self.start_over()
        self._below_gap_floor = False

    def start_over(self) -> None:
        """Forget a change that is under way, as after a changed setting."""
        self._active_target_bar = None
        self._presses_in_transition = 0

    def on_physical_gap(self, now: float) -> None:
        """Pause automatic gap changes after a physical steering-wheel gap press."""
        self._driver_pause_until = max(self._driver_pause_until, now + self.cfg.gap_driver_yield_s)
        self.start_over()

    def sent(self, _cmd: ActionCommand, now: float) -> None:
        """The press step() asked for went out."""
        self._active_target_bar, self._presses_in_transition = self._offered
        self._last_press_t = now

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

        if not snap.cruise_enabled or not snap.op_engaged:
            self.reset()
            return None

        if not snap.car_data_valid:
            return None

        if snap.brake_pressed or snap.gas_pressed or snap.standstill:
            self.start_over()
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
            self.start_over()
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
            self.start_over()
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

        target_bar, presses = self._active_target_bar, self._presses_in_transition
        if target_bar != desired:
            if not cutin_active and snap.now < self._next_change_allowed_t:
                return None
            if target_bar is None:
                presses = 0
            target_bar = desired

        if presses >= self.cfg.gap_max_presses_per_change:
            self.start_over()
            self._fail_cooldown_until = snap.now + self.cfg.gap_fail_cooldown_s
            return None

        if (snap.now - self._last_press_t) < self.cfg.gap_press_interval_s:
            self._active_target_bar, self._presses_in_transition = target_bar, presses
            return None

        self._offered = (target_bar, presses + 1)
        rain_boost = rain_active and self.cfg.gap_rain_extra_bars > 0
        why = "cutin_drop" if cutin_active else ("rain_boost" if rain_boost else f"band_{band}_bar_{band_bar}")
        return ActionCommand(
            button="gap_toggle",
            reason=f"gap_{snap.gap_bars}_to_{desired}:{why}",
            target_mph=snap.cluster_mph,
            saved_mph=snap.cluster_mph,
            source="dynamicGap",
        )
