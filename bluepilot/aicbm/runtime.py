"""Whether A-ICBM may press at all, and following its settings while it runs."""
from __future__ import annotations

from typing import Any

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from bluepilot.aicbm.availability import AICBM_ENABLED_PARAM, aicbm_available
from bluepilot.aicbm.car_data import VehicleSnapshot
from bluepilot.aicbm.config import (
    AICBM_ADVANCED_PARAM,
    AICBM_CURVE_FEEL_PARAM,
    AICBM_DEBUG_PARAM,
    AICBM_GAP_BAND_PARAMS,
    AICBM_GAP_CUSTOM,
    AICBM_GAP_PROFILE_PARAM,
    AICBM_GAP_RAIN_MAX,
    AICBM_GAP_RAIN_PARAM,
    AICBM_OFFSET_MODE_PARAM,
    AICBM_OFFSET_PARAM,
    AICBM_OFFSET_ROAD_PARAMS,
    AICBM_PREBRAKE_FEEL_PARAM,
    AICBM_TRANSPORT_PARAM,
    AICBM_TRANSPORTS,
    AUTOSPEED_OFFSET_MAX,
    AUTOSPEED_OFFSET_MIN,
    MS_TO_MPH,
    DaemonConfig,
    apply_aicbm_preset,
    in_range,
    resolve_gap_bars,
)
from bluepilot.aicbm.follow_gap import DynamicGapController
from bluepilot.aicbm.scheduler import ActionCommand, PressScheduler

OP_ENABLED_PARAM = "OpenpilotEnabledToggle"
CAR_PARAMS_PARAM = "CarParams"  # written at every car start, cleared at the next one
DASHCAM_POLL_S = 1.0
AICBM_PARAMS_POLL_S = 1.0

# feature -> its switch in DaemonConfig, and its param. The curve slowdowns have no param of their own: they follow
# sunnypilot's SmartCruiseControlVision and SmartCruiseControlMap.
FEATURE_SWITCHES: dict[str, str] = {
    "leadPrebrake": "enable_lead_prebrake",
    "antiSurge": "enable_antisurge",
    "dynamicGap": "enable_dynamic_gap",
    "autoResume": "enable_auto_resume",
    "savedRestore": "enable_saved_restore",
    "autospeed": "enable_autospeed",
    "autospeedModel": "enable_autospeed_model",
}
AICBM_FEATURE_PARAMS: dict[str, str] = {
    "leadPrebrake": "AicbmLeadPrebrake",
    "antiSurge": "AicbmAntiSurge",
    "dynamicGap": "AicbmDynamicGap",
    "autoResume": "AicbmAutoResume",
    "savedRestore": "AicbmSavedRestore",
    "autospeed": "AicbmAutospeed",
    "autospeedModel": "AicbmAutospeedModel",
}


class DashcamLock:
    """Obeys BluePilot's 'enable sunnypilot' switch (OpenpilotEnabledToggle).

    While it is off, the daemon sends nothing at all. Changes take effect only with
    cruise off or at a standstill so toggling mid-drive never drops state abruptly.
    """

    def __init__(
        self,
        scheduler: PressScheduler,
        gap_ctrl: DynamicGapController | None = None,
        params: Any = None,
    ):
        self.scheduler = scheduler
        self.gap_ctrl = gap_ctrl
        self.params = params
        self.op_switch_on = self._read_op_switch(False)  # can't tell at the start: send nothing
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
        if self.params is None:
            return True
        try:
            return bool(self.params.get(OP_ENABLED_PARAM, return_default=True))
        except Exception:
            return default

    def poll(self, snap: VehicleSnapshot) -> list[dict[str, Any]]:
        if snap.now < self._next_poll_t or self.params is None:
            return []
        self._next_poll_t = snap.now + DASHCAM_POLL_S
        try:
            self.op_switch_on = self._read_op_switch(self.op_switch_on)
            want_dashcam = not self.op_switch_on
            if want_dashcam == self.dashcam or not self.can_apply(snap):
                return []
            self.dashcam = want_dashcam
            self.scheduler.reset()
            self.scheduler.memory.forget("dashcam")
            if self.gap_ctrl is not None:
                self.gap_ctrl.reset()
            return [{
                "event": "dashcam", "on": self.dashcam, "cruise": snap.cruise_enabled,
                "standstill": snap.standstill, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
            }]
        except Exception:
            self.errors += 1
            return []


class CarGate:
    """Presses only on a Ford that runs its own ACC (availability.py), from the CarParams this car start wrote.

    The settings hide A-ICBM on other cars and under openpilot longitudinal, but AicbmEnabled can still be on there. No or
    unreadable CarParams counts as no. Manager checks the same, but from the CarParams of the last car start for a moment.
    """

    def __init__(self, params: Any):
        self.params = params
        self._raw: bytes | None = None
        self._next_poll_t = -1e9
        self.ok = False

    def poll(self, now: float) -> bool:
        """Look again at most once per AICBM_PARAMS_POLL_S. True when `ok` changed. Never raises."""
        if now < self._next_poll_t:
            return False
        self._next_poll_t = now + AICBM_PARAMS_POLL_S
        was = self.ok
        try:
            raw = self.params.get(CAR_PARAMS_PARAM) if self.params is not None else None
            if raw == self._raw:
                return False
            self._raw = raw
            CP = messaging.log_from_bytes(raw, car.CarParams) if raw else None
            self.ok = CP is not None and aicbm_available(CP, CP.openpilotLongitudinalControl)
        except Exception:
            self.ok = False
        return self.ok != was


def read_transport_param(params: Any) -> str:
    """'slcan' (USB CAN adapter) or 'panda'. Panda also needs Show Advanced Controls: it is untested on the road."""
    choice = AICBM_TRANSPORTS.get(params.get(AICBM_TRANSPORT_PARAM, return_default=True), "slcan")
    return choice if choice != "panda" or params.get_bool(AICBM_ADVANCED_PARAM) else "slcan"


class AicbmParamsSync:
    """Keeps A-ICBM's running config in step with its Params.

    - Loads them at start and looks again once per AICBM_PARAMS_POLL_S. A missing or unreadable value is its default from
      params_keys.h; an out-of-range one keeps what was running.
    - Turning a feature off applies at once; turning one on waits for cruise off or a standstill (Auto Speed doesn't).
    """

    def __init__(self, cfg: DaemonConfig, params: Any = None, initial_debug: bool = False):
        self.cfg = cfg
        self.params = params
        self.enabled: bool = params is None
        self.waiting_enable: bool = False
        self._cli_debug: bool = bool(initial_debug)
        self._param_debug: bool = False
        self.pending_features: dict[str, bool] = {}
        self.transport_restart_requested: bool = False
        self._startup_transport: str | None = None
        self._last: dict[str, Any] = {}
        self._next_poll_t = -1e9
        self._first_poll_t: float | None = None
        self.errors = 0

    @property
    def debug(self) -> bool:
        return self._cli_debug or self._param_debug

    def _changed(self, *keys: str) -> tuple[Any, ...] | None:
        """The values of `keys` if any differs from the last look, else None. A failed read is no change."""
        try:
            vals = tuple(self.params.get(k, return_default=True) for k in keys)
        except Exception:
            self.errors += 1
            return None
        if all(k in self._last and self._last[k] == v for k, v in zip(keys, vals, strict=True)):
            return None
        self._last.update(zip(keys, vals, strict=True))
        return vals

    def load_initial(self, wait_to_enable: bool = False) -> list[str]:
        """Load every setting into cfg. Returns what was applied, for the log. `wait_to_enable`: this may be the driver
        turning A-ICBM on in the middle of a drive, so it waits for cruise off or a standstill like any other turn-on."""
        if self.params is None:
            return []
        on = self._changed(AICBM_ENABLED_PARAM) == (True,)
        self.enabled, self.waiting_enable = on and not wait_to_enable, on and wait_to_enable
        applied = [f"enabled={self.enabled}" + (" (waiting)" if self.waiting_enable else "")]
        for feat_name, pkey in AICBM_FEATURE_PARAMS.items():
            val = self._changed(pkey)
            if val is not None:
                setattr(self.cfg, FEATURE_SWITCHES[feat_name], bool(val[0]))
                applied.append(f"{feat_name}={bool(val[0])}")
        applied += self._sync_offsets() + self._sync_debug() + self._sync_gap() + self._sync_feels()
        self._startup_transport = read_transport_param(self.params)
        return applied

    def _sync_offsets(self) -> list[str]:
        applied: list[str] = []
        off = self._changed(AICBM_OFFSET_PARAM)
        if off is not None and in_range(off[0], AUTOSPEED_OFFSET_MIN, AUTOSPEED_OFFSET_MAX) is not None:
            self.cfg.autospeed_limit_offset_mph = off[0]
            applied.append(f"offset={off[0]:+d}")
        road = self._changed(AICBM_OFFSET_MODE_PARAM, *AICBM_OFFSET_ROAD_PARAMS)
        if road is not None:
            offsets = None
            if road[0] == 1:
                street, highway = (in_range(v, AUTOSPEED_OFFSET_MIN, AUTOSPEED_OFFSET_MAX) for v in road[1:])
                offsets = (3 if street is None else street, 5 if highway is None else highway)
            if offsets != self.cfg.autospeed_road_offsets_mph:
                self.cfg.autospeed_road_offsets_mph = offsets
                applied.append("offset=one" if offsets is None else f"offset={offsets[0]:+d}/{offsets[1]:+d}(street/highway)")
        return applied

    def _sync_debug(self) -> list[str]:
        was, val = self.debug, self._changed(AICBM_DEBUG_PARAM)
        if val is not None:
            self._param_debug = bool(val[0])
        return [f"debug={self.debug}"] if self.debug != was else []

    def _sync_gap(self) -> list[str]:
        """Gap settings that changed. Unchanged ones never undo a tuning-file override."""
        applied: list[str] = []
        was_custom = self._last.get(AICBM_GAP_PROFILE_PARAM) == AICBM_GAP_CUSTOM
        profile, bands = self._changed(AICBM_GAP_PROFILE_PARAM), self._changed(*AICBM_GAP_BAND_PARAMS)
        if profile is not None or (bands is not None and was_custom):
            resolved = resolve_gap_bars(self._last.get(AICBM_GAP_PROFILE_PARAM), tuple(self._last.get(k) for k in AICBM_GAP_BAND_PARAMS))
            if resolved is not None:
                idx, bars = resolved
                self.cfg.gap_band_bars = bars
                applied.append(f"gapProfile={idx}({bars[0]}/{bars[1]}/{bars[2]})")
        rain = self._changed(AICBM_GAP_RAIN_PARAM)
        if rain is not None and in_range(rain[0], 0, AICBM_GAP_RAIN_MAX) is not None:
            self.cfg.gap_rain_extra_bars = rain[0]
            applied.append(f"gapRain=+{rain[0]}")
        return applied

    def _sync_feels(self) -> list[str]:
        applied: list[str] = []
        for pkey in (AICBM_PREBRAKE_FEEL_PARAM, AICBM_CURVE_FEEL_PARAM):
            val = self._changed(pkey)
            label = apply_aicbm_preset(self.cfg, pkey, val[0]) if val is not None else None
            if label is not None:
                applied.append(label)
        return applied

    def _set_enabled(self, on: bool, snap: VehicleSnapshot, runtime: Runtime) -> dict[str, Any]:
        self.enabled, self.waiting_enable = on, False
        runtime.start_fresh("aicbm_disabled" if not on else None)
        return {
            "event": "aicbm_enabled", "on": on, "cruise": snap.cruise_enabled,
            "standstill": snap.standstill, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
        }

    def poll(self, snap: VehicleSnapshot, runtime: Runtime) -> list[dict[str, Any]]:
        """Apply what changed in the settings, at most once per AICBM_PARAMS_POLL_S. Never raises."""
        if self.params is None or snap.now < self._next_poll_t:
            return []
        self._next_poll_t = snap.now + AICBM_PARAMS_POLL_S
        if self._first_poll_t is None:
            self._first_poll_t = snap.now
        # Right after a start "cruise off" can mean "nothing heard yet". While parked nothing ever comes.
        know_cruise = snap.car_data_valid or snap.now - self._first_poll_t >= 2.0
        events: list[dict[str, Any]] = []
        applied: list[str] = []
        try:
            want = self._changed(AICBM_ENABLED_PARAM)
            if want is not None:
                self.waiting_enable = bool(want[0]) and not self.enabled
                if not want[0] and self.enabled:
                    events.append(self._set_enabled(False, snap, runtime))
            if self.waiting_enable and know_cruise and runtime.can_enable(snap):
                events.append(self._set_enabled(True, snap, runtime))

            for feat_name, pkey in AICBM_FEATURE_PARAMS.items():
                val, attr = self._changed(pkey), FEATURE_SWITCHES[feat_name]
                if val is None:
                    continue
                self.pending_features.pop(feat_name, None)
                if val[0] and not getattr(self.cfg, attr):
                    self.pending_features[feat_name] = True
                elif not val[0] and getattr(self.cfg, attr):
                    runtime.feature_off(feat_name, snap)
                    applied.append(f"{feat_name}:off")
            for feat_name in list(self.pending_features):
                attr = FEATURE_SWITCHES[feat_name]
                if feat_name == "autospeed" or runtime.can_enable(snap):
                    self.pending_features.pop(feat_name)
                    if not getattr(self.cfg, attr):
                        runtime.feature_reset(feat_name)
                        setattr(self.cfg, attr, True)
                        applied.append(f"{feat_name}:on")

            offsets = self._sync_offsets()
            if offsets:
                runtime.scheduler.arbitrator.auto_speed.forget_limit()
            gap = self._sync_gap()
            if gap and runtime.gap_ctrl is not None:
                runtime.gap_ctrl.start_over()
            applied += offsets + self._sync_debug() + gap + self._sync_feels()

            # The other transport needs a fresh start of the daemon: wait until that can't drop a press or a hold
            if read_transport_param(self.params) != self._startup_transport and runtime.can_enable(snap):
                self.transport_restart_requested = True
                applied.append("transport:restart")

            if applied:
                events.append({
                    "event": "aicbm_params", "applied": applied,
                    "pending": sorted(self.pending_features),
                    "features": {name: bool(getattr(self.cfg, attr)) for name, attr in FEATURE_SWITCHES.items()},
                })
        except Exception:
            self.errors += 1
        return events


class Runtime:
    """The scheduler behind every reason to stay quiet: sunnypilot switched off, A-ICBM off, or a car it isn't for."""

    def __init__(
        self,
        cfg: DaemonConfig,
        scheduler: PressScheduler,
        gap_ctrl: DynamicGapController | None = None,
        dashcam_lock: DashcamLock | None = None,
        params_sync: AicbmParamsSync | None = None,
        car_gate: CarGate | None = None,
    ):
        self.cfg = cfg
        self.scheduler = scheduler
        self.gap_ctrl = gap_ctrl
        self.dashcam_lock = dashcam_lock if dashcam_lock is not None else DashcamLock(scheduler, gap_ctrl, None)
        self.params_sync = params_sync
        self.car_gate = car_gate

    @staticmethod
    def can_enable(snap: VehicleSnapshot) -> bool:
        """Turning something on waits for cruise off or a standstill."""
        return (not snap.cruise_enabled) or snap.standstill

    @property
    def quiet_reason(self) -> str | None:
        """Why nothing may be sent, or None."""
        if self.dashcam_lock.dashcam:
            return "dashcam"
        if self.params_sync is not None and not self.params_sync.enabled:
            return "aicbm_disabled"
        if self.car_gate is not None and not self.car_gate.ok:
            return "car_not_supported"
        return None

    def start_fresh(self, forget: str | None = None) -> None:
        """Nothing carries over. `forget`: drop the speed remembered over a brake too, for this reason."""
        self.scheduler.reset()
        if forget is not None:
            self.scheduler.memory.forget(forget)
        if self.gap_ctrl is not None:
            self.gap_ctrl.reset()

    def feature_reset(self, name: str) -> None:
        arbitrator = self.scheduler.arbitrator
        feature = {"leadPrebrake": arbitrator.prebrake, "antiSurge": arbitrator.anti_surge, "autospeed": arbitrator.auto_speed}.get(name)
        if feature is not None:
            feature.reset()

    def feature_off(self, name: str, snap: VehicleSnapshot) -> None:
        setattr(self.cfg, FEATURE_SWITCHES[name], False)
        self.feature_reset(name)
        self.scheduler.feature_off(name, snap)
        if name == "savedRestore":
            self.scheduler.memory.forget("feature_off")
        elif name == "autoResume":
            self.scheduler.auto_resume.reset()
        elif name == "dynamicGap" and self.gap_ctrl is not None:
            self.gap_ctrl.reset()

    def poll(self, snap: VehicleSnapshot) -> list[dict[str, Any]]:
        """Look at the car and the settings again. Returns what changed, for the log. Never raises."""
        events: list[dict[str, Any]] = []
        if self.car_gate is not None and self.car_gate.poll(snap.now):
            self.start_fresh("car_changed")
            events.append({"event": "car", "ok": self.car_gate.ok})
        events += self.dashcam_lock.poll(snap)
        if self.params_sync is not None:
            events += self.params_sync.poll(snap, self)
        return events

    def step(self, snap: VehicleSnapshot) -> ActionCommand:
        reason = self.quiet_reason
        if reason is None:
            return self.scheduler.step(snap)
        self.scheduler.idle()
        return ActionCommand(
            button=None, reason=reason, target_mph=snap.cluster_mph,
            saved_mph=self.scheduler.v_cruise_saved_mph or snap.cluster_mph,
        )
