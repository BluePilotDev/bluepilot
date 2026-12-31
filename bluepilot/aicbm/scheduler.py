"""From a target speed to single button presses: pacing, counting what the truck confirmed, and giving way to the driver."""
from __future__ import annotations

import dataclasses
import math
from typing import Any

from bluepilot.aicbm.anti_surge import AntiSurge
from bluepilot.aicbm.auto_speed import AutoSpeed
from bluepilot.aicbm.car_data import VehicleSnapshot
from bluepilot.aicbm.config import MS_TO_MPH, DaemonConfig
from bluepilot.aicbm.curves import CurveSlowdown
from bluepilot.aicbm.lead_prebrake import LeadPrebrake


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


@dataclasses.dataclass
class ActionCommand:
    button: str | None  # "set_dec" | "set_inc" | "res" | "gap_toggle" | None
    dual_hold: bool = False
    reason: str = ""
    target_mph: int = 0
    saved_mph: int = 0
    source: str = "cruise"


class TargetArbitrator:
    """The lowest speed any feature asks for, no higher than the driver's saved speed."""

    def __init__(self, cfg: DaemonConfig):
        self.cfg = cfg
        self.curves = CurveSlowdown(cfg)
        self.prebrake = LeadPrebrake(cfg)
        self.anti_surge = AntiSurge(cfg)
        self.auto_speed = AutoSpeed(cfg)
        self.features = (self.curves, self.prebrake, self.anti_surge, self.auto_speed)

    def reset(self) -> None:
        for feature in self.features:
            feature.reset()

    def compute(self, snap: VehicleSnapshot, saved_mph: int) -> TargetDecision:
        asked = [feature.update(snap, saved_mph) for feature in self.features]
        mph, source, reason = min([(saved_mph, "cruise", "saved"), *(a for a in asked if a is not None)], key=lambda item: item[0])
        mph = max(self.cfg.floor_mph, min(saved_mph, mph))
        lead = self.prebrake.lead
        return TargetDecision(
            target_mph=mph,
            source=source,
            reduction_active=(source != "cruise" and mph < saved_mph),
            reason=reason,
            v_rel_ms=lead.v_rel_ms,
            ttc_s=lead.ttc_s,
            candidate=lead.probe,
            lead_pulling_away=lead.pulling_away,
            lead_v_proj_ms=lead.v_proj_ms,
        )


class PressQueue:
    """Presses in one direction the truck still owes a 1 mph change for: when each went out, oldest first."""

    def __init__(self) -> None:
        self.owed: list[float] = []
        # Dropped after a timeout. Their change may still come, and must not be mistaken for the driver's.
        self.late = 0

    def clear(self) -> None:
        self.owed.clear()
        self.late = 0


class AutoResume:
    """Resume from a standstill once the car ahead drives off, or openpilot asks for it."""

    def __init__(self, cfg: DaemonConfig):
        self.cfg = cfg
        self.last_sent_t = -1e9
        self.reset()

    def reset(self) -> None:
        self._stopped_since: float | None = None
        self._closest_lead_d_m: float | None = None
        self.go_since: float | None = None

    def update(self, snap: VehicleSnapshot, yield_until: float) -> str | None:
        """Why to press Resume now, or None."""
        cfg = self.cfg
        if not cfg.enable_auto_resume:
            return None
        if not snap.standstill:
            self.reset()
            return None
        if self._stopped_since is None:
            self._stopped_since = snap.now
        lead_near = snap.lead_status and snap.lead_d_rel_m < cfg.auto_resume_lead_max_d_m
        if lead_near:
            closest = self._closest_lead_d_m
            self._closest_lead_d_m = snap.lead_d_rel_m if closest is None else min(closest, snap.lead_d_rel_m)

        held = snap.cruise_standstill or (snap.now - self._stopped_since) >= cfg.auto_resume_standstill_s
        lead_left = (
            snap.lead_status
            and self._closest_lead_d_m is not None
            and (snap.lead_d_rel_m - self._closest_lead_d_m) >= cfg.auto_resume_lead_d_open_m
            and snap.lead_v_ms >= 0.3
        )
        lead_moving = lead_left or (lead_near and snap.lead_v_ms >= cfg.auto_resume_lead_v_ms)
        if not snap.radar_ok or not (snap.cc_resume or (held and lead_moving)):
            self.go_since = None
            return None
        if self.go_since is None:
            self.go_since = snap.now
        if (
            (snap.now - self.go_since) < cfg.auto_resume_persist_s
            or (snap.now - self.last_sent_t) < cfg.auto_resume_cooldown_s
            or snap.now < yield_until
        ):
            return None
        return "cc_resume" if snap.cc_resume else "lead_departed"


class SavedSpeed:
    """The driver's speed from before a slowdown, kept over a brake press: a Resume soon after climbs back to it."""

    def __init__(self, cfg: DaemonConfig):
        self.cfg = cfg
        self.mph: int | None = None
        self.cluster_mph: int | None = None
        self._since = -1e9
        self.last_res_t = -1e9
        self.events: list[dict[str, Any]] = []

    def _drop(self) -> None:
        self.mph = self.cluster_mph = None
        self._since = -1e9

    def forget(self, reason: str) -> None:
        if self.mph is not None:
            self.events.append({"event": "saved_memory_cleared", "reason": reason, "mem_mph": self.mph})
        self._drop()

    def expire(self, now: float) -> None:
        if self.mph is not None and (now - self._since) > self.cfg.saved_restore_expiry_s:
            self.forget("expired")

    def capture(self, snap: VehicleSnapshot, saved_mph: int | None) -> None:
        """On a brake press: remember the driver's speed if A-ICBM had lowered the set speed."""
        if not self.cfg.enable_saved_restore or not snap.brake_pressed or saved_mph is None:
            return
        if saved_mph - snap.cluster_mph < self.cfg.saved_restore_min_gap_mph or (self.mph, self.cluster_mph) == (saved_mph, snap.cluster_mph):
            return
        self.mph, self.cluster_mph, self._since = saved_mph, snap.cluster_mph, snap.now
        self.events.append({
            "event": "saved_capture", "mem_mph": self.mph,
            "cluster_mph": snap.cluster_mph, "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1),
        })

    def on_engage(self, snap: VehicleSnapshot) -> int | None:
        """The speed to go back to, on the first engaged tick after a capture: only for a Resume that landed where expected."""
        mph = self.mph
        if mph is None:
            return None
        by_resume = (snap.now - self.last_res_t) <= self.cfg.saved_restore_res_window_s
        landed = self.cluster_mph is not None and abs(snap.cluster_mph - self.cluster_mph) <= self.cfg.saved_restore_cluster_tol_mph
        if by_resume and landed and mph >= snap.cluster_mph + self.cfg.saved_restore_min_gap_mph:
            self.events.append({"event": "saved_restore", "mem_mph": mph, "cluster_mph": snap.cluster_mph, "engage_button": "res"})
            self._drop()
            return mph
        why = "set_engage" if not by_resume else ("res_landed_elsewhere" if not landed else "nothing_to_restore")
        self.forget(f"engage_without_restore:{why}")
        return None


class PressScheduler:
    """Decides on at most one press per loop. step() only asks; sent() counts the press once it went out."""

    def __init__(self, cfg: DaemonConfig, arbitrator: TargetArbitrator | None = None):
        self.cfg = cfg
        self.arbitrator = arbitrator or TargetArbitrator(cfg)
        self.memory = SavedSpeed(cfg)
        self.auto_resume = AutoResume(cfg)
        self.v_cruise_saved_mph: int | None = None
        self.saved_src: str = "none"
        self.last_cluster_mph: int | None = None
        self.down, self.up = PressQueue(), PressQueue()
        self._late_t = -1e9
        self.last_tx_t = -1e9
        self.driver_yield_until = -1e9
        self.override_slowdown_event = False
        # The lowest speed of the slowdown under way: kept for a moment after it, so the set speed doesn't bounce
        self.hold_target_mph: int | None = None
        self.hold_source = ""
        self._lower_candidate_target: int | None = None
        self._lower_candidate_since = 0.0
        self._lower_candidate_last_t = -1e9
        self.last_reduction_t = -1e9
        self._last_reduction_src = ""
        self.ack_stalled = False
        self.consecutive_ack_timeouts = 0
        self._sync_saved_mode: str | None = None
        # These two survive reset(), so a quick re-engage after a slowdown still waits
        self.last_auto_dec_t = -1e9
        self._last_hold_band_t = -1e9
        self.last_decision: TargetDecision | None = None
        self.debug_events: list[dict[str, Any]] = []

    @property
    def events(self) -> list[dict[str, Any]]:
        return self.memory.events

    @property
    def pending_dec(self) -> int:
        return len(self.down.owed)

    @property
    def pending_inc(self) -> int:
        return len(self.up.owed)

    def _clear_presses(self) -> None:
        self.down.clear()
        self.up.clear()
        self._late_t = -1e9
        self.ack_stalled = False
        self.consecutive_ack_timeouts = 0

    def _clear_hold(self) -> None:
        self.hold_target_mph = None
        self.hold_source = ""
        self._lower_candidate_target = None
        self._lower_candidate_since = 0.0

    def _save(self, mph: int, src: str) -> None:
        self.v_cruise_saved_mph, self.saved_src = mph, src

    def reset(self) -> None:
        self.v_cruise_saved_mph, self.saved_src = None, "none"
        self.last_cluster_mph = None
        self._clear_presses()
        self.override_slowdown_event = False
        self._clear_hold()
        self._lower_candidate_last_t = -1e9
        self._sync_saved_mode = None
        self.auto_resume.reset()
        self.arbitrator.reset()

    def idle(self) -> None:
        """This loop asks for nothing."""
        self.last_decision = None
        self.memory.events = []
        self.debug_events = []

    def feature_off(self, source: str, snap: VehicleSnapshot) -> None:
        """A feature was switched off. If it was slowing the car, the set speed stays where it is instead of climbing back."""
        if source not in (self.hold_source, self._last_reduction_src):
            return
        self._clear_hold()
        if snap.cruise_enabled and self.v_cruise_saved_mph is not None:
            landing = snap.cluster_mph - self.pending_dec + self.pending_inc
            if landing < self.v_cruise_saved_mph:
                self._save(max(self.cfg.floor_mph, landing), "feature_off")
        self._last_reduction_src = ""

    def sent(self, cmd: ActionCommand, now: float) -> None:
        """The press step() asked for went out."""
        if cmd.button == "res":
            self.auto_resume.last_sent_t = now
            return
        self.last_tx_t = now
        if cmd.button == "set_dec":
            self.down.owed.append(now)
            if cmd.source != "autospeed":
                self.last_auto_dec_t = now
        elif cmd.button == "set_inc":
            self.up.owed.append(now)

    def _reduction_pending(self, now: float) -> bool:
        """True while a slowdown is active or inside the ratchet debounce window."""
        return self.hold_target_mph is not None or (
            now - self.last_reduction_t
        ) <= (self.cfg.hold_latch_persist_s + self.cfg.hold_latch_gap_tol_s)

    def _auto_speed_holds(self) -> bool:
        return self.hold_source == "autospeed" or (self.arbitrator.auto_speed.active and self.hold_source == "")

    def _yield_to_driver(self, now: float) -> None:
        self._clear_presses()
        self.driver_yield_until = max(self.driver_yield_until, now + self.cfg.driver_yield_s)

    def _confirm(self, queue: PressQueue, change_mph: int, now: float) -> tuple[int, int, int]:
        """Match a set speed change to presses: (confirmed, confirmed late, not ours)."""
        acked = min(len(queue.owed), change_mph)
        if acked:
            del queue.owed[:acked]
            self.consecutive_ack_timeouts = 0
            if not self.down.owed and not self.up.owed:
                self.ack_stalled = False
        late = 0
        if (now - self._late_t) <= 2.0 * self.cfg.ack_timeout_s:
            late = min(queue.late, change_mph - acked)
        if late:
            queue.late -= late
            self.consecutive_ack_timeouts = 0
        return acked, late, change_mph - acked - late

    def _reconcile_cluster_ack(self, cluster_mph: int, now: float) -> None:
        """Presses count as done ONLY once the cluster's set speed moved. Any other change is the driver's."""
        if self.last_cluster_mph is None:
            self.last_cluster_mph = cluster_mph
            return
        prev, delta = self.last_cluster_mph, cluster_mph - self.last_cluster_mph
        if delta == 0:
            return
        self.last_cluster_mph = cluster_mph
        acked, late, unexplained = self._confirm(self.down if delta < 0 else self.up, abs(delta), now)
        if unexplained > 0 and delta < 0:
            self._save(cluster_mph, "driver")
        elif unexplained > 0:
            self._save(max(self.v_cruise_saved_mph or cluster_mph, cluster_mph), "driver")
            above_hold = self.hold_target_mph is not None and cluster_mph > self.hold_target_mph
            if self._auto_speed_holds():
                # Sped up during an Auto Speed slowdown: hold the driver's new speed, neither back down nor all the way up
                self.arbitrator.auto_speed.driver_sped_up(cluster_mph)
                if above_hold:
                    self.hold_target_mph = cluster_mph
            elif above_hold:
                self.override_slowdown_event = True
        if unexplained > 0:
            self._yield_to_driver(now)

        self.debug_events.append({
            "event": "cluster_ack", "prev_mph": prev, "cluster_mph": cluster_mph,
            "delta": delta, "acked": acked, "late": late, "unexplained": unexplained,
            "saved_mph": self.v_cruise_saved_mph, "saved_src": self.saved_src,
            "pending_dec": self.pending_dec, "pending_inc": self.pending_inc,
        })

    def on_physical_rx(self, buttons: tuple[str, ...] | list[str], now: float, cruise_enabled: bool, cluster_mph: int) -> ActionCommand:
        """The driver pressed a steering-wheel button: theirs wins, at once."""
        self._yield_to_driver(now)
        cruising = cruise_enabled and cluster_mph >= self.cfg.floor_mph
        if "set_inc" in buttons:
            if self._auto_speed_holds():
                if cruising:
                    floor = min(self.v_cruise_saved_mph or (cluster_mph + 1), cluster_mph + 1)
                    self.arbitrator.auto_speed.driver_sped_up(floor, now)
                    if self.hold_target_mph is not None and floor > self.hold_target_mph:
                        self.hold_target_mph = floor
            elif self._reduction_pending(now):
                self.override_slowdown_event = True
            self._sync_saved_mode = "inc"
            if cruising:
                self._save(max(self.v_cruise_saved_mph or cluster_mph, cluster_mph), "driver")
        elif "set_dec" in buttons:
            self._sync_saved_mode = "dec"
            if cruising:
                self._save(cluster_mph, "driver")
        elif "cancel" in buttons or "btn_on_off" in buttons:
            self.memory.forget("cancel" if "cancel" in buttons else "cruise_off")
            self.reset()
        if "res" in buttons:
            self.memory.last_res_t = now
        return ActionCommand(
            button=None,
            reason=f"physical_rx_yield:{','.join(buttons)}",
            target_mph=cluster_mph,
            saved_mph=self.v_cruise_saved_mph or cluster_mph,
        )

    def _wait(self, snap: VehicleSnapshot, reason: str, target_mph: int | None = None, source: str = "cruise") -> ActionCommand:
        """No press this time, and why."""
        return ActionCommand(
            button=None,
            reason=reason,
            target_mph=snap.cluster_mph if target_mph is None else target_mph,
            saved_mph=self.v_cruise_saved_mph or snap.cluster_mph,
            source=source,
        )

    def step(self, snap: VehicleSnapshot) -> ActionCommand:
        self.idle()
        self.memory.expire(snap.now)
        blocked = self._check_state(snap)
        if blocked is not None:
            return blocked

        why = self.auto_resume.update(snap, self.driver_yield_until)
        if why is not None:
            cmd = self._wait(snap, f"standstill_auto_resume:{why}", source="autoResume")
            return dataclasses.replace(cmd, button="res", dual_hold=True)
        if snap.now < self.driver_yield_until:
            return self._wait(snap, "driver_yield_cooldown")

        limit_mph = self.arbitrator.auto_speed.new_limit_speed(snap)
        if limit_mph is not None:
            self._save(limit_mph, "autospeed")
            if self.hold_target_mph is not None:
                self.hold_target_mph = min(self.hold_target_mph, limit_mph)

        saved_mph = self.v_cruise_saved_mph
        assert saved_mph is not None  # latched in _check_state
        decision = self.arbitrator.compute(snap, saved_mph)
        self.last_decision = decision
        if decision.reduction_active:
            self._last_reduction_src = decision.source
        if 0.0 < decision.ttc_s <= self.cfg.recovery_hold_lead_ttc_s:
            self._last_hold_band_t = snap.now
        self._update_hold(decision, snap.now)

        if self.override_slowdown_event:
            if snap.cluster_mph >= saved_mph and not self.up.owed:
                return self._wait(snap, "driver_overrode_slowdown", saved_mph, decision.source)
            target_mph = saved_mph
        else:
            target_mph = decision.target_mph if self.hold_target_mph is None else min(decision.target_mph, self.hold_target_mph)
        return self._press_toward(target_mph, snap, decision)

    def _check_state(self, snap: VehicleSnapshot) -> ActionCommand | None:
        """Whatever rules out a press before any speed is decided. Afterwards the saved speed is known."""
        if snap.physical_rx_buttons:
            return self.on_physical_rx(snap.physical_rx_buttons, snap.now, snap.cruise_enabled, snap.cluster_mph)

        # Frozen or broken car data: press nothing on it. Kept short of a reset, a single bad message must not lose the
        # saved speed; if it lasts, carState counts as stale (CAR_STATE_STALE_S) and the next check resets.
        if snap.cruise_enabled and not snap.car_data_valid:
            self.auto_resume.go_since = None
            return self._wait(snap, "car_data_invalid")

        if not snap.cruise_enabled or snap.cluster_mph < self.cfg.floor_mph:
            if not snap.cruise_enabled and self.v_cruise_saved_mph is not None:
                self.memory.capture(snap, self.v_cruise_saved_mph)
            elif self.memory.mph is not None and snap.cluster_mph >= self.cfg.floor_mph:
                self.memory.cluster_mph = snap.cluster_mph
            self.reset()
            return ActionCommand(button=None, reason="cruise_not_engaged", target_mph=snap.cluster_mph)

        # Cruise is on but openpilot isn't engaged: normally it cancels cruise then, but on some trucks that press does
        # nothing. The driver has the truck's own cruise; leave the speed alone and start fresh once openpilot is back.
        if not snap.op_engaged:
            self.memory.capture(snap, self.v_cruise_saved_mph)
            self.reset()
            return self._wait(snap, "openpilot_not_engaged")

        if snap.brake_pressed or snap.gas_pressed:
            self.memory.capture(snap, self.v_cruise_saved_mph)
            self._yield_to_driver(snap.now)
            if snap.gas_pressed and self._reduction_pending(snap.now):
                self.override_slowdown_event = True
                self.hold_target_mph = None
                self._lower_candidate_target = None
                self._lower_candidate_since = 0.0
            self.last_cluster_mph = snap.cluster_mph
            return self._wait(snap, "pedal_override")

        if self.v_cruise_saved_mph is None:
            self._save(snap.cluster_mph, "cluster")
            self.last_cluster_mph = snap.cluster_mph
        restored_mph = self.memory.on_engage(snap)
        if restored_mph is not None:
            self._save(restored_mph, "memory")
            self.last_cluster_mph = snap.cluster_mph

        self._reconcile_cluster_ack(snap.cluster_mph, snap.now)
        if self._sync_saved_mode is not None:  # the driver's Set+/Set- a moment ago
            up = self._sync_saved_mode == "inc"
            self._save(max(self.v_cruise_saved_mph or 0, snap.cluster_mph) if up else snap.cluster_mph, "driver")
            if snap.now >= self.driver_yield_until:
                self._sync_saved_mode = None
        return None

    def _update_hold(self, decision: TargetDecision, now: float) -> None:
        """Ratchet the hold down with a slowdown that lasts, and let go of it a while after the slowdown ends."""
        cfg = self.cfg
        if decision.reduction_active and decision.source in ("antiSurge", "autospeed"):
            # These two smooth their own targets: they own the hold, or it would brake their recovery twice
            self.last_reduction_t = now
            self.hold_target_mph = decision.target_mph
            self.hold_source = decision.source
            self._lower_candidate_target = None
            self._lower_candidate_since = 0.0
        elif decision.reduction_active:
            self.last_reduction_t = now
            if self.hold_target_mph is None or decision.target_mph < self.hold_target_mph:
                lowest = self._lower_candidate_target
                if lowest is None or decision.target_mph > lowest:
                    self._lower_candidate_since = now
                self._lower_candidate_target = decision.target_mph
                self._lower_candidate_last_t = now
                if (now - self._lower_candidate_since) >= cfg.hold_latch_persist_s:
                    self.hold_target_mph = decision.target_mph
                    self.hold_source = decision.source
                    self._lower_candidate_since = now
            else:
                self._lower_candidate_target = None
                self._lower_candidate_since = 0.0
                if decision.target_mph >= self.hold_target_mph + 6 and (now - self.last_tx_t) >= 2.0:
                    self.hold_target_mph = decision.target_mph
        else:
            self.override_slowdown_event = False
            if (now - self._lower_candidate_last_t) > cfg.hold_latch_gap_tol_s:
                self._lower_candidate_target = None
                self._lower_candidate_since = 0.0
            if self.hold_source == "autospeed" or (self.hold_source == "leadPrebrake" and decision.lead_pulling_away):
                release_delay_s = 0.0
            else:
                release_delay_s = cfg.curve_hold_release_delay_s if self.hold_source in ("sccMap", "sccVision") else cfg.hold_release_delay_s
            if self.hold_target_mph is not None and (now - self.last_reduction_t) >= release_delay_s:
                self.hold_target_mph = None
                self.hold_source = ""

    def _check_timeout(self, now: float) -> str | None:
        """Presses the truck never confirmed: drop them and try again, a few times. Then stop until something is reset."""
        if self.ack_stalled:
            return "ack_timeout_stalled"
        owed = self.down.owed[:1] + self.up.owed[:1]
        if not owed or (now - min(owed)) <= self.cfg.ack_timeout_s:
            return None
        self.consecutive_ack_timeouts += 1
        if self.consecutive_ack_timeouts >= self.cfg.max_ack_timeout_retries:
            self.ack_stalled = True
            return "ack_timeout_stalled"
        for queue in (self.down, self.up):
            queue.late += len(queue.owed)
            queue.owed.clear()
        self._late_t = self.last_tx_t = now
        return f"ack_timeout_retry_{self.consecutive_ack_timeouts}"

    def _cap_to_traffic(self, target_mph: int, snap: VehicleSnapshot, decision: TargetDecision) -> int:
        """While following a slower car, or crawling, speed up only a little ahead of the traffic."""
        cfg, v_ego_mph, lead_mph = self.cfg, snap.v_ego_ms * MS_TO_MPH, snap.lead_v_ms * MS_TO_MPH
        if cfg.leaves_lead_to_acc(snap.v_ego_ms):
            return target_mph
        slower_mph = (self.v_cruise_saved_mph or 0) - 3.0
        lead_near = snap.lead_status and snap.lead_d_rel_m < cfg.lead_follow_cap_max_d_m
        lead_limiting = cfg.enable_lead_prebrake and lead_near and (v_ego_mph < slower_mph or lead_mph < slower_mph)
        if not lead_limiting and v_ego_mph >= cfg.floor_mph:
            return target_mph
        cap_mph = max(cfg.floor_mph, int(math.floor(v_ego_mph)) + cfg.lead_follow_cap_margin_mph)
        if lead_near:
            lead_v_ms = max(0.0, snap.lead_v_ms, decision.lead_v_proj_ms if decision.lead_pulling_away else 0.0)
            lead_cap_mph = max(cfg.floor_mph, int(math.ceil(lead_v_ms * MS_TO_MPH)) + cfg.lead_follow_cap_margin_mph)
            closing = (snap.v_ego_ms - lead_v_ms) > 0.5
            if cfg.recovery_cap_to_closing_lead and closing and not decision.lead_pulling_away:
                cap_mph = lead_cap_mph
            else:
                cap_mph = max(cap_mph, lead_cap_mph)
        if v_ego_mph < cfg.floor_mph and snap.lead_status and snap.lead_v_ms < 2.0:
            cap_mph = cfg.floor_mph
        return min(target_mph, max(snap.cluster_mph, cap_mph))

    def _press_toward(self, target_mph: int, snap: VehicleSnapshot, decision: TargetDecision) -> ActionCommand:
        source = decision.source
        timeout = self._check_timeout(snap.now)
        if timeout is not None:
            return self._wait(snap, timeout, target_mph, source)
        if target_mph > snap.cluster_mph:
            if snap.standstill:
                return self._wait(snap, "hold_at_standstill", snap.cluster_mph, source)
            target_mph = self._cap_to_traffic(target_mph, snap, decision)
            if target_mph <= snap.cluster_mph:
                return self._wait(snap, "recovery_capped_to_traffic", target_mph, source)

        # Where the set speed will be once every press under way is confirmed
        projected_mph = snap.cluster_mph - self.pending_dec + self.pending_inc
        fast_recover = (
            decision.lead_pulling_away
            and not decision.reduction_active
            and (snap.now - self.last_auto_dec_t) >= self.cfg.lead_accel_min_dec_gap_s
        )
        if target_mph < projected_mph:
            button, reason, wait = "set_dec", decision.reason or "step_down", self._hold_back_down(snap, source)
        elif target_mph > projected_mph:
            wait, early = self._hold_back_up(snap, decision, fast_recover)
            button, reason = "set_inc", "recover_lead_accel" if early else "recover_to_saved"
        else:
            return self._wait(snap, "on_target", target_mph, source)
        cmd = self._wait(snap, wait or reason, target_mph, source)
        return cmd if wait else dataclasses.replace(cmd, button=button)

    def _hold_back_down(self, snap: VehicleSnapshot, source: str) -> str | None:
        """Why Set- has to wait, or None."""
        if self.up.owed:
            return "wait_inc_ack_before_dec"
        if len(self.down.owed) >= self.cfg.max_burst:
            return "dec_burst_full"
        interval_s = self.cfg.curve_set_minus_interval_s if source in ("sccVision", "sccMap") else self.cfg.set_minus_interval_s
        return "dec_pacing" if (snap.now - self.last_tx_t) < interval_s else None

    def _hold_back_up(self, snap: VehicleSnapshot, decision: TargetDecision, fast_recover: bool) -> tuple[str | None, bool]:
        """Why Set+ has to wait, or None; and whether a car pulling away lets it go early."""
        cfg = self.cfg
        if not snap.radar_ok:
            return "recovery_held_no_radar", False
        if abs(snap.lat_accel_ms2) > cfg.recovery_max_lat_accel_ms2:
            return "recovery_gated_lat_accel", False
        closing = 0.0 < decision.ttc_s <= cfg.recovery_hold_lead_ttc_s
        dwelling = cfg.recovery_dwell_s > 0.0 and decision.source != "antiSurge" and (
            snap.now - max(self.last_auto_dec_t, self._last_hold_band_t)
        ) < cfg.recovery_dwell_s
        if closing and not fast_recover:
            return "recovery_held_closing_lead", False
        if dwelling and not fast_recover:
            return "recovery_dwell", False
        early = closing or dwelling
        if self.down.owed:
            return "wait_dec_ack_before_inc", early
        if len(self.up.owed) >= cfg.max_burst:
            return "inc_burst_full", early
        return ("inc_pacing" if (snap.now - self.last_tx_t) < cfg.set_plus_interval_s else None), early
