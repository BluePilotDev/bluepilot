"""What A-ICBM writes down: a readable log, JSON events for later analysis, and its presses in the drive's own log."""
from __future__ import annotations

import json
import logging
import logging.handlers
import os
from typing import Any

from openpilot.common.swaglog import cloudlog
from bluepilot.aicbm.car_data import VehicleSnapshot
from bluepilot.aicbm.config import MS_TO_MPH, V_UNSET_MS, DaemonConfig
from bluepilot.aicbm.follow_gap import DynamicGapController
from bluepilot.aicbm.links import PandaFordLink, SlcanHs2Link
from bluepilot.aicbm.scheduler import ActionCommand, PressScheduler, TargetDecision

AICBM_LOG_DIR = "/data/aicbm_logs"
AICBM_LOG_MAX_BYTES = 5_000_000  # each of the two logs, times AICBM_LOG_KEEP + 1 files
AICBM_LOG_KEEP = 5
DEBUG_PROBE_JSONL_INTERVAL_S = 0.25


class RunLog:
    """What a run did: readable lines (aicbm.log) and JSON events (aicbm.jsonl), size-limited. Without a folder the lines are
    printed and the events dropped. Presses go to cloudlog too, so they are in the drive's own log."""

    def __init__(self, log_dir: str | None = None):
        self._lines = self._events = None
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
            self._lines, self._events = (self._open(os.path.join(log_dir, name)) for name in ("aicbm.log", "aicbm.jsonl"))

    @staticmethod
    def _open(path: str) -> logging.handlers.RotatingFileHandler:
        return logging.handlers.RotatingFileHandler(path, maxBytes=AICBM_LOG_MAX_BYTES, backupCount=AICBM_LOG_KEEP, encoding="utf-8")

    @staticmethod
    def _write(handler: logging.handlers.RotatingFileHandler, text: str) -> None:
        handler.emit(logging.LogRecord("aicbm", logging.INFO, "", 0, text, None, None))

    def line(self, text: str) -> None:
        if self._lines is None:
            print(text, flush=True)
        else:
            self._write(self._lines, text)

    def event(self, ev: dict[str, Any]) -> None:
        if self._events is None:
            return
        self._write(self._events, json.dumps(ev))
        if ev.get("event") == "tx":
            cloudlog.event("aicbm_press", **{k: ev[k] for k in ("button", "tx_info", "cluster_mph", "target_mph", "source", "reason")})

    def close(self) -> None:
        for handler in (self._lines, self._events):
            if handler is not None:
                handler.close()


def logged_reason(reason: str, cruise_enabled: bool) -> str:
    """The reason as the logs track it. With cruise off, an unnamed 0x083 bit counts as cruise_not_engaged: a parked
    2025 Maverick flickers CcAslButtnDeny_B_Actl (raw_b2_0x10) for minutes, and each flicker was two log lines."""
    if not cruise_enabled and reason.startswith("physical_rx_yield:raw_"):
        return "cruise_not_engaged"
    return reason


def format_debug_transition(
    elapsed_s: float,
    prev_reason: str,
    cmd: ActionCommand,
    snap: VehicleSnapshot,
    dec: TargetDecision | None,
    scheduler: PressScheduler,
    gap_desired: int | None,
) -> str:
    """Format a compact diagnostic line for --debug state/reason transitions."""
    lead_s = f"{snap.lead_d_rel_m:.0f}m/{snap.lead_v_ms * MS_TO_MPH:.0f}mph" if snap.lead_status else "none"
    ttc_s = f"{dec.ttc_s:.1f}s" if (dec and dec.ttc_s > 0) else "-"
    hold_s = f"{scheduler.hold_target_mph}({scheduler.hold_source})" if scheduler.hold_target_mph is not None else "-"
    return (
        f"[DBG t={elapsed_s:6.1f}s] STATE {prev_reason or 'init'}->{cmd.reason} | " +
        f"v={snap.v_ego_ms * MS_TO_MPH:4.1f} clus={snap.cluster_mph} " +
        f"saved={cmd.saved_mph}({scheduler.saved_src}) tgt={cmd.target_mph}({cmd.source}) " +
        f"hold={hold_s} lead={lead_s} ttc={ttc_s} lat={snap.lat_accel_ms2:+.2f} " +
        f"gap={snap.gap_bars}->{gap_desired or '-'} debt=-{scheduler.pending_dec}/+{scheduler.pending_inc}"
    )


def _fmt_v_target(enabled: bool, v_ms: float) -> str:
    return f"{int(enabled)}/{v_ms * MS_TO_MPH:.0f}" if v_ms < V_UNSET_MS else f"{int(enabled)}/-"


class Reporter:
    """Writes each loop's decisions to a RunLog: presses and changes always, the rest with Enhanced Debug Logging on."""

    def __init__(
        self, log: RunLog, cfg: DaemonConfig, scheduler: PressScheduler, gap_ctrl: DynamicGapController,
        link: SlcanHs2Link | PandaFordLink, start_t: float, status_interval_s: float,
    ):
        self.log, self.cfg, self.scheduler, self.gap_ctrl, self.link = log, cfg, scheduler, gap_ctrl, link
        self.start_t = self._status_t = start_t
        self.status_interval_s = status_interval_s
        self.debug = False
        self._reason = self._debug_reason = ""
        self._buttons: tuple[str, ...] = ()
        self._buttons_t = self._probe_line_t = self._probe_event_t = -1e9
        self._gap: tuple[Any, ...] | None = None
        self._dashcam_waiting = False

    def _event(self, now: float, ev: dict[str, Any]) -> None:
        self.log.event({"t": round(now - self.start_t, 3), **ev})

    def _debug_line(self, now: float, text: str) -> None:
        self.log.line(f"[DBG t={now - self.start_t:6.1f}s] {text}")

    def buttons(self, snap: VehicleSnapshot) -> None:
        """The driver's own presses."""
        hits = snap.physical_rx_buttons
        if not hits:
            self._buttons = ()
        elif self.debug and (hits != self._buttons or (snap.now - self._buttons_t) >= 0.5):
            self._buttons, self._buttons_t = hits, snap.now
            self._debug_line(snap.now, f"PHYS_RX buttons={','.join(hits)} acc={int(snap.cruise_enabled)} clus={snap.cluster_mph}")

    def changes(self, now: float, events: list[dict[str, Any]], dashcam_waiting: bool) -> None:
        """What Runtime.poll() changed."""
        for ev in events:
            kind = ev["event"]
            if kind == "car":
                self.log.line(f"[AICBM] {'Ford on its own ACC' if ev['ok'] else 'Not a Ford on its own ACC -- sending nothing'}")
            elif kind == "dashcam":
                self.log.line(f"[AICBM] DASHCAM lock {'ON -- sending nothing' if ev['on'] else 'off'}")
            elif kind == "aicbm_enabled":
                self.log.line(f"[AICBM] A-ICBM {'ENABLED' if ev['on'] else 'DISABLED -- sending nothing'}")
            elif kind == "aicbm_params":
                self.log.line(f"[AICBM] AICBM_PARAMS applied={ev['applied']} pending={ev['pending']}")
            self._event(now, ev)
        if self.debug:
            if dashcam_waiting and not self._dashcam_waiting:
                self._debug_line(now, "DASHCAM switch flipped, waiting for cruise off or standstill")
            self._dashcam_waiting = dashcam_waiting

    def decision(self, now: float) -> None:
        """How the scheduler got to its answer."""
        sched = self.scheduler
        for ev in sched.events:
            if self.debug:
                self._debug_line(now, f"EVENT {json.dumps(ev)}")
            self._event(now, ev)
        if not self.debug:
            return
        for ev in sched.debug_events:
            self._debug_line(
                now, f"ACK clus {ev['prev_mph']}->{ev['cluster_mph']} " +
                f"(delta={ev['delta']:+d} acked={ev['acked']} unexp={ev['unexplained']}) " +
                f"saved={ev['saved_mph']}({ev['saved_src']}) debt=-{ev['pending_dec']}/+{ev['pending_inc']}")
            self._event(now, ev)
        probe = sched.last_decision.candidate if sched.last_decision is not None else None
        if probe is not None and (now - self._probe_event_t) >= DEBUG_PROBE_JSONL_INTERVAL_S:
            self._probe_event_t = now
            self._event(now, {"event": "prebrake_candidate", "saved_mph": sched.v_cruise_saved_mph, **probe})
        if probe is not None and (now - self._probe_line_t) >= 1.0:
            self._probe_line_t = now
            self._debug_line(
                now, f"PREBRAKE_PROBE d={probe['d_m']}m a_req={probe['a_req']} " +
                f"v={probe['v_ego_mph']}/{probe['v_lead_mph']}mph v_rel={probe['v_rel_ms']}m/s " +
                f"ttc={probe['ttc_s']}s suppressed={probe['suppressed']}")

    def gap(self, snap: VehicleSnapshot) -> None:
        if not self.debug or not self.cfg.enable_dynamic_gap:
            return
        state = self.gap_ctrl.debug_snapshot(snap.now, snap.gap_bars)
        if state != self._gap:
            self._gap = state
            bars, desired, band, rain, cutin, below_floor = state
            self._debug_line(
                snap.now, f"GAP bars={bars} desired={desired or '-'} band={band or '-'} " +
                f"rain={int(rain)} cutin={int(cutin)} below_floor={int(below_floor)} wiper={snap.wiper_stat}")

    def _command(self, snap: VehicleSnapshot, cmd: ActionCommand) -> dict[str, Any]:
        sched, dec = self.scheduler, self.scheduler.last_decision
        return {
            "v_mph": round(snap.v_ego_ms * MS_TO_MPH, 1), "cluster_mph": snap.cluster_mph, "saved_mph": cmd.saved_mph,
            "target_mph": cmd.target_mph, "source": cmd.source,
            "decision_target_mph": dec.target_mph if dec else None,
            "v_rel_ms": dec.v_rel_ms if dec else None,
            "ttc_s": dec.ttc_s if dec else None,
            "hold_target_mph": sched.hold_target_mph, "hold_source": sched.hold_source, "saved_src": sched.saved_src,
        }

    def press(self, snap: VehicleSnapshot, cmd: ActionCommand, tx_info: str) -> None:
        sched, button = self.scheduler, cmd.button or ""
        self.log.line(
            f"[t={snap.now - self.start_t:6.1f}s] {button.upper():10s} ({tx_info}) | " +
            f"v={snap.v_ego_ms * MS_TO_MPH:4.1f} clus={snap.cluster_mph} saved={cmd.saved_mph} " +
            f"tgt={cmd.target_mph} src={cmd.source} ({cmd.reason}) debt=-{sched.pending_dec}/+{sched.pending_inc}")
        self._event(snap.now, {
            "event": "tx", "button": button, "tx_info": tx_info, "reason": cmd.reason, **self._command(snap, cmd),
            "pending_dec": sched.pending_dec, "pending_inc": sched.pending_inc,
        })

    def no_press(self, snap: VehicleSnapshot, cmd: ActionCommand) -> None:
        reason = logged_reason(cmd.reason, snap.cruise_enabled)
        if self.debug and reason != self._debug_reason:
            self.log.line(format_debug_transition(
                snap.now - self.start_t, self._debug_reason, cmd, snap, self.scheduler.last_decision, self.scheduler, self.gap_ctrl.desired_bar))
            self._debug_reason = reason
        if reason != self._reason and reason not in ("dec_pacing", "inc_pacing", "on_target"):
            self._reason = reason
            self._event(snap.now, {"event": "state", "reason": reason, **self._command(snap, cmd)})

    def status(self, snap: VehicleSnapshot, cmd: ActionCommand) -> None:
        if (snap.now - self._status_t) < self.status_interval_s:
            return
        self._status_t = snap.now
        cfg = self.cfg
        gap = f" gap={snap.gap_bars}->{self.gap_ctrl.desired_bar or '-'}(w={snap.wiper_stat})" if cfg.enable_dynamic_gap else ""
        mtsc = f" mtsc={_fmt_v_target(snap.scc_map_enabled, snap.scc_map_v_target_ms)}" if cfg.enable_mtsc else ""
        vtsc = f" vtsc={_fmt_v_target(snap.scc_vision_enabled, snap.scc_vision_v_target_ms)}" if cfg.enable_vtsc else " vtsc=off"
        self.log.line(
            f"[STAT t={snap.now - self.start_t:6.1f}s] 0x083_rx={self.link.rx_083_count} tx={self.link.tx_count} " +
            f"acc={int(snap.cruise_enabled)} v={snap.v_ego_ms * MS_TO_MPH:4.1f}mph " +
            f"clus={snap.cluster_mph} saved={cmd.saved_mph} tgt={cmd.target_mph}({cmd.source}){mtsc}{vtsc}{gap} reason={cmd.reason}")
