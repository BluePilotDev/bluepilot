"""What A-ICBM knows about the car: cereal and CAN in, one plain VehicleSnapshot per loop out."""
from __future__ import annotations

import dataclasses
import math
import time
from typing import Any

import openpilot.cereal.messaging as messaging
from bluepilot.aicbm.buttons import ADDR_083
from bluepilot.aicbm.config import MS_TO_MPH, DaemonConfig
from bluepilot.aicbm.links import PandaFordLink, SlcanHs2Link

ADDR_18A = 0x18A
CAR_STATE_STALE_S = 0.5
PLANNER_STALE_S = 1.0
RADAR_SPEED_UP_STALE_S = 0.25  # speeding up needs radar this new (20 Hz): without it a car ahead looks like an empty road
PRE_SEND_MAX_AGE_S = 0.1  # carState and carControl come at 100 Hz


@dataclasses.dataclass
class VehicleSnapshot:
    """Clean, Cereal-independent snapshot fed into the scheduler."""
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
    # openpilot is engaged and not asking for cruise to be canceled. The truck's cruise can stay on without it.
    op_engaged: bool = False
    # The latest carState and carControl are marked valid: with the CAN bus gone, card keeps sending the last values
    car_data_valid: bool = False
    # radarState is new and valid, so "no lead" can be believed. Without it: no Set+, no Resume. Slowing down stays allowed.
    radar_ok: bool = False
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


def decode_18a_gap(data: bytes) -> tuple[bool, int]:
    """Decode (AccTGap_B_Dsply popup_open, AccTGap_D_Dsply bars 1..4) from 0x18A ACCDATA_3."""
    if len(data) < 5:
        return False, 0
    b4 = data[4]
    popup_open = bool((b4 >> 3) & 0x01)
    bars = b4 & 0x07
    return popup_open, (bars if 1 <= bars <= 4 else 0)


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


def op_engaged(cc: Any) -> bool:
    """openpilot is engaged, and isn't trying to cancel the truck's cruise."""
    return bool(cc.enabled) and not bool(cc.cruiseControl.cancel)


class PreSendCarCheck:
    """The car as it is right before a frame goes out, from its own SubMaster so the main loop misses no update.

    The main loop calls drain() on every pass: a reader left alone for seconds falls behind msgq's buffer and gets nothing
    on its next read.
    """

    def __init__(self, sm: Any):
        self.sm = sm

    def drain(self) -> None:
        self.sm.update(0)

    def __call__(self) -> str | None:
        sm = self.sm
        sm.update(0)
        now = time.monotonic()
        for svc in ("carState", "carControl"):
            if now - sm.logMonoTime[svc] / 1e9 > PRE_SEND_MAX_AGE_S:
                return f"old_{svc}"
            if not sm.valid[svc]:
                return f"invalid_{svc}"
        cs = sm["carState"]
        if cs.brakePressed or cs.gasPressed:
            return "pedal"
        if not cs.cruiseState.enabled:
            return "cruise_off"
        if not op_engaged(sm["carControl"]):
            return "openpilot_not_engaged"
        return None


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
    car_data_valid: bool = False,
    radar_valid: bool = False,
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
        op_engaged=op_engaged(cc) if cc_fresh else False,
        car_data_valid=car_data_valid,
        radar_ok=radar_valid and freshness.is_fresh("radarState", now, RADAR_SPEED_UP_STALE_S),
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


class SubMasters:
    """One set of cereal sockets for as long as the process runs, also when the daemon starts again after an unplug: msgq has
    room for 25 readers per service, and one too many throws all of them out for a moment, card and controlsd too."""

    def __init__(self) -> None:
        self._subs: dict[tuple[str, ...], Any] = {}

    def get(self, services: list[str], user: str = "") -> Any:
        key = (user, *services)
        if key not in self._subs:
            self._subs[key] = messaging.SubMaster(services)
        return self._subs[key]

    def raw_can(self) -> Any:
        if ("raw can",) not in self._subs:
            self._subs[("raw can",)] = messaging.sub_sock("can", conflate=False)
        return self._subs[("raw can",)]


class CarReader:
    """Reads cereal, and the follow gap from CAN, into a VehicleSnapshot. In a dry run the presses are only pretend, so the set
    speed and the gap they would have led to are pretend too."""

    def __init__(self, cfg: DaemonConfig, link: SlcanHs2Link | PandaFordLink, subs: SubMasters, dry_run: bool):
        self.cfg, self.link, self.subs, self.dry_run = cfg, link, subs, dry_run
        self.services = ["carState", "carControl", "longitudinalPlanSP", "radarState"]
        # Over the panda the driver's buttons come from `can` too: read every message, a short press must not be missed
        self._can_sock = subs.raw_can() if isinstance(link, PandaFordLink) else None
        if self._can_sock is None:
            self.services.append("can")
        self.sm = subs.get(self.services)
        self._model_sm: Any = None
        self.freshness = CerealFreshness()
        self._gap_bars, self._gap_popup = 0, False
        self._sim_cluster_mph: int | None = None
        self._last_real_cluster_mph: int | None = None
        self._sim_gap_bars, self._sim_gap_popup = 0, False

    def read(self, now: float, phys_hits: list[str]) -> VehicleSnapshot:
        sm, fresh = self.sm, self.freshness
        sm.update(0)
        for svc in self.services:
            # An invalid car message doesn't count: card repeats the last car state, marked invalid, once CAN is gone.
            # Invalid radar still does: the lead in it may only slow the truck (radar_ok), never vanish and speed it up.
            if sm.updated[svc] and (sm.valid[svc] or svc not in ("carState", "carControl")):
                fresh.mark_updated(svc, now)
        mv = self._read_model(now) if self.cfg.enable_autospeed else None
        self._read_can(now, phys_hits)

        cruise = sm["carState"].cruiseState
        cluster_mph = int(round(cruise.speedCluster * MS_TO_MPH)) if cruise.speedCluster > 0 else 0
        if self.dry_run:
            if not cruise.enabled or cluster_mph != self._last_real_cluster_mph or self._sim_cluster_mph is None:
                self._sim_cluster_mph = self._last_real_cluster_mph = cluster_mph
            cluster_mph = self._sim_cluster_mph
        sim_gap = self.dry_run and self._sim_gap_bars > 0
        return build_snapshot_from_cereal(
            now=now, cs=sm["carState"], cc=sm["carControl"], lp_sp=sm["longitudinalPlanSP"], rs=sm["radarState"],
            freshness=fresh, cluster_mph=cluster_mph,
            gap_bars=self._sim_gap_bars if sim_gap else self._gap_bars,
            gap_popup_open=self._sim_gap_popup if sim_gap else self._gap_popup,
            wiper_stat=self.link.last_wiper_stat, phys_hits=phys_hits, dry_run=self.dry_run, mv=mv,
            car_data_valid=bool(sm.valid["carState"] and sm.valid["carControl"]), radar_valid=bool(sm.valid["radarState"]),
        )

    def _read_model(self, now: float) -> Any:
        if self._model_sm is None:
            self._model_sm = self.subs.get(["modelV2"])
        self._model_sm.update(0)
        if self._model_sm.updated["modelV2"]:
            self.freshness.mark_updated("modelV2", now)
        return self._model_sm["modelV2"]

    def _read_can(self, now: float, phys_hits: list[str]) -> None:
        if self._can_sock is not None:
            batches = [msg.can for msg in messaging.drain_sock(self._can_sock)]
        else:
            batches = [self.sm["can"]] if self.sm.updated["can"] else []
        for batch in batches:
            for frame in batch:
                addr = frame.address  # one capnp field per frame: a second one doubles the cost of this loop
                if addr == ADDR_18A:
                    if self.cfg.enable_dynamic_gap and frame.src == 2 and len(frame.dat) >= 5:
                        self._gap_popup, self._gap_bars = decode_18a_gap(bytes(frame.dat))
                        self.freshness.mark_updated("gap_18a", now)
                        if self.dry_run and self._sim_gap_bars == 0 and self._gap_bars > 0:
                            self._sim_gap_bars, self._sim_gap_popup = self._gap_bars, self._gap_popup
                elif addr == ADDR_083 and isinstance(self.link, PandaFordLink) and frame.src == 0 and len(frame.dat) == 8:
                    phys_hits.extend(self.link.ingest_083_frame(bytes(frame.dat), now))

    def pretend(self, button: str) -> None:
        """Dry run: what the press would have done."""
        if self._sim_cluster_mph is not None:
            if button == "set_dec":
                self._sim_cluster_mph = max(self.cfg.floor_mph, self._sim_cluster_mph - 1)
            elif button == "set_inc":
                self._sim_cluster_mph += 1
        if button == "gap_toggle" and self._sim_gap_bars in (1, 2, 3, 4):
            if not self._sim_gap_popup:
                self._sim_gap_popup = True
            else:
                self._sim_gap_bars = 4 if self._sim_gap_bars == 1 else self._sim_gap_bars - 1
