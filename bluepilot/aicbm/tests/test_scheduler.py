"""Presses toward a target speed: pacing, confirmations, the driver, and saved speed."""
from __future__ import annotations

import unittest
from types import SimpleNamespace
from bluepilot.aicbm.aicbm_daemon import build_arg_parser, resolve_tx_mode
from bluepilot.aicbm.car_data import CerealFreshness, VehicleSnapshot, build_snapshot_from_cereal
from bluepilot.aicbm.config import DaemonConfig, MPH_TO_MS
from bluepilot.aicbm.follow_gap import DynamicGapController
from bluepilot.aicbm.run_log import _fmt_v_target
from bluepilot.aicbm.scheduler import ActionCommand, PressScheduler, TargetArbitrator
from bluepilot.aicbm.tests.helpers import NO_FADE, SendingGapController, SendingScheduler, make_snap, slow_down, slowdown_cfg


class TestPressScheduler(unittest.TestCase):
    def test_mtsc_curve_slowdown_and_recovery_with_lat_g_gate(self) -> None:
        cfg = DaemonConfig(enable_mtsc=True)
        tr = SendingScheduler(cfg)
        cluster = 45
        t = 10.0

        # Engage at 45 mph
        cmd = tr.step(make_snap(now=t, v_mph=45, cluster_mph=cluster))
        self.assertIsNone(cmd.button)
        self.assertEqual(tr.v_cruise_saved_mph, 45)

        # Curve approaches: MTSC demands 35 mph -> simulate 1-tick delayed cluster ACK
        in_flight: list[tuple[float, int]] = []
        sent_dec = 0
        for _ in range(80):
            t += 0.1
            while in_flight and in_flight[0][0] <= t:
                _, delta = in_flight.pop(0)
                cluster += delta
            cmd = tr.step(make_snap(
                now=t, v_mph=max(35, cluster), cluster_mph=cluster,
                scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
            ))
            if cmd.button == "set_dec":
                sent_dec += 1
                in_flight.append((t + 0.12, -1))
        while in_flight:
            t += 0.1
            if in_flight[0][0] <= t:
                cluster += in_flight.pop(0)[1]
            tr.step(make_snap(
                now=t, v_mph=35, cluster_mph=cluster,
                scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
            ))

        self.assertEqual(cluster, 35)
        self.assertEqual(sent_dec, 10)
        self.assertEqual(tr.pending_dec, 0)
        self.assertEqual(tr.v_cruise_saved_mph, 45)

        # Curve clears, but still mid-apex (lat_accel = 2.1 m/s^2) -> MUST NOT Set+
        for _ in range(15):
            t += 0.1
            cmd = tr.step(make_snap(
                now=t, v_mph=35, cluster_mph=cluster, lat_accel_ms2=2.1,
                scc_map_enabled=True, scc_map_active=False, scc_map_v_target_ms=255.0,
            ))
            self.assertIsNone(cmd.button)

        # Straightened out (lat_accel = 0.4 m/s^2) -> smoothly recovers to 45 mph
        sent_inc = 0
        for _ in range(80):
            t += 0.1
            while in_flight and in_flight[0][0] <= t:
                cluster += in_flight.pop(0)[1]
            cmd = tr.step(make_snap(
                now=t, v_mph=cluster, cluster_mph=cluster, lat_accel_ms2=0.4,
                scc_map_enabled=True, scc_map_active=False, scc_map_v_target_ms=255.0,
            ))
            if cmd.button == "set_inc":
                sent_inc += 1
                in_flight.append((t + 0.12, +1))
        self.assertEqual(cluster, 45)
        self.assertEqual(sent_inc, 10)
        self.assertEqual(tr.pending_inc, 0)

    def test_15_mph_floor_and_30pct_curve_drop_cap(self) -> None:
        cfg = DaemonConfig(floor_mph=15, curve_max_drop_frac=0.30, enable_mtsc=True, enable_lead_prebrake=True,
                             curve_below_limit_mph=99, curve_below_current_mph=99, **NO_FADE)
        arb = TargetArbitrator(cfg)
        # Neighborhood 20 mph curve -> allowed all the way down to 15 mph floor after 0.35 s persistence
        arb.compute(make_snap(
            now=1.0, v_mph=20, cluster_mph=20,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=10.0 * MPH_TO_MS,
        ), saved_mph=20)
        dec_nbhd = arb.compute(make_snap(
            now=1.4, v_mph=20, cluster_mph=20,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=10.0 * MPH_TO_MS,
        ), saved_mph=20)
        self.assertEqual(dec_nbhd.target_mph, 15)
        self.assertEqual(dec_nbhd.source, "sccMap")

        # 46 mph road OSM kink demanding 10 mph -> capped at 30% drop (32 mph), never 15 mph
        arb.reset()
        arb.compute(make_snap(
            now=2.0, v_mph=46, cluster_mph=46,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=10.0 * MPH_TO_MS,
        ), saved_mph=46)
        dec_kink = arb.compute(make_snap(
            now=2.4, v_mph=46, cluster_mph=46,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=10.0 * MPH_TO_MS,
        ), saved_mph=46)
        self.assertEqual(dec_kink.target_mph, 32)
        self.assertEqual(dec_kink.source, "sccMap")

        # Stopped car ahead from 46 mph -> leadPrebrake glides all the way down to the 15 mph floor
        arb.reset()
        t = 3.0
        dec_stop = arb.compute(make_snap(now=t, v_mph=46, cluster_mph=46, lead_status=True, lead_d_rel_m=30.0, lead_v_ms=0.0), saved_mph=46)
        for _ in range(60):
            t = round(t + 0.1, 2)
            dec_stop = arb.compute(make_snap(now=t, v_mph=46, cluster_mph=46, lead_status=True, lead_d_rel_m=28.0, lead_v_ms=0.0), saved_mph=46)
        self.assertEqual(dec_stop.target_mph, 15)
        self.assertEqual(dec_stop.source, "leadPrebrake")

    def test_conserved_credits_stall_without_ack(self) -> None:
        cfg = DaemonConfig(
            max_burst=3, set_minus_interval_s=0.25, ack_timeout_s=1.2,
            max_ack_timeout_retries=1, enable_mtsc=True,
        )
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=0.0, cluster_mph=45))
        sent = 0
        t = 0.0
        for _ in range(60):
            t += 0.1
            cmd = tr.step(make_snap(
                now=t, cluster_mph=45,  # cluster never ACKs!
                scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=30.0 * MPH_TO_MS,
            ))
            if cmd.button == "set_dec":
                sent += 1
        self.assertEqual(sent, 3)  # Strictly capped at max_burst=3 on dead bus
        self.assertTrue(tr.ack_stalled)

    def test_transient_drop_recovers_while_dead_bus_still_stalls(self) -> None:
        cfg = DaemonConfig(
            max_burst=2, set_minus_interval_s=0.20, ack_timeout_s=1.0,
            max_ack_timeout_retries=3, enable_mtsc=True,
        )
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=0.0, cluster_mph=45))
        # First burst drops (cluster stays 45) -> clears & retries after 1.0s
        t = 0.0
        saw_retry = False
        for _ in range(15):
            t += 0.1
            cmd = tr.step(make_snap(
                now=t, cluster_mph=45,
                scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
            ))
            if cmd.reason == "ack_timeout_retry_1":
                saw_retry = True
        self.assertTrue(saw_retry)
        self.assertFalse(tr.ack_stalled)
        # Next pulse ACKs -> resets consecutive_ack_timeouts to 0
        t += 0.25
        cmd = tr.step(make_snap(
            now=t, cluster_mph=45,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
        ))
        self.assertEqual(cmd.button, "set_dec")
        t += 0.1
        tr.step(make_snap(
            now=t, cluster_mph=44,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
        ))
        self.assertEqual(tr.consecutive_ack_timeouts, 0)

        # Now bus truly dies (cluster frozen at 44 forever) -> MUST stall after 3 timeouts
        for _ in range(60):
            t += 0.1
            tr.step(make_snap(
                now=t, cluster_mph=44,
                scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
            ))
        self.assertTrue(tr.ack_stalled)

    def test_late_ack_after_ack_timeout_does_not_clobber_saved(self) -> None:
        """Routes 24/25, 28 (watchlist #1): a press times out and is retried, then its ACK lands 40 ms later.
        That late -1 belongs to the timed-out press; reading it as a driver Set- clobbered saved 45 -> 30."""
        tr = SendingScheduler(DaemonConfig(ack_timeout_s=1.0, max_ack_timeout_retries=3))
        tr.step(make_snap(now=0.0, v_mph=25.0, cluster_mph=45))
        tr.down.owed.append(0.0)
        cmd = tr.step(make_snap(now=1.05, v_mph=25.0, cluster_mph=45))
        self.assertEqual(cmd.reason, "ack_timeout_retry_1")
        self.assertEqual(tr.pending_dec, 0)
        tr.step(make_snap(now=1.10, v_mph=25.0, cluster_mph=44))   # late ACK lands
        self.assertEqual(tr.v_cruise_saved_mph, 45)
        self.assertNotEqual(tr.saved_src, "driver")
        self.assertEqual(tr.down.late, 0)

    def test_physical_set_inc_multi_frame_does_not_overshoot_saved(self) -> None:
        cfg = DaemonConfig(driver_yield_s=1.0)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=1.0, v_mph=40, cluster_mph=45))
        # Physical Set+ lasts 2 RX frames while cluster updates 45 -> 46
        tr.step(make_snap(now=2.0, v_mph=40, cluster_mph=45, physical_rx_buttons=("set_inc",)))
        tr.step(make_snap(now=2.1, v_mph=40, cluster_mph=46, physical_rx_buttons=("set_inc",)))
        # After cooldown expires, saved_mph must settle to 46 (NOT 47!)
        cmd = tr.step(make_snap(now=3.5, v_mph=40, cluster_mph=46))
        self.assertIsNone(cmd.button)
        self.assertEqual(tr.v_cruise_saved_mph, 46)

    def test_physical_set_inc_yields_and_prevents_tug_of_war(self) -> None:
        cfg = DaemonConfig(driver_yield_s=2.0, enable_mtsc=True)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=1.0, cluster_mph=45))
        # Enter curve slowdown (persists 0.35 s)
        tr.step(make_snap(
            now=1.1, cluster_mph=45,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
        ))
        cmd = tr.step(make_snap(
            now=1.5, cluster_mph=45,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
        ))
        self.assertEqual(cmd.button, "set_dec")
        # Driver physically taps Set+ on steering wheel -> immediate yield & override
        cmd = tr.step(make_snap(
            now=1.6, cluster_mph=45, physical_rx_buttons=("set_inc",),
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
        ))
        self.assertIsNone(cmd.button)
        self.assertIn("physical_rx_yield", cmd.reason)
        # Cluster updates 45 -> 46 ~100 ms after physical Set+
        tr.step(make_snap(
            now=1.7, cluster_mph=46,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
        ))
        # Even after 2.0 s cooldown expires, still MUST NOT fight driver down during same curve
        cmd = tr.step(make_snap(
            now=4.0, cluster_mph=46,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
        ))
        self.assertIsNone(cmd.button)
        self.assertEqual(cmd.reason, "driver_overrode_slowdown")
        # Once curve ends, override clears cleanly
        cmd = tr.step(make_snap(
            now=5.0, cluster_mph=46,
            scc_map_enabled=True, scc_map_active=False, scc_map_v_target_ms=255.0,
        ))
        self.assertFalse(tr.override_slowdown_event)

    def test_phase3_lead_prebrake_and_antisurge(self) -> None:
        cfg = DaemonConfig(
            enable_mtsc=False, enable_vtsc=False,
            enable_lead_prebrake=True, enable_antisurge=True, **NO_FADE,
        )
        arb = TargetArbitrator(cfg)
        # Single-frame radar blip at t=1.0 -> filtered by 0.20s persistence
        dec0 = arb.compute(make_snap(
            now=1.0, v_mph=45, cluster_mph=45,
            lead_status=True, lead_d_rel_m=120.0, lead_v_ms=0.0,
        ), saved_mph=45)
        self.assertEqual(dec0.source, "cruise")
        # Real stopped car 120m ahead persisted -> triggers early smooth pre-brake
        dec = arb.compute(make_snap(
            now=1.25, v_mph=45, cluster_mph=45,
            lead_status=True, lead_d_rel_m=115.0, lead_v_ms=0.0,
        ), saved_mph=45)
        self.assertEqual(dec.source, "leadPrebrake")
        self.assertLess(dec.target_mph, 45)
        self.assertGreaterEqual(dec.target_mph, 15)

        # Steady car-following (saved=48, v=40, vLead=36, d=52m) -> MUST stay hands-off (no oscillation!)
        arb.reset()
        arb.compute(make_snap(
            now=3.0, v_mph=40, cluster_mph=48,
            lead_status=True, lead_d_rel_m=52.0, lead_v_ms=36.0 * MPH_TO_MS,
        ), saved_mph=48)
        dec_steady = arb.compute(make_snap(
            now=3.3, v_mph=40, cluster_mph=48,
            lead_status=True, lead_d_rel_m=51.0, lead_v_ms=36.0 * MPH_TO_MS,
        ), saved_mph=48)
        self.assertEqual(dec_steady.source, "cruise")

        # Hard-braking close lead (v=38, vLead=28, d=22m, saved=48) -> glides down to the lead speed, never below it
        arb.reset()
        t = 5.0
        dec_slow = arb.compute(make_snap(
            now=t, v_mph=38, cluster_mph=48,
            lead_status=True, lead_d_rel_m=22.0, lead_v_ms=28.0 * MPH_TO_MS,
        ), saved_mph=48)
        targets = []
        for _ in range(60):
            t = round(t + 0.1, 2)
            dec_slow = arb.compute(make_snap(
                now=t, v_mph=38, cluster_mph=48,
                lead_status=True, lead_d_rel_m=21.0, lead_v_ms=28.0 * MPH_TO_MS,
            ), saved_mph=48)
            targets.append(dec_slow.target_mph)
        self.assertEqual(dec_slow.source, "leadPrebrake")
        self.assertEqual(dec_slow.target_mph, 28)
        self.assertEqual(min(targets), 28)  # never below lead speed

        # Anti-surge: cruising 69 behind lead with set=76, turns on left blinker -> caps at 70 (+1 mph headroom)
        arb.reset()
        dec = arb.compute(make_snap(
            now=10.0, v_mph=69, cluster_mph=76, left_blinker=True,
            lead_status=True, lead_d_rel_m=30.0, lead_v_ms=69.0 * MPH_TO_MS,
        ), saved_mph=76)
        self.assertEqual(dec.source, "antiSurge")
        self.assertEqual(dec.target_mph, 70)
        # Blinker still on -> held at 70, no ramp yet
        dec_hold = arb.compute(make_snap(
            now=11.0, v_mph=69, cluster_mph=70, left_blinker=True,
            lead_status=True, lead_d_rel_m=30.0, lead_v_ms=69.0 * MPH_TO_MS,
        ), saved_mph=76)
        self.assertEqual(dec_hold.target_mph, 70)
        # Lead clears, blinker off -> steps gently +1 mph per step
        dec2 = arb.compute(make_snap(now=12.1, v_mph=69, cluster_mph=70, lead_status=False), saved_mph=76)
        self.assertEqual(dec2.target_mph, 71)

    def test_phase4_standstill_auto_resume(self) -> None:
        cfg = DaemonConfig(enable_auto_resume=True)
        tr = SendingScheduler(cfg)
        # Stopped behind stationary lead -> does NOT resume or step Set+ up
        cmd0 = tr.step(make_snap(
            now=1.0, v_mph=0.0, cluster_mph=30, standstill=True, cruise_standstill=True,
            lead_status=True, lead_d_rel_m=2.8, lead_v_ms=0.0,
        ))
        self.assertIsNone(cmd0.button)
        tr.v_cruise_saved_mph = 45
        cmd_hold = tr.step(make_snap(
            now=2.0, v_mph=0.0, cluster_mph=30, standstill=True, cruise_standstill=True,
            lead_status=True, lead_d_rel_m=2.8, lead_v_ms=0.0,
        ))
        self.assertIsNone(cmd_hold.button)
        self.assertEqual(cmd_hold.reason, "hold_at_standstill")

        # Stock openpilot cc_resume flips True when lead starts rolling -> Res+ dual_hold once that has lasted
        def go(now: float) -> ActionCommand:
            return tr.step(make_snap(
                now=now, v_mph=0.0, cluster_mph=30, standstill=True, cruise_standstill=True,
                cc_resume=True, lead_status=True, lead_d_rel_m=3.1, lead_v_ms=0.4,
            ))
        self.assertIsNone(go(3.65).button)
        cmd = go(4.0)
        self.assertEqual(cmd.button, "res")
        self.assertTrue(cmd.dual_hold)
        self.assertEqual(cmd.reason, "standstill_auto_resume:cc_resume")
        # Immediate next tick respects cooldown
        cmd2 = tr.step(make_snap(
            now=4.5, v_mph=0.0, cluster_mph=30, standstill=True, cruise_standstill=True,
            cc_resume=True, lead_status=True, lead_d_rel_m=4.0, lead_v_ms=1.5,
        ))
        self.assertIsNone(cmd2.button)

        # Fallback path: even without cc_resume, cruise_standstill + lead moving triggers Res+
        cmd3 = tr.step(make_snap(
            now=6.0, v_mph=0.0, cluster_mph=30, standstill=True, cruise_standstill=True,
            cc_resume=False, lead_status=True, lead_d_rel_m=5.0, lead_v_ms=1.0,
        ))
        self.assertEqual(cmd3.button, "res")
        self.assertEqual(cmd3.reason, "standstill_auto_resume:lead_departed")

    def test_vtsc_mid_curve_jitter_does_not_chatter_set_inc(self) -> None:
        cfg = DaemonConfig(enable_mtsc=False)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=1.0, v_mph=28, cluster_mph=28))
        # VTSC drops to 21, cluster steps down to 21, then VTSC jitters 21 -> 24 -> 22 -> 24
        tr.hold_target_mph = 21
        tr.last_reduction_t = 2.0
        tr.last_tx_t = 2.0
        tr.last_cluster_mph = 21
        for t, vt in [(2.3, 24.0), (2.6, 22.0), (2.9, 24.0)]:
            cmd = tr.step(make_snap(
                now=t, v_mph=21, cluster_mph=21,
                scc_vision_enabled=True, scc_vision_active=True, scc_vision_v_target_ms=vt * MPH_TO_MS,
            ))
            self.assertNotEqual(cmd.button, "set_inc", f"Chattered Set+ at t={t} on vtsc={vt}")

    def test_recovery_capped_behind_slow_traffic_and_during_low_speed_stop(self) -> None:
        cfg = DaemonConfig(enable_mtsc=False, enable_vtsc=False, enable_lead_prebrake=True)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=1.0, v_mph=47, cluster_mph=47))
        # Simulate already stepped down to 15 mph while crawling to a stop behind stopped lead
        tr.last_cluster_mph = 15
        cmd = tr.step(make_snap(
            now=5.0, v_mph=8.0, cluster_mph=15,
            lead_status=True, lead_d_rel_m=12.0, lead_v_ms=0.0,
        ))
        self.assertIsNone(cmd.button)
        self.assertEqual(cmd.reason, "recovery_capped_to_traffic")

        # Stuck behind a 26 mph lead with saved=47 -> cap recovery around 29 mph (never pump to 47)
        tr.last_cluster_mph = 29
        cmd2 = tr.step(make_snap(
            now=10.0, v_mph=26.0, cluster_mph=29,
            lead_status=True, lead_d_rel_m=22.0, lead_v_ms=26.0 * MPH_TO_MS,
        ))
        self.assertIsNone(cmd2.button)
        self.assertEqual(cmd2.reason, "recovery_capped_to_traffic")

        # Once lead clears -> immediately resumes recovering toward saved=47
        cmd3 = tr.step(make_snap(
            now=12.0, v_mph=26.0, cluster_mph=29,
            lead_status=False,
        ))
        self.assertEqual(cmd3.button, "set_inc")
        self.assertEqual(cmd3.target_mph, 47)

    def test_curve_exit_recovers_fully_to_42_without_38_trap(self) -> None:
        cfg = DaemonConfig(enable_mtsc=False, enable_vtsc=True, hold_release_delay_s=1.8)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=1.0, v_mph=42, cluster_mph=42))
        # VTSC slows 42 -> 35
        tr.hold_target_mph = 35
        tr.last_reduction_t = 5.0
        tr.last_tx_t = 5.0
        tr.last_cluster_mph = 35
        # Curve exits (VTSC off) -> must recover all the way to 42
        clus = 35
        t = 7.0  # > 1.8 s after last VTSC reduction
        for _ in range(30):
            cmd = tr.step(make_snap(
                now=t, v_mph=36, cluster_mph=clus,
                scc_vision_enabled=True, scc_vision_active=False, scc_vision_v_target_ms=255.0,
            ))
            if cmd.button == "set_inc":
                clus += 1
            t += 0.45
        self.assertEqual(clus, 42)

    def test_gas_pedal_override_mid_curve_recovers_to_saved(self) -> None:
        cfg = DaemonConfig(driver_yield_s=2.0, enable_mtsc=True)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=1.0, v_mph=46, cluster_mph=46))
        tr.hold_target_mph = 32
        tr.last_cluster_mph = 32
        # Driver presses gas to override curve slowdown
        tr.step(make_snap(
            now=2.0, v_mph=32, cluster_mph=32, gas_pressed=True,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=15.0 * MPH_TO_MS,
        ))
        # After 2 s yield cooldown, even while sccMap is still demanding 15, Set+ recovers toward 46 (never Set-)
        cmd = tr.step(make_snap(
            now=4.5, v_mph=38, cluster_mph=32, gas_pressed=False,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=15.0 * MPH_TO_MS,
        ))
        self.assertEqual(cmd.button, "set_inc")
        self.assertEqual(cmd.target_mph, 46)

    def test_vtsc_finicky_curve_holds_one_solid_target_and_ignores_1mph_noise(self) -> None:
        cfg = DaemonConfig(enable_mtsc=False, enable_vtsc=True)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=1.0, v_mph=42, cluster_mph=42))

        # 1 mph VTSC noise (41) -> MUST be completely ignored
        for i in range(6):
            cmd = tr.step(make_snap(
                now=2.0 + i * 0.1, v_mph=42, cluster_mph=42,
                scc_vision_enabled=True, scc_vision_active=True, scc_vision_v_target_ms=41.0 * MPH_TO_MS,
            ))
            self.assertIsNone(cmd.button)

        # Pulsing 2 mph curve (42 -> 40 with 0.1 s flicker gap, like 0000005b Curve #2) -> triggers cleanly!
        tr.step(make_snap(
            now=3.0, v_mph=42, cluster_mph=42,
            scc_vision_enabled=True, scc_vision_active=True, scc_vision_v_target_ms=40.0 * MPH_TO_MS,
        ))
        tr.step(make_snap(
            now=3.1, v_mph=42, cluster_mph=42,
            scc_vision_enabled=True, scc_vision_active=False, scc_vision_v_target_ms=255.0,
        ))
        cmd_2mph = tr.step(make_snap(
            now=3.2, v_mph=42, cluster_mph=42,
            scc_vision_enabled=True, scc_vision_active=True, scc_vision_v_target_ms=40.0 * MPH_TO_MS,
        ))
        self.assertEqual(cmd_2mph.button, "set_dec")

        # Real curve: VTSC asks 38 mph -> steps down cleanly 42 -> 38
        tr.reset()
        tr.step(make_snap(now=4.5, v_mph=42, cluster_mph=42))
        clus = 42
        t = 5.0
        for _ in range(25):
            cmd = tr.step(make_snap(
                now=t, v_mph=40, cluster_mph=clus, lat_accel_ms2=0.85,
                scc_vision_enabled=True, scc_vision_active=True, scc_vision_v_target_ms=38.0 * MPH_TO_MS,
            ))
            if cmd.button == "set_dec":
                clus -= 1
            t += 0.1
        self.assertEqual(clus, 38)

        # Brief 2.0 s VTSC dropout mid-bend (lat_accel = 0.9 > 0.75) -> holds 38 solidly, ZERO Set+ bounce
        for _ in range(20):
            cmd = tr.step(make_snap(
                now=t, v_mph=38, cluster_mph=clus, lat_accel_ms2=0.90,
                scc_vision_enabled=True, scc_vision_active=False, scc_vision_v_target_ms=255.0,
            ))
            self.assertIsNone(cmd.button)
            t += 0.1

        # Straighten out (lat_accel = 0.25) -> after 3.0 s curve hold, glides all the way back to 42
        for _ in range(60):
            cmd = tr.step(make_snap(
                now=t, v_mph=38, cluster_mph=clus, lat_accel_ms2=0.25,
                scc_vision_enabled=True, scc_vision_active=False, scc_vision_v_target_ms=255.0,
            ))
            if cmd.button == "set_inc":
                clus += 1
            t += 0.1
        self.assertEqual(clus, 42)


class TestSavedRestore(unittest.TestCase):
    """Res after a brake during a daemon slowdown restores the pre-slowdown speed.

    E4a (t = 1052.72): the daemon stepped the set speed 38 -> 22, the driver braked, and the Ford's own
    memory now holds the lowered value. E4c (t = 3403.5): braked at set speed 45 with no reduction; the Ford
    kept 45 itself, so nothing is captured.
    """

    def _brake_then(self, tr, t: float, clus: int, engage_buttons: tuple[str, ...], engage_cluster: int,
                    gap_s: float = 20.0) -> float:
        """Brake (engaged tick, then disengaged), wait gap_s disengaged, press buttons, engage."""
        tr.step(make_snap(now=t + 0.05, v_mph=30, cluster_mph=clus, brake_pressed=True))
        tr.step(make_snap(now=t + 0.10, v_mph=30, cluster_mph=clus, cruise_enabled=False))
        t2 = t + gap_s
        tr.step(make_snap(now=t2 - 0.5, v_mph=25, cluster_mph=clus, cruise_enabled=False))
        for i, b in enumerate(engage_buttons):
            tr.step(make_snap(now=t2 + i * 0.07, v_mph=25, cluster_mph=clus, cruise_enabled=False,
                              physical_rx_buttons=(b,)))
        t3 = t2 + 0.2
        tr.step(make_snap(now=t3, v_mph=25, cluster_mph=engage_cluster))
        return t3

    def test_memory_disabled_by_default(self) -> None:
        self.assertFalse(DaemonConfig().enable_saved_restore)
        tr = SendingScheduler(slowdown_cfg(enable_saved_restore=False))
        t, clus = slow_down(tr, 38, 27)
        self._brake_then(tr, t, clus, ("res",), clus)
        self.assertEqual(tr.v_cruise_saved_mph, 27)
        self.assertIsNone(tr.memory.mph)
        self.assertEqual(tr.events, [])

    def test_res_after_brake_during_reduction_restores(self) -> None:
        tr = SendingScheduler(slowdown_cfg())
        t, clus = slow_down(tr, 38, 27)
        self.assertEqual(clus, 27)
        self._brake_then(tr, t, clus, ("res",), clus)
        self.assertEqual(tr.v_cruise_saved_mph, 38)
        self.assertEqual(tr.saved_src, "memory")
        self.assertEqual([e["event"] for e in tr.events], ["saved_restore"])
        self.assertEqual(tr.events[0]["mem_mph"], 38)

    def test_restore_recovers_with_set_plus_and_never_overshoots(self) -> None:
        tr = SendingScheduler(slowdown_cfg())
        t, clus = slow_down(tr, 38, 27)
        t = self._brake_then(tr, t, clus, ("res",), clus)
        acks, ups = [], 0
        for _ in range(400):  # 20 s, MTSC demand gone: recovery clicks up after the 2 s driver yield
            t = round(t + 0.05, 2)
            for a in [a for a in acks if a[0] <= t]:
                clus += a[1]
                acks.remove(a)
            cmd = tr.step(make_snap(now=t, v_mph=clus, cluster_mph=clus))
            self.assertNotEqual(cmd.button, "set_dec")
            if cmd.button == "set_inc":
                ups += 1
                acks.append((t + 0.25, 1))
        self.assertEqual(clus, 38)
        self.assertEqual(ups, 11)

    def test_set_plus_engage_does_not_restore(self) -> None:
        """Set+ from disengaged means 'set my current speed' on the Ford: honour it, consume memory."""
        tr = SendingScheduler(slowdown_cfg())
        t, clus = slow_down(tr, 38, 27)
        self._brake_then(tr, t, clus, ("set_inc", "set_inc"), 21)
        self.assertEqual(tr.v_cruise_saved_mph, 21)
        self.assertIsNone(tr.memory.mph)
        self.assertIn("engage_without_restore:set_engage", [e.get("reason") for e in tr.events])

    def test_e4c_shape_captures_nothing(self) -> None:
        """Braking at the set speed (no daemon reduction): the Ford keeps 45 itself, nothing to restore."""
        tr = SendingScheduler(slowdown_cfg())
        tr.step(make_snap(now=0.0, v_mph=45, cluster_mph=45))
        tr.step(make_snap(now=1.0, v_mph=40, cluster_mph=45))
        self._brake_then(tr, 1.0, 45, ("res",), 45)
        self.assertIsNone(tr.memory.mph)
        self.assertEqual(tr.v_cruise_saved_mph, 45)
        self.assertNotIn("saved_restore", [e["event"] for e in tr.events])

    def test_cancel_clears_and_res_cannot_resurrect(self) -> None:
        tr = SendingScheduler(slowdown_cfg())
        t, clus = slow_down(tr, 38, 27)
        self._brake_then(tr, t, clus, ("cancel", "res"), clus)
        self.assertEqual(tr.v_cruise_saved_mph, 27)
        self.assertIsNone(tr.memory.mph)

    def test_memory_expires(self) -> None:
        tr = SendingScheduler(slowdown_cfg())
        t, clus = slow_down(tr, 38, 27)
        self._brake_then(tr, t, clus, ("res",), clus, gap_s=200.0)
        self.assertEqual(tr.v_cruise_saved_mph, 27)

    def test_res_landing_elsewhere_does_not_restore(self) -> None:
        """If Res does not resume to the set speed the Ford showed, the Ford's behavior is not what we
        assumed: do nothing rather than guess."""
        tr = SendingScheduler(slowdown_cfg())
        t, clus = slow_down(tr, 38, 27)
        self._brake_then(tr, t, clus, ("res",), 31)
        self.assertEqual(tr.v_cruise_saved_mph, 31)
        self.assertIn("engage_without_restore:res_landed_elsewhere", [e.get("reason") for e in tr.events])

    def test_memory_is_one_shot(self) -> None:
        tr = SendingScheduler(slowdown_cfg())
        t, clus = slow_down(tr, 38, 27)
        t = self._brake_then(tr, t, clus, ("res",), clus)
        self.assertEqual(tr.v_cruise_saved_mph, 38)
        # Brake again at once, before any recovery click: cluster 27 < saved 38, so this is a fresh capture,
        # not leftover memory -- and a Set+ engage must still not restore.
        t = self._brake_then(tr, t, clus, ("set_inc",), 26)
        self.assertEqual(tr.v_cruise_saved_mph, 26)
        self.assertIsNone(tr.memory.mph)

    def test_gas_while_disengaged_keeps_memory(self) -> None:
        """Driving on the gas between the brake and Res is ordinary driving, not a cancel."""
        tr = SendingScheduler(slowdown_cfg())
        t, clus = slow_down(tr, 38, 27)
        tr.step(make_snap(now=t + 0.05, v_mph=30, cluster_mph=clus, brake_pressed=True))
        for i in range(20):
            tr.step(make_snap(now=t + 1 + i, v_mph=33, cluster_mph=clus, cruise_enabled=False, gas_pressed=True))
        tr.step(make_snap(now=t + 25.0, v_mph=33, cluster_mph=clus, cruise_enabled=False, physical_rx_buttons=("res",)))
        tr.step(make_snap(now=t + 25.2, v_mph=33, cluster_mph=clus))
        self.assertEqual(tr.v_cruise_saved_mph, 38)

    def test_disengaged_set_plus_never_prefills_saved(self) -> None:
        """Without a remembered speed: engage tick straight after a disengaged Set+ must latch the engage speed, not the
        set speed the Ford was showing while disengaged (which would trigger a Set+ run back up to it)."""
        tr = SendingScheduler(DaemonConfig())
        tr.step(make_snap(now=0.0, v_mph=20, cluster_mph=45, cruise_enabled=False))
        tr.step(make_snap(now=0.1, v_mph=20, cluster_mph=45, cruise_enabled=False, physical_rx_buttons=("set_inc",)))
        tr.step(make_snap(now=0.2, v_mph=20, cluster_mph=21))
        self.assertEqual(tr.v_cruise_saved_mph, 21)

    def test_brake_and_disengage_on_the_same_tick_still_captures(self) -> None:
        tr = SendingScheduler(slowdown_cfg())
        t, clus = slow_down(tr, 38, 27)
        tr.step(make_snap(now=t + 0.05, v_mph=30, cluster_mph=clus, brake_pressed=True, cruise_enabled=False))
        self.assertEqual(tr.memory.mph, 38)


class TestDecisionLogging(unittest.TestCase):
    """What is logged about a decision. Logging changes none."""

    def test_last_decision_none_before_compute(self) -> None:
        cfg = DaemonConfig()
        tr = SendingScheduler(cfg)
        # Disengaged: returns before compute() -> the emitter must see null, not a stale tick.
        cmd = tr.step(make_snap(now=1.0, cluster_mph=0, cruise_enabled=False))
        self.assertIsNone(cmd.button)
        self.assertIsNone(tr.last_decision)
        # Physical button: also returns before compute().
        tr.step(make_snap(now=2.0, cluster_mph=45))
        cmd = tr.step(make_snap(now=2.1, cluster_mph=45, physical_rx_buttons=("set_inc",)))
        self.assertEqual(cmd.reason, "physical_rx_yield:set_inc")
        self.assertIsNone(tr.last_decision)

    def test_last_decision_populated_after_compute(self) -> None:
        cfg = DaemonConfig(enable_mtsc=True)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=1.0, cluster_mph=45))
        cmd = tr.step(make_snap(
            now=1.2, cluster_mph=45,
            scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS,
        ))
        self.assertIsNotNone(tr.last_decision)
        self.assertEqual(tr.last_decision.target_mph, cmd.target_mph)
        self.assertEqual(tr.last_decision.source, cmd.source)

    def test_candidate_units_mps(self) -> None:
        """The t = 3076.6 shape: 73.9 mph behind a 64.8 mph lead at 99 m -> 4.07 m/s, 24.4 s."""
        cfg = DaemonConfig(enable_lead_prebrake=True, lead_prebrake_max_v_mph=99)
        arb = TargetArbitrator(cfg)

        def snap(now: float) -> VehicleSnapshot:
            return make_snap(now=now, v_mph=73.9, cluster_mph=75, lead_status=True,
                             lead_d_rel_m=99.0, lead_v_ms=64.8 * MPH_TO_MS)

        first = arb.compute(snap(1.0), saved_mph=75)
        self.assertIsNotNone(first.candidate)          # recorded before the persistence filter
        self.assertEqual(first.source, "cruise")       # 0.20 s persistence not yet satisfied
        dec = arb.compute(snap(1.25), saved_mph=75)
        self.assertIsNotNone(dec.candidate)
        self.assertAlmostEqual(dec.candidate["v_rel_ms"], 4.07, delta=0.05)  # m/s, not mph
        self.assertAlmostEqual(dec.candidate["ttc_s"], 24.4, delta=0.5)
        self.assertEqual(dec.candidate["suppressed"], "ttc_gate")
        self.assertNotEqual(dec.source, "leadPrebrake")            # the far lead must not pre-brake

    def test_saved_src_covers_all_assignment_sites(self) -> None:
        cfg = DaemonConfig()
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=1.0, cluster_mph=45))
        self.assertEqual(tr.saved_src, "cluster")          # fresh engage latch
        tr.step(make_snap(now=1.1, cluster_mph=44, physical_rx_buttons=("set_dec",)))
        self.assertEqual(tr.saved_src, "driver")           # physical selection
        self.assertEqual(tr.v_cruise_saved_mph, 44)
        tr.step(make_snap(now=1.2, cluster_mph=39))          # unsolicited cluster drop
        self.assertEqual(tr.saved_src, "driver")
        self.assertEqual(tr.v_cruise_saved_mph, 39)
        tr.step(make_snap(now=1.3, cluster_mph=39, cruise_enabled=False))
        self.assertEqual(tr.saved_src, "none")             # reset() blanks the source
        self.assertIsNone(tr.v_cruise_saved_mph)


class TestAuditHardening(unittest.TestCase):
    """Boundary, I/O, rollback, staleness, and safety-interlock regressions."""

    @staticmethod
    def _fake_cereal():
        cs = SimpleNamespace(
            vEgo=60.0 * MPH_TO_MS,
            standstill=False,
            gasPressed=False,
            brakePressed=False,
            leftBlinker=False,
            rightBlinker=False,
            cruiseState=SimpleNamespace(enabled=True, available=True, standstill=False, speedCluster=60.0 * MPH_TO_MS),
        )
        cc = SimpleNamespace(enabled=True, cruiseControl=SimpleNamespace(resume=True, cancel=False))
        lp_sp = SimpleNamespace(
            smartCruiseControl=SimpleNamespace(
                map=SimpleNamespace(enabled=True, active=True, vTarget=45.0 * MPH_TO_MS),
                vision=SimpleNamespace(enabled=True, active=True, vTarget=40.0 * MPH_TO_MS, currentLateralAccel=1.1,
                                       state="entering", aTarget=-0.5, maxPredictedLateralAccel=2.0),
            )
        )
        rs = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=25.0, vLead=20.0 * MPH_TO_MS))
        return cs, cc, lp_sp, rs

    def test_cereal_staleness_tolerates_tx_block_and_fails_safe_on_timeout(self):
        cs, cc, lp_sp, rs = self._fake_cereal()
        fr = CerealFreshness()
        for svc in ("carState", "carControl", "longitudinalPlanSP", "radarState", "gap_18a"):
            fr.mark_updated(svc, 10.0)

        # 200 ms later (worst-case synchronous send_button block ~180 ms): still fresh -> no false reset!
        snap_ok = build_snapshot_from_cereal(10.20, cs, cc, lp_sp, rs, fr, 60, 2, False, 0, ())
        self.assertTrue(snap_ok.cruise_enabled)
        self.assertTrue(snap_ok.lead_status)
        self.assertTrue(snap_ok.scc_vision_enabled)
        self.assertEqual(snap_ok.gap_bars, 2)

        # Keep carState fresh at t=11.2, let radar/planner/gap go stale (> 1.0 s)
        fr.mark_updated("carState", 11.2)
        snap_stale_aux = build_snapshot_from_cereal(11.2, cs, cc, lp_sp, rs, fr, 60, 2, False, 0, ())
        self.assertTrue(snap_stale_aux.cruise_enabled)
        self.assertFalse(snap_stale_aux.cc_resume)
        self.assertFalse(snap_stale_aux.lead_status)
        self.assertEqual(snap_stale_aux.lead_d_rel_m, 255.0)
        self.assertFalse(snap_stale_aux.scc_vision_enabled)
        self.assertEqual(snap_stale_aux.scc_vision_v_target_ms, 255.0)
        self.assertEqual(snap_stale_aux.gap_bars, 0)

        # carState goes stale (> 0.5 s): fails safe to disengaged so transport resets cleanly
        snap_stale_cs = build_snapshot_from_cereal(11.8, cs, cc, lp_sp, rs, fr, 60, 2, False, 0, ())
        self.assertFalse(snap_stale_cs.cruise_enabled)
        self.assertEqual(snap_stale_cs.cluster_mph, 0)

    def test_cutin_cannot_bypass_gap_max_presses_failure_cooldown(self):
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True))
        presses = 0
        t = 0.0
        # Truck ignores every gap_toggle press during a continuous 16 s close highway cut-in.
        while t < 16.0:
            cmd = gc.step(make_snap(
                now=t, v_mph=65.0, cluster_mph=65, gap_bars=3,
                lead_status=True, lead_d_rel_m=16.0, lead_v_ms=65.0 * MPH_TO_MS,
            ))
            if cmd is not None:
                presses += 1
            t = round(t + 0.05, 2)
        self.assertEqual(presses, gc.cfg.gap_max_presses_per_change)

    def test_dry_run_conflicts_with_live_tx_and_rejects_unconfirmed_live(self):
        p = build_arg_parser()
        self.assertTrue(resolve_tx_mode(p.parse_args([])))
        self.assertTrue(resolve_tx_mode(p.parse_args(["--dry-run"])))
        self.assertFalse(resolve_tx_mode(p.parse_args(["--live-tx", "--confirm-tx"])))
        with self.assertRaises(SystemExit):
            resolve_tx_mode(p.parse_args(["--live-tx", "--confirm-tx", "--dry-run"]))
        with self.assertRaises(SystemExit):
            resolve_tx_mode(p.parse_args(["--live-tx"]))

    def test_a_press_that_does_not_go_out_is_not_counted(self):
        cfg = DaemonConfig(enable_mtsc=True, enable_saved_restore=True, enable_dynamic_gap=True,
                             curve_set_minus_interval_s=0.20)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=1.0, v_mph=45, cluster_mph=45))
        # First real Set- establishes a valid last_auto_dec_t = 1.25
        for t in (1.05, 1.15, 1.25):
            cmd = tr.step(make_snap(now=t, v_mph=45, cluster_mph=45, scc_map_enabled=True,
                                    scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS))
        self.assertEqual(cmd.button, "set_dec")
        first_dec_t = tr.last_auto_dec_t
        self.assertAlmostEqual(first_dec_t, 1.25)

        # The second Set- at t=1.50 doesn't go out: nothing is counted, and it is asked for again right away
        late = make_snap(now=1.50, v_mph=45, cluster_mph=45, scc_map_enabled=True,
                         scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS)
        for _ in range(3):
            self.assertEqual(PressScheduler.step(tr, late).button, "set_dec")
            self.assertEqual(tr.pending_dec, 1)
            self.assertAlmostEqual(tr.last_auto_dec_t, first_dec_t)
        self.assertEqual(tr.step(late).button, "set_dec")
        self.assertEqual(tr.pending_dec, 2)
        self.assertAlmostEqual(tr.last_auto_dec_t, 1.50)

        # Now physical cancel arrives inside send_button() -> on_physical_rx clears ALL credits, saved, and memory
        tr.memory.mph = 45
        tr.on_physical_rx(["cancel"], 1.55, True, 45)
        self.assertEqual(tr.pending_dec, 0)
        self.assertIsNone(tr.v_cruise_saved_mph)
        self.assertIsNone(tr.memory.mph)

        # The same for the follow gap
        gc = DynamicGapController(cfg)
        for now, presses in ((2.0, 1), (2.6, 2)):
            snap = make_snap(now=now, v_mph=25, cluster_mph=25, gap_bars=3)
            for _ in range(3):
                self.assertIsNotNone(gc.step(snap))
                self.assertEqual(gc._presses_in_transition, presses - 1)
            cmd = gc.step(snap)
            assert cmd is not None
            gc.sent(cmd, now)
            self.assertEqual((gc._presses_in_transition, gc._last_press_t), (presses, now))

    def test_a_confirmed_press_does_not_shorten_the_wait_for_the_next(self):
        """A press is confirmed on the same loop another one fails to go out: the next wait starts from the press still owed."""
        tr = PressScheduler(DaemonConfig(enable_mtsc=True, curve_set_minus_interval_s=0.20, ack_timeout_s=1.0))
        curve = {"scc_map_enabled": True, "scc_map_active": True, "scc_map_v_target_ms": 35.0 * MPH_TO_MS}
        for now in (1.0, 1.1, 1.2):
            cmd = tr.step(make_snap(now=now, v_mph=45, cluster_mph=45, **curve))
        self.assertEqual(cmd.button, "set_dec")
        tr.down.owed += [1.25, 1.85]
        self.assertEqual(tr.step(make_snap(now=1.95, v_mph=45, cluster_mph=44, **curve)).button, "set_dec")  # doesn't go out
        self.assertEqual(tr.down.owed, [1.85])
        self.assertNotIn("timeout", tr.step(make_snap(now=2.3, v_mph=45, cluster_mph=44, **curve)).reason)

    def test_unexplained_positive_delta_with_pending_inc_still_sets_override(self):
        tr = SendingScheduler(DaemonConfig(enable_mtsc=True))
        tr.step(make_snap(now=1.0, v_mph=45, cluster_mph=45))
        tr.hold_target_mph = 35
        tr.last_cluster_mph = 35
        tr.up.owed.append(1.9)
        # Cluster jumped +2 (1 acked + 1 unexplained driver tap above hold_target_mph)
        tr._reconcile_cluster_ack(37, 2.0)
        self.assertTrue(tr.override_slowdown_event)
        self.assertEqual(tr.pending_inc, 0)



    def test_stat_v_target_formatter_never_prints_570_when_unset(self):
        self.assertEqual(_fmt_v_target(True, 255.0), "1/-")
        self.assertEqual(_fmt_v_target(False, 255.0), "0/-")
        self.assertEqual(_fmt_v_target(True, 35.0 * MPH_TO_MS), "1/35")


if __name__ == "__main__":
    unittest.main()
