"""Slowing early for cars ahead, and what happens to the set speed afterwards."""
from __future__ import annotations

import itertools
import unittest
from bluepilot.aicbm.car_data import VehicleSnapshot
from bluepilot.aicbm.config import (
    AICBM_PREBRAKE_FEELS,
    AICBM_PREBRAKE_FEEL_PARAM,
    DaemonConfig,
    MPH_TO_MS,
    apply_aicbm_preset,
)
from bluepilot.aicbm.scheduler import TargetArbitrator, TargetDecision
from bluepilot.aicbm.tests.helpers import NO_FADE, SendingGapController, SendingScheduler, make_snap, slow_down, slowdown_cfg


class TestPrebrakeGates(unittest.TestCase):
    """TTC gate, ratchet persistence, gap floor. Each test encodes a measured failure."""

    @staticmethod
    def _arb() -> TargetArbitrator:
        return TargetArbitrator(DaemonConfig(enable_lead_prebrake=True, **NO_FADE))

    @staticmethod
    def _lead_snap(now: float, v_mph: float, d_m: float, lead_mph: float) -> VehicleSnapshot:
        return make_snap(now=now, v_mph=v_mph, cluster_mph=int(v_mph) + 1, lead_status=True,
                         lead_d_rel_m=d_m, lead_v_ms=lead_mph * MPH_TO_MS)

    def _after_persist(self, arb: TargetArbitrator, **kw) -> TargetDecision:
        arb.compute(self._lead_snap(1.0, **kw), saved_mph=75)
        return arb.compute(self._lead_snap(1.3, **kw), saved_mph=75)

    def test_ttc_gate_rejects_far_lead(self) -> None:
        """E1: 74 mph behind 65 mph at 99 m -> TTC 24 s, must not pre-brake."""
        arb = TargetArbitrator(DaemonConfig(enable_lead_prebrake=True, lead_prebrake_max_v_mph=99))
        dec = self._after_persist(arb, v_mph=73.9, d_m=99.0, lead_mph=64.8)
        self.assertNotEqual(dec.source, "leadPrebrake")
        self.assertIsNotNone(dec.candidate)
        self.assertEqual(dec.candidate["suppressed"], "ttc_gate")

    def test_ttc_gate_accepts_real_stop(self) -> None:
        dec = self._after_persist(self._arb(), v_mph=30.0, d_m=50.0, lead_mph=0.0)
        self.assertEqual(dec.source, "leadPrebrake")
        self.assertIsNone(dec.candidate["suppressed"])

    def test_ttc_gate_accepts_1264_shape(self) -> None:
        """Legit maximum in the log: 44.1 mph, d 69 m, lead 34.3 mph -> TTC 15.7 s."""
        dec = self._after_persist(self._arb(), v_mph=44.1, d_m=69.0, lead_mph=34.3)
        self.assertEqual(dec.source, "leadPrebrake")

    def test_single_tick_does_not_ratchet(self) -> None:
        """E2: one 0.2 s tick at a lower target must not become the retained speed."""
        cfg = DaemonConfig(enable_mtsc=True, max_burst=99, set_minus_interval_s=0.05)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=0.1, cluster_mph=45))
        for i in range(10):  # sustain 35 for 1.0 s -> latches
            tr.step(make_snap(now=0.2 + i * 0.1, cluster_mph=45, scc_map_enabled=True,
                              scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS))
        self.assertEqual(tr.hold_target_mph, 35)
        tr.step(make_snap(now=1.3, cluster_mph=45, scc_map_enabled=True,
                          scc_map_active=True, scc_map_v_target_ms=33.0 * MPH_TO_MS))
        self.assertEqual(tr.hold_target_mph, 35)  # the dip is not retained

    def test_rising_target_discards_deeper_dip(self) -> None:
        # Targets stay above the 30% curve cap for saved=45 (31 mph), so the cap cannot mask the test.
        cfg = DaemonConfig(enable_mtsc=True, max_burst=99, set_minus_interval_s=0.05)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=0.1, cluster_mph=45))
        for i in range(10):
            tr.step(make_snap(now=0.2 + i * 0.1, cluster_mph=45, scc_map_enabled=True,
                              scc_map_active=True, scc_map_v_target_ms=40.0 * MPH_TO_MS))
        self.assertEqual(tr.hold_target_mph, 40)
        tr.step(make_snap(now=1.3, cluster_mph=45, scc_map_enabled=True,
                          scc_map_active=True, scc_map_v_target_ms=34.0 * MPH_TO_MS))
        for i in range(8):  # demand rises to 36 (still below the 40 hold) and persists
            tr.step(make_snap(now=1.4 + i * 0.1, cluster_mph=45, scc_map_enabled=True,
                              scc_map_active=True, scc_map_v_target_ms=36.0 * MPH_TO_MS))
        self.assertEqual(tr.hold_target_mph, 36)  # 36 latched; the 34 dip was discarded

    def test_physical_set_plus_inside_window_sets_override(self) -> None:
        """The regression that would have shipped broken in Revision 1 of the plan."""
        cfg = DaemonConfig(enable_mtsc=True, max_burst=99, set_minus_interval_s=0.05)
        tr = SendingScheduler(cfg)
        tr.step(make_snap(now=0.1, cluster_mph=45))
        for i in range(4):  # reduction active, hold not yet latched (0.5 s window)
            tr.step(make_snap(now=0.2 + i * 0.1, cluster_mph=45, scc_map_enabled=True,
                              scc_map_active=True, scc_map_v_target_ms=35.0 * MPH_TO_MS))
        self.assertIsNone(tr.hold_target_mph)
        tr.step(make_snap(now=0.7, cluster_mph=45, physical_rx_buttons=("set_inc",)))
        self.assertTrue(tr.override_slowdown_event)  # driver wins even before the latch

    def test_gap_no_press_below_floor(self) -> None:
        """E3: rain boost wanted a bar change at 10 mph; it must be refused."""
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True))
        cmd = gc.step(make_snap(now=1.0, v_mph=10.0, cluster_mph=10, gap_bars=3, wiper_stat=4))
        self.assertIsNone(cmd)

    def test_gap_press_above_floor(self) -> None:
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True))
        cmd = gc.step(make_snap(now=1.0, v_mph=20.0, cluster_mph=20, gap_bars=3, wiper_stat=4))
        self.assertIsNotNone(cmd)
        self.assertEqual(cmd.button, "gap_toggle")


class TestPrebrakeAndDriverPriority(unittest.TestCase):
    """Regressions for AUDIT-20261213-ICBM-B1B4-01 findings 1, 2, 3 and 5."""

    @staticmethod
    def _mtsc(now: float, tgt_mph: float | None, cluster_mph: int = 45, **kw) -> VehicleSnapshot:
        if tgt_mph is None:
            return make_snap(now=now, cluster_mph=cluster_mph, **kw)
        return make_snap(now=now, cluster_mph=cluster_mph, scc_map_enabled=True, scc_map_active=True,
                         scc_map_v_target_ms=tgt_mph * MPH_TO_MS, **kw)

    def test_single_tick_after_latch_never_ratchets(self) -> None:
        """Findings 1 + 3: a one-tick dip must not latch however long the hold has been sitting.

        The original test dipped 0.4 s after the latch, inside the re-opened window, so it could not see
        the window aging while demand sat at the hold. Sweep the delay across and well past 0.5 s.
        """
        for delay in (0.2, 0.4, 0.6, 1.0, 2.0, 5.0):
            with self.subTest(delay_after_latch_s=delay):
                cfg = DaemonConfig(enable_mtsc=True, max_burst=99, set_minus_interval_s=0.05)
                tr = SendingScheduler(cfg)
                tr.step(self._mtsc(0.0, None))
                t, latch_t = 0.0, None
                while latch_t is None:
                    t = round(t + 0.05, 2)
                    tr.step(self._mtsc(t, 38))
                    if tr.hold_target_mph == 38:
                        latch_t = t
                while t < round(latch_t + delay - 0.05, 2):
                    t = round(t + 0.05, 2)
                    tr.step(self._mtsc(t, 38))
                tr.step(self._mtsc(round(t + 0.05, 2), 34))   # one 50 ms tick, above the 31 mph curve cap
                self.assertEqual(tr.hold_target_mph, 38)

    def test_sustained_dip_after_long_hold_still_latches(self) -> None:
        """The fix must not stop a real second step from latching."""
        cfg = DaemonConfig(enable_mtsc=True, max_burst=99, set_minus_interval_s=0.05,
                             curve_below_limit_mph=99, curve_below_current_mph=99)
        tr = SendingScheduler(cfg)
        tr.step(self._mtsc(0.0, None))
        t = 0.0
        while t < 4.0:
            t = round(t + 0.05, 2)
            tr.step(self._mtsc(t, 38))
        self.assertEqual(tr.hold_target_mph, 38)
        for _ in range(12):   # 0.6 s at 34
            t = round(t + 0.05, 2)
            tr.step(self._mtsc(t, 34))
        self.assertEqual(tr.hold_target_mph, 34)

    def test_gas_inside_window_sets_override(self) -> None:
        """Finding 2: the gas twin of test_physical_set_plus_inside_window_sets_override."""
        cfg = DaemonConfig(enable_mtsc=True, max_burst=99, set_minus_interval_s=0.05)
        tr = SendingScheduler(cfg)
        tr.step(self._mtsc(0.1, None))
        for i in range(4):  # reduction active, hold not yet latched (0.5 s window)
            tr.step(self._mtsc(0.2 + i * 0.1, 35))
        self.assertIsNone(tr.hold_target_mph)
        tr.step(self._mtsc(0.7, 35, gas_pressed=True))
        self.assertTrue(tr.override_slowdown_event)

    def test_gas_inside_window_never_resumes_set_minus(self) -> None:
        """Finding 2, end to end: after the gas yield expires, recover to saved; never pull back down."""
        cfg = DaemonConfig(enable_mtsc=True)
        tr = SendingScheduler(cfg)
        tr.step(self._mtsc(0.0, None))
        clus, t, acks = 45, 0.0, []
        buttons = []
        while t < 6.0:
            t = round(t + 0.05, 2)
            for a in [a for a in acks if a[0] <= t]:
                clus += a[1]
                acks.remove(a)
            cmd = tr.step(self._mtsc(t, 36, cluster_mph=clus, gas_pressed=0.45 <= t < 0.9))
            if cmd.button in ("set_dec", "set_inc"):
                buttons.append((t, cmd.button))
                acks.append((t + 0.25, -1 if cmd.button == "set_dec" else 1))
        self.assertNotIn("set_dec", [b for tt, b in buttons if tt >= 0.9])
        self.assertEqual(clus, 45)

    def test_gap_floor_crossings_cannot_bypass_press_cap(self) -> None:
        """Finding 5: 14.5 <-> 15.5 mph every second with a truck that ignores presses.

        Before the fix every crossing restarted the transition: 78 presses in 60 s against 12 for the
        same truck at a steady 15.5 mph, where the 6-press cap and its 30 s cooldown engage.
        """
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True))
        presses, t = 0, 0.0
        while t < 60.0:
            v = 15.5 if int(t) % 2 == 0 else 14.5
            if gc.step(make_snap(now=t, v_mph=v, cluster_mph=20, gap_bars=1, wiper_stat=4)) is not None:
                presses += 1
            t = round(t + 0.05, 2)
        self.assertLessEqual(presses, 6)

    def test_gap_floor_hysteresis(self) -> None:
        """Below 15 mph stops presses; they resume only at >= 18 mph (15 + 3)."""
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True, gap_change_cooldown_s=0.0))
        self.assertIsNone(gc.step(make_snap(now=1.0, v_mph=12.0, cluster_mph=20, gap_bars=3, wiper_stat=4)))
        self.assertIsNone(gc.step(make_snap(now=2.0, v_mph=17.0, cluster_mph=20, gap_bars=3, wiper_stat=4)))
        cmd = gc.step(make_snap(now=3.0, v_mph=18.0, cluster_mph=20, gap_bars=3, wiper_stat=4))
        self.assertIsNotNone(cmd)
        self.assertEqual(cmd.button, "gap_toggle")


class TestRecoveryBehindALead(unittest.TestCase):
    """From a drive on 2026-12-13: recovery during a closing lead, and capture-per-frame."""

    @staticmethod
    def _reduced(**kw) -> tuple[SendingScheduler, float, int]:
        cfg = {"enable_mtsc": True, "enable_lead_prebrake": True}
        cfg.update(kw)
        tr = SendingScheduler(DaemonConfig(**cfg))
        t, clus = slow_down(tr, 38, 27)
        return tr, t, clus

    @staticmethod
    def _follow(tr, t: float, clus: int, v_rel_ms: float, d_m: float = 30.0, secs: float = 4.0) -> list:
        """Follow a lead closing at v_rel_ms; no prebrake demand (v_rel < 2.5 m/s). Returns the commands."""
        v = 30.0
        out = []
        for _ in range(int(secs / 0.05)):
            t = round(t + 0.05, 2)
            out.append(tr.step(make_snap(now=t, v_mph=v, cluster_mph=clus, lead_status=True, lead_d_rel_m=d_m,
                                         lead_v_ms=v * MPH_TO_MS - v_rel_ms)))
        return out

    def test_no_set_plus_while_closing_on_a_lead_inside_the_ttc_gate(self) -> None:
        """941.2 shape: saved above cluster, lead 30 m ahead closing 2 m/s (TTC 15 s), no prebrake demand."""
        tr, t, clus = self._reduced()
        cmds = self._follow(tr, t, clus, v_rel_ms=2.0)
        self.assertNotIn("set_inc", [c.button for c in cmds])
        self.assertIn("recovery_held_closing_lead", [c.reason for c in cmds])
        self.assertTrue(all(c.source != "leadPrebrake" for c in cmds))

    def test_pre_fix_behavior_sent_set_plus(self) -> None:
        """Same drive with the hold disabled: the Set+ that drive logged goes out (proves the test bites)."""
        tr, t, clus = self._reduced(recovery_hold_lead_ttc_s=0.0)
        self.assertIn("set_inc", [c.button for c in self._follow(tr, t, clus, v_rel_ms=2.0)])

    def test_recovery_resumes_once_the_lead_stops_closing(self) -> None:
        tr, t, clus = self._reduced()
        self.assertIn("set_inc", [c.button for c in self._follow(tr, t, clus, v_rel_ms=-1.0)])

    def test_far_lead_outside_the_gate_does_not_hold_recovery(self) -> None:
        """Lead 100 m ahead closing 2 m/s = TTC 50 s: not a reason to hold."""
        tr, t, clus = self._reduced()
        self.assertIn("set_inc", [c.button for c in self._follow(tr, t, clus, v_rel_ms=2.0, d_m=100.0)])

    def test_one_saved_capture_per_brake_press(self) -> None:
        """One drive logged 11 and 26 identical saved_capture rows for single brake presses."""
        tr = SendingScheduler(slowdown_cfg())
        t, clus = slow_down(tr, 38, 27)
        events = []
        for i in range(10):
            tr.step(make_snap(now=t + 0.01 * (i + 1), v_mph=30, cluster_mph=clus, brake_pressed=True))
            events += tr.events
        self.assertEqual([e["event"] for e in events], ["saved_capture"])
        self.assertEqual(tr.memory.mph, 38)


class TestPrebrakeFeel(unittest.TestCase):
    """Pre-brake feel: 22 s TTC gate (was 18) and a glided target instead of a step straight to v_safe."""

    @staticmethod
    def _snap(now: float, v_mph: float, d_m: float, lead_mph: float, saved_mph: int = 48) -> VehicleSnapshot:
        return make_snap(now=now, v_mph=v_mph, cluster_mph=saved_mph, lead_status=True,
                         lead_d_rel_m=d_m, lead_v_ms=lead_mph * MPH_TO_MS)

    def test_gate_admits_a_real_closure_between_18_and_22_s_ttc(self) -> None:
        """13.jsonl 1084.83: 43.9 mph, d 66 m, lead 36.9 mph -> TTC 21.0 s; the old 18 s gate refused it."""
        arb = TargetArbitrator(DaemonConfig(enable_lead_prebrake=True, **NO_FADE))
        arb.compute(self._snap(1.0, 43.9, 66.0, 36.9), saved_mph=48)
        dec = arb.compute(self._snap(1.3, 43.9, 66.0, 36.9), saved_mph=48)
        self.assertEqual(dec.source, "leadPrebrake")
        old = TargetArbitrator(DaemonConfig(enable_lead_prebrake=True, lead_prebrake_max_ttc_s=18.0, **NO_FADE))
        old.compute(self._snap(1.0, 43.9, 66.0, 36.9), saved_mph=48)
        dec_old = old.compute(self._snap(1.3, 43.9, 66.0, 36.9), saved_mph=48)
        self.assertEqual(dec_old.source, "cruise")
        self.assertEqual(dec_old.candidate["suppressed"], "ttc_gate")

    def test_target_glides_instead_of_stepping_to_v_safe(self) -> None:
        """13.jsonl 1086.3 shape: saved 48, 43.7 mph, d 66 m, lead 33 mph -> the old first target was 37."""
        arb = TargetArbitrator(DaemonConfig(enable_lead_prebrake=True, **NO_FADE))
        arb.compute(self._snap(1.0, 43.7, 66.0, 33.0), saved_mph=48)
        dec = arb.compute(self._snap(1.3, 43.7, 66.0, 33.0), saved_mph=48)
        self.assertEqual(dec.source, "leadPrebrake")
        self.assertEqual(dec.target_mph, 47)  # one press, not the v_safe step to 37
        t = 1.3
        targets = []
        for _ in range(60):  # 3 s at 50 ms
            t = round(t + 0.05, 3)
            targets.append(arb.compute(self._snap(t, 43.7, 66.0, 33.0), saved_mph=48).target_mph)
        self.assertGreater(targets[19], 41)  # after 1 s: ~4 mph trimmed (rate ~3.7 mph/s), not 11
        self.assertTrue(all(a - b <= 1 for a, b in itertools.pairwise(targets)))  # never more than one press per tick

    def test_glide_falls_faster_when_more_decel_is_needed(self) -> None:
        """Hard closure (a_req ~4.7) scales the rate up, so the target still gets down quickly."""
        arb = TargetArbitrator(DaemonConfig(enable_lead_prebrake=True, **NO_FADE))
        dec = arb.compute(self._snap(1.0, 38.0, 22.0, 28.0), saved_mph=48)
        t = 1.0
        for _ in range(20):  # 1 s at 50 ms
            t = round(t + 0.05, 3)
            dec = arb.compute(self._snap(t, 38.0, 22.0, 28.0), saved_mph=48)
        self.assertEqual(dec.source, "leadPrebrake")
        self.assertLessEqual(dec.target_mph, 39)  # ~10 mph in under a second at a_req ~4.7

    def test_glide_restarts_from_the_saved_speed_after_a_gap(self) -> None:
        """Demand ending resets the glide, so a second closure at the saved speed starts one press below it."""
        arb = TargetArbitrator(DaemonConfig(enable_lead_prebrake=True, **NO_FADE))
        arb.compute(self._snap(1.0, 43.7, 66.0, 33.0), saved_mph=48)
        arb.compute(self._snap(1.3, 43.7, 66.0, 33.0), saved_mph=48)
        arb.compute(make_snap(now=1.5, v_mph=43.7, cluster_mph=48), saved_mph=48)  # lead gone
        arb.compute(self._snap(2.0, 43.7, 66.0, 33.0), saved_mph=48)
        dec = arb.compute(self._snap(2.3, 43.7, 66.0, 33.0), saved_mph=48)
        self.assertEqual(dec.source, "leadPrebrake")
        self.assertEqual(dec.target_mph, 47)

    @staticmethod
    def _lowered_snap(now: float, cluster_mph: int, lead_mph: float = 49.0) -> VehicleSnapshot:
        """2026-12-21 drive: 54.9 mph, saved 75, set speed already 64, lead 35 m ahead at 49 mph."""
        return make_snap(now=now, v_mph=54.9, cluster_mph=cluster_mph, lead_status=True,
                         lead_d_rel_m=35.0, lead_v_ms=lead_mph * MPH_TO_MS)

    def test_glide_starts_from_a_set_speed_already_below_saved(self) -> None:
        """Starting at saved - 1 = 74 left Set- waiting 2.6 s for the ramp to fall past the 64 mph set speed."""
        arb = TargetArbitrator(DaemonConfig(enable_lead_prebrake=True, **NO_FADE))
        arb.compute(self._lowered_snap(1.0, 64), saved_mph=75)
        dec = arb.compute(self._lowered_snap(1.3, 64), saved_mph=75)
        self.assertEqual(dec.source, "leadPrebrake")
        self.assertEqual(dec.target_mph, 63)  # one press below the set speed, still not a step to 49

    def test_glide_from_a_lowered_set_speed_keeps_its_rate_and_floor(self) -> None:
        arb = TargetArbitrator(DaemonConfig(enable_lead_prebrake=True, **NO_FADE))
        arb.compute(self._lowered_snap(1.0, 64), saved_mph=75)
        t, targets = 1.2, []
        for _ in range(120):  # 6 s at 50 ms
            t = round(t + 0.05, 3)
            targets.append(arb.compute(self._lowered_snap(t, 64), saved_mph=75).target_mph)
        self.assertEqual(targets[0], 63)
        self.assertTrue(all(0 <= a - b <= 1 for a, b in itertools.pairwise(targets)))
        self.assertGreaterEqual(targets[20], 56)  # after 1 s: ~6 mph trimmed at most
        self.assertEqual(targets[-1], 49)  # settles at the lead's speed, never below it

    def test_glide_start_ignores_a_set_speed_above_saved_or_unknown(self) -> None:
        for cluster in (78, 0):
            with self.subTest(cluster=cluster):
                arb = TargetArbitrator(DaemonConfig(enable_lead_prebrake=True, **NO_FADE))
                arb.compute(self._lowered_snap(1.0, cluster), saved_mph=75)
                self.assertEqual(arb.compute(self._lowered_snap(1.3, cluster), saved_mph=75).target_mph, 74)

    def test_lowered_set_speed_starts_at_once_in_every_feel_preset(self) -> None:
        for idx in AICBM_PREBRAKE_FEELS:
            with self.subTest(feel=idx):
                cfg = DaemonConfig(enable_lead_prebrake=True, **NO_FADE)
                apply_aicbm_preset(cfg, AICBM_PREBRAKE_FEEL_PARAM, idx)
                arb = TargetArbitrator(cfg)
                arb.compute(self._lowered_snap(1.0, 64), saved_mph=75)
                self.assertEqual(arb.compute(self._lowered_snap(1.3, 64), saved_mph=75).target_mph, 63)


class LeadAccelPrebrakeReleaseTests(unittest.TestCase):
    """Guarded accelerating-lead pre-brake release & fast recovery (green-light pull-away)."""

    @staticmethod
    def _snap(
        now: float,
        v_mph: float,
        clus: int,
        d_m: float,
        v_lead_mph: float,
        a_lead_ms2: float = 0.0,
        track_id: int = 1,
        lead_status: bool = True,
    ) -> VehicleSnapshot:
        return VehicleSnapshot(
            now=now,
            v_ego_ms=v_mph * MPH_TO_MS,
            cluster_mph=clus,
            cruise_enabled=True,
            cruise_available=True,
            standstill=False,
            gas_pressed=False,
            brake_pressed=False,
            left_blinker=False,
            right_blinker=False,
            op_engaged=True,
            car_data_valid=True,
            radar_ok=True,
            lead_status=lead_status,
            lead_d_rel_m=d_m,
            lead_v_ms=v_lead_mph * MPH_TO_MS,
            lead_a_ms2=a_lead_ms2,
            lead_track_id=track_id,
        )

    def test_green_light_pull_away_releases_prebrake_and_recovers_fast(self) -> None:
        cfg = DaemonConfig(enable_vtsc=False, enable_lead_prebrake=True, **NO_FADE)
        tp = SendingScheduler(cfg)
        t = 0.0
        clus = 48
        tp.step(self._snap(t, 47.0, clus, 120.0, 46.0, 0.0))

        # Pre-brake walks cluster down behind slowing lead
        for _ in range(55):
            t = round(t + 0.1, 2)
            cmd = tp.step(self._snap(t, 36.0, clus, 48.0, 19.0, -0.8))
            if cmd.button == "set_dec":
                clus -= 1
        self.assertLess(clus, 30)
        self.assertEqual(tp.hold_source, "leadPrebrake")
        last_dec_t = tp.last_auto_dec_t

        # Light turns green: lead accelerates at +0.75 m/s^2 at 47..44 m, approaching ego speed
        inc_cmds = []
        for i in range(18):
            t = round(t + 0.1, 2)
            v_lead_mph = 23.0 + i * 0.6
            cmd = tp.step(self._snap(t, 28.0, clus, 47.0 - i * 0.15, v_lead_mph, 0.75))
            if cmd.button == "set_dec":
                clus -= 1
                last_dec_t = tp.last_auto_dec_t
            elif cmd.button == "set_inc":
                inc_cmds.append((t, cmd))
                clus += 1
        # Must start recovering well inside the normal 3.0 s recovery_dwell window
        self.assertTrue(inc_cmds, "expected fast recovery set_inc on accelerating lead")
        first_t, first_cmd = inc_cmds[0]
        self.assertLess(first_t - last_dec_t, cfg.recovery_dwell_s)
        self.assertGreaterEqual(first_t - last_dec_t, cfg.lead_accel_min_dec_gap_s - 1e-6)
        self.assertEqual(first_cmd.reason, "recover_lead_accel")
        # Must remain capped near traffic speed (never jumping straight to saved=48 while d=38 m)
        self.assertLess(first_cmd.target_mph, 48)

    def test_single_frame_radar_spike_and_stopped_car_jitter_do_not_release(self) -> None:
        cfg = DaemonConfig(enable_vtsc=False, enable_lead_prebrake=True)
        arb = TargetArbitrator(cfg)
        t = 0.0
        # Establish active prebrake behind slowing car
        for _ in range(5):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 32.0, 40, 45.0, 18.0, -0.6), saved_mph=45)
        self.assertEqual(dec.source, "leadPrebrake")

        # Single-frame +1.22 m/s^2 radar glitch (0000003c seg 27 pattern): EMA stays below threshold
        t = round(t + 0.1, 2)
        dec = arb.compute(self._snap(t, 32.0, 40, 44.0, 18.0, 1.22), saved_mph=45)
        self.assertFalse(dec.lead_pulling_away)
        self.assertEqual(dec.source, "leadPrebrake")

        # Stopped-car radar jitter (v_lead=2.5 mph < 6.7 mph floor, 0000003c seg 30 pattern): never projects
        arb.reset()
        t = 10.0
        for _ in range(15):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 27.0, 23, 52.0, 2.5, 0.50), saved_mph=42)
        self.assertFalse(dec.lead_pulling_away)
        self.assertEqual(dec.source, "leadPrebrake")

    def test_cutin_track_swap_distance_jump_and_speed_drop_reset_ema(self) -> None:
        cfg = DaemonConfig(enable_vtsc=False, enable_lead_prebrake=True)
        arb = TargetArbitrator(cfg)
        t = 0.0
        # Build up strong positive EMA on track 10 pulling away
        for _ in range(20):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 28.0, 22, 40.0, 26.0, 1.0, track_id=10), saved_mph=48)
        self.assertTrue(dec.lead_pulling_away)
        self.assertGreater(arb.prebrake._accel_ms2, 0.7)

        # Case 1: radarTrackId swaps to new car (track 11) even at identical d and positive raw aLeadK
        t = round(t + 0.1, 2)
        dec = arb.compute(self._snap(t, 28.0, 22, 40.0, 26.0, 0.8, track_id=11), saved_mph=48)
        self.assertFalse(dec.lead_pulling_away)
        self.assertLessEqual(arb.prebrake._accel_ms2, 0.0)

        # Rebuild positive EMA on track 11
        for _ in range(20):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 28.0, 22, 40.0, 26.0, 1.0, track_id=11), saved_mph=48)
        self.assertTrue(dec.lead_pulling_away)

        # Case 2: sudden distance jump > 5 m (cut-in) resets EMA
        t = round(t + 0.1, 2)
        dec = arb.compute(self._snap(t, 28.0, 22, 33.0, 26.0, 0.8, track_id=11), saved_mph=48)
        self.assertFalse(dec.lead_pulling_away)
        self.assertLessEqual(arb.prebrake._accel_ms2, 0.0)

        # Rebuild positive EMA again
        for _ in range(20):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 28.0, 22, 33.0, 26.0, 1.0, track_id=11), saved_mph=48)
        self.assertTrue(dec.lead_pulling_away)

        # Case 3: single-tick v_lead drop > 2 m/s (~4.5 mph) resets EMA
        t = round(t + 0.1, 2)
        dec = arb.compute(self._snap(t, 28.0, 22, 32.0, 20.0, 0.6, track_id=11), saved_mph=48)
        self.assertFalse(dec.lead_pulling_away)
        self.assertLessEqual(arb.prebrake._accel_ms2, 0.0)

    def test_false_green_abort_drops_fast_via_asymmetric_ema(self) -> None:
        cfg = DaemonConfig(enable_vtsc=False, enable_lead_prebrake=True)
        arb = TargetArbitrator(cfg)
        t = 0.0
        for _ in range(20):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 28.0, 22, 38.0, 26.0, 1.0), saved_mph=48)
        self.assertTrue(dec.lead_pulling_away)

        # Lead abruptly lets off (0.0 m/s^2) then brakes (-1.5 m/s^2): fast tau_down=0.10 s drops it immediately
        t = round(t + 0.1, 2)
        dec = arb.compute(self._snap(t, 28.0, 22, 38.0, 25.0, -1.5), saved_mph=48)
        self.assertFalse(dec.lead_pulling_away)
        self.assertLess(arb.prebrake._accel_ms2, 0.0)

    def test_close_range_and_low_raw_ttc_never_fast_release(self) -> None:
        cfg = DaemonConfig(enable_vtsc=False, enable_lead_prebrake=True, **NO_FADE)
        arb = TargetArbitrator(cfg)
        t = 0.0
        # Inside 25 m (d=20 m): must never project or set lead_pulling_away even with strong +aLeadK
        for _ in range(20):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 30.0, 24, 20.0, 20.0, 1.0), saved_mph=45)
        self.assertFalse(dec.lead_pulling_away)
        self.assertEqual(dec.source, "leadPrebrake")

        # Outside 25 m (d=30 m) but hard closing (raw TTC = 30 / 8.94 = 3.35 s < 5.0 s): never releases
        arb.reset()
        t = 10.0
        for _ in range(20):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 45.0, 45, 30.0, 25.0, 1.0), saved_mph=45)
        self.assertFalse(dec.lead_pulling_away)
        self.assertEqual(dec.source, "leadPrebrake")

    def test_min_dec_gap_blocks_instant_reversal(self) -> None:
        cfg = DaemonConfig(enable_vtsc=False, enable_lead_prebrake=True, **NO_FADE)
        tp = SendingScheduler(cfg)
        t = 0.0
        clus = 48
        tp.step(self._snap(t, 45.0, clus, 120.0, 45.0, 0.0))
        # Drive cluster down below ego/lead speed via pre-brake so recovery has headroom
        for _ in range(60):
            t = round(t + 0.1, 2)
            cmd = tp.step(self._snap(t, 32.0, clus, 42.0, 16.0, -0.8))
            if cmd.button == "set_dec":
                clus -= 1
        self.assertLess(clus, 26)
        last_dec_t = tp.last_auto_dec_t

        # Force positive EMA already warmed up and lead pulling away, but < 0.8 s since last_dec
        tp.arbitrator.prebrake._accel_ms2 = 0.8
        tp.arbitrator.prebrake._accel_t = t
        tp.arbitrator.prebrake._prev_d_m = 38.0
        tp.arbitrator.prebrake._prev_v_ms = 26.0 * MPH_TO_MS
        tp.arbitrator.prebrake._prev_track_id = 1
        t = round(last_dec_t + 0.4, 2)
        cmd = tp.step(self._snap(t, 28.0, clus, 38.0, 26.0, 0.8))
        self.assertIsNone(cmd.button)
        self.assertEqual(cmd.reason, "recovery_dwell")

        # Once >= 0.8 s since last_dec, fast recovery fires immediately
        t = round(last_dec_t + 0.9, 2)
        cmd = tp.step(self._snap(t, 28.0, clus, 38.0, 26.0, 0.8))
        self.assertEqual(cmd.button, "set_inc")
        self.assertEqual(cmd.reason, "recover_lead_accel")


if __name__ == "__main__":
    unittest.main()


class TestHighwayLeavesLeadsToAcc(unittest.TestCase):
    """From a drive on 2026-12-31: a car 75 m ahead, 10-13 mph slower, took the set speed from 75 to 56, and it was
    slow to come back. From lead_prebrake_max_v_mph up, a car ahead no longer moves the set speed."""

    @staticmethod
    def _drive(tr, secs: float, clus: int, v_mph, lead=None, t: float = 0.0, **kw) -> tuple[float, int, list]:
        """0.05 s steps, presses confirmed after 0.1 s. v_mph and lead (d_m, lead_mph) are functions of the time."""
        acks: list = []
        tx: list = []
        for _ in range(round(secs / 0.05)):
            t = round(t + 0.05, 2)
            while acks and acks[0][0] <= t:
                clus += acks.pop(0)[1]
            if lead:
                d_m, lead_mph = lead(t)
                kw |= {"lead_status": True, "lead_d_rel_m": d_m, "lead_v_ms": lead_mph * MPH_TO_MS}
            cmd = tr.step(make_snap(now=t, v_mph=v_mph(t), cluster_mph=clus, **kw))
            if cmd.button in ("set_dec", "set_inc"):
                acks.append((t + 0.1, -1 if cmd.button == "set_dec" else 1))
                tx.append((t, cmd.button))
        return t, clus + sum(a[1] for a in acks), tx

    @staticmethod
    def _tr(**kw) -> SendingScheduler:
        return SendingScheduler(DaemonConfig(enable_lead_prebrake=True, **kw))

    def test_a_slower_car_leaves_the_highway_set_speed_alone(self) -> None:
        for lead in ((75.0, 62.0), (45.0, 58.0), (100.0, 0.0)):
            _, clus, tx = self._drive(self._tr(), 6.0, 75, lambda _t: 74.0, lambda _t, x=lead: x)
            self.assertEqual((clus, tx), (75, []), lead)

    def test_the_old_rule_cut_it(self) -> None:
        """Proves the test above bites."""
        _, clus, _ = self._drive(self._tr(lead_prebrake_max_v_mph=99, **NO_FADE), 6.0, 75, lambda _t: 74.0, lambda _t: (75.0, 62.0))
        self.assertLess(clus, 68)

    def test_the_cutoff_is_55(self) -> None:
        for v_mph, slows in ((54.5, True), (55.0, False), (55.5, False)):
            _, _, tx = self._drive(self._tr(**NO_FADE), 3.0, 57, lambda _t, v=v_mph: v, lambda _t: (45.0, 35.0))
            self.assertEqual("set_dec" in [b for _, b in tx], slows, v_mph)

    def test_slowing_down_through_the_cutoff_starts_pre_braking_at_press_pace(self) -> None:
        def v(t: float) -> float:
            return max(35.0, 65.0 - 4.0 * t)  # stock ACC slowing for traffic
        _, clus, tx = self._drive(self._tr(**NO_FADE), 7.0, 75, v, lambda t: (60.0, v(t) - 12.0))
        self.assertGreater(tx[0][0], 2.5)  # 55 mph
        self.assertEqual({b for _, b in tx}, {"set_dec"})
        self.assertLess(clus, 65)
        self.assertGreaterEqual(min(b[0] - a[0] for a, b in itertools.pairwise(tx)), 0.19)

    def test_a_car_ahead_does_not_hold_back_the_climb(self) -> None:
        """After a curve, back to 75 behind a car doing 60: at 54 mph the lead caps it, on the highway it does not."""
        def end_speed(v_mph: float) -> int:
            tr = self._tr(enable_mtsc=True)
            t, clus, _ = self._drive(tr, 6.0, 75, lambda _t: v_mph, scc_map_enabled=True, scc_map_active=True,
                                     scc_map_v_target_ms=60.0 * MPH_TO_MS)
            self.assertLessEqual(clus, 66)
            return self._drive(tr, 9.0, clus, lambda _t: v_mph, lambda _t: (50.0, v_mph - 3.0), t=t)[1]
        self.assertEqual(end_speed(62.0), 75)
        self.assertLess(end_speed(54.0), 75)

    def test_curves_still_slow_it_behind_a_car(self) -> None:
        _, clus, _ = self._drive(self._tr(enable_mtsc=True), 6.0, 75, lambda _t: 74.0, lambda _t: (60.0, 70.0),
                                 scc_map_enabled=True, scc_map_active=True, scc_map_v_target_ms=66.0 * MPH_TO_MS)
        self.assertEqual(clus, 66)

    def test_hovering_around_the_cutoff_does_not_chatter(self) -> None:
        for period in (0.4, 1.0, 3.0):
            _, _, tx = self._drive(self._tr(), 30.0, 57, lambda t, p=period: 54.5 + (t % p > p / 2), lambda _t: (60.0, 48.0))
            quick = [(a, b) for a, b in itertools.pairwise(tx) if a[1] != b[1] and b[0] - a[0] < 1.0]
            self.assertEqual(quick, [], period)


class TestPrebrakeFadesOutWithSpeed(unittest.TestCase):
    """From a drive on 2026-12-31: a car doing 40 took the set speed from 60 to 39 in 5 s while the truck slowed from 55.
    Above 35 mph only a car that is stopped, or nearly so, is pre-braked for, and more gently the faster the truck goes."""

    _drive = staticmethod(TestHighwayLeavesLeadsToAcc._drive)
    _tr = staticmethod(TestHighwayLeavesLeadsToAcc._tr)

    @staticmethod
    def _closing(v, lead_mph: float, d_m: float, step_s: float = 0.05):
        """A car at a steady speed that the truck, at v(t), closes in on."""
        gap, last = [d_m], [0.0]

        def lead(t: float) -> tuple[float, float]:
            while last[0] + step_s / 2 < t:
                last[0] += step_s
                gap[0] = max(5.0, gap[0] - (v(last[0]) - lead_mph) * MPH_TO_MS * step_s)
            return gap[0], lead_mph
        return lead

    def test_a_moving_car_is_left_to_acc_above_35(self) -> None:
        for v_mph, lead_mph in ((54.0, 40.0), (50.0, 35.0), (45.0, 30.0), (40.0, 25.0), (36.0, 20.0)):
            _, clus, tx = self._drive(self._tr(), 6.0, 60, lambda _t, v=v_mph: v, lambda _t, x=lead_mph: (45.0, x))
            self.assertEqual((clus, tx), (60, []), (v_mph, lead_mph))
            _, clus, _ = self._drive(self._tr(**NO_FADE), 6.0, 60, lambda _t, v=v_mph: v, lambda _t, x=lead_mph: (45.0, x))
            self.assertLess(clus, v_mph, "the old rule did slow for it")

    def test_a_moving_car_still_counts_below_35(self) -> None:
        _, clus, _ = self._drive(self._tr(), 4.0, 36, lambda _t: 34.0, lambda _t: (30.0, 20.0))
        self.assertLess(clus, 34)

    def test_the_drive_it_came_from(self) -> None:
        def v(t: float) -> float:
            return max(41.0, 59.0 - 1.6 * t)
        _, clus, tx = self._drive(self._tr(), 14.0, 60, v, self._closing(v, 40.0, 110.0))
        self.assertEqual((clus, tx), (60, []))

    def test_how_far_and_how_fast_it_goes_below_our_speed(self) -> None:
        for v_mph, below, first_s in ((50.0, 0.0, None), (45.0, 1.0, 1.3), (40.0, 2.0, 0.7), (35.0, 4.0, 0.5), (30.0, 7.0, 0.3)):
            tr = self._tr()
            arb = tr.arbitrator
            low = []
            for i in range(200):
                dec = arb.compute(make_snap(now=10.0 + i * 0.05, v_mph=v_mph, cluster_mph=int(v_mph), lead_status=True,
                                            lead_d_rel_m=35.0, lead_v_ms=0.0), saved_mph=int(v_mph))
                low.append(dec.target_mph)
            self.assertEqual(min(low), v_mph - below, v_mph)
            if first_s:
                self.assertGreaterEqual(next(i for i, x in enumerate(low) if x < v_mph) * 0.05, 0.2)
                one_below = next(i for i, x in enumerate(low) if x <= v_mph - 1) * 0.05
                self.assertLessEqual(one_below, first_s + 0.35, v_mph)
                self.assertGreaterEqual(one_below, first_s, v_mph)

    def test_a_stopped_car_gets_more_as_the_truck_slows(self) -> None:
        def v(t: float) -> float:
            return max(16.0, 47.0 - 2.5 * t)
        tr = self._tr()
        _, clus, tx = self._drive(tr, 13.0, 48, v, self._closing(v, 0.0, 130.0))
        self.assertEqual({b for _, b in tx}, {"set_dec"}, "never back up on the way down")
        self.assertEqual(clus, 15)
        # how far the set speed was below the truck's, per press
        below = [(v(t), v(t) - (48 - n)) for n, (t, _) in enumerate(tx, 1)]
        self.assertLessEqual(max(b for at, b in below if at >= 40.0), 2.0)
        self.assertGreater(max(b for at, b in below if at < 32.0), 4.0)

    def test_below_25_it_is_the_old_rule(self) -> None:
        runs = [self._drive(self._tr(**kw), 5.0, 25, lambda _t: 24.0, lambda _t: (20.0, 0.0))[1:] for kw in ({}, NO_FADE)]
        self.assertEqual(*runs)

    def test_hovering_around_the_limits_does_not_chatter(self) -> None:
        def wave(t: float) -> float:
            return 0.8 if int(t * 2) % 2 else -0.8
        cases = ((lambda t: 35.0 + wave(t), lambda _t: (40.0, 22.0)),  # the 35 mph line, behind a moving car
                 (lambda _t: 42.0, lambda t: (40.0, 21.0 + wave(t))))  # a car going about half our speed
        for v, lead in cases:
            _, _, tx = self._drive(self._tr(), 20.0, 48, v, lead)
            self.assertEqual({b for _, b in tx} - {"set_dec"}, set())
