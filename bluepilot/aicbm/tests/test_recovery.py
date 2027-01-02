"""Climbing back: no chatter behind a car, and the anti-surge ramp."""
from __future__ import annotations

import itertools
import unittest
from bluepilot.aicbm.config import DaemonConfig, MPH_TO_MS
from bluepilot.aicbm.scheduler import TargetArbitrator
from bluepilot.aicbm.tests.helpers import NO_FADE, SendingScheduler, make_snap, slow_down


class TestRecoveryHysteresis(unittest.TestCase):
    """From two drives on 2026-12-13: Set-/Set+ chatter at the 18 s recovery-hold edge (11 fast reversals)."""

    OLD = {"recovery_hold_lead_ttc_s": 18.0, "recovery_dwell_s": 0.0, "recovery_cap_to_closing_lead": False,
               "lead_prebrake_max_ttc_s": 18.0}

    @staticmethod
    def _tr(**kw) -> SendingScheduler:
        # The logged drives were at 55 mph, where stock ACC now has the lead: 99 keeps these rules on at that speed
        cfg = {"enable_mtsc": True, "enable_lead_prebrake": True, "lead_prebrake_max_v_mph": 99, **NO_FADE}
        cfg.update(kw)
        return SendingScheduler(DaemonConfig(**cfg))

    @staticmethod
    def _drive(tr, t: float, clus: int, secs: float, v_mph: float, lead=None, extra=None):
        """Closed loop with 0.25 s cluster ACKs. lead(t) -> (d_m, closing_ms) or None. Returns (t, clus, tx)."""
        acks, tx = [], []
        for _ in range(int(secs / 0.05)):
            t = round(t + 0.05, 2)
            for a in [a for a in acks if a[0] <= t]:
                clus += a[1]
                acks.remove(a)
            ld = lead(t) if lead else None
            kw = {}
            if ld:
                kw = {"lead_status": True, "lead_d_rel_m": ld[0], "lead_v_ms": v_mph * MPH_TO_MS - ld[1]}
            if extra:
                kw.update(extra(t))
            cmd = tr.step(make_snap(now=t, v_mph=v_mph, cluster_mph=clus, **kw))
            if cmd.button in ("set_dec", "set_inc"):
                acks.append((t + 0.25, -1 if cmd.button == "set_dec" else 1))
                tx.append((t, cmd.button))
        return t, clus, tx

    @staticmethod
    def _fast_reversals(tx, window_s: float = 1.0) -> int:
        return sum(1 for (t0, b0), (t1, b1) in itertools.pairwise(tx) if b0 != b1 and (t1 - t0) < window_s)

    def _jitter(self, tr, max_ttc_s: float = 22.0):
        """4709 shape: 55 mph, closing 3.0 m/s, TTC alternating each second across the pre-brake gate.

        The distances sit just inside (max_ttc - 1.3 s) and just outside (max_ttc + 2.8 s); at the old 18 s gate
        that reproduces the logged pair (16.7 s fires, 20.8 s does not).
        """
        t, clus, _ = self._drive(tr, 0.0, 57, 0.5, 55.0)
        d_in = 3.0 * (max_ttc_s - 1.3)
        d_out = 3.0 * (max_ttc_s + 2.8)
        return self._drive(tr, t, clus, 12.0, 55.0,
                           lead=lambda t: (d_in if int(t) % 2 == 0 else d_out, 3.0))

    def test_ttc_jitter_across_the_gate_no_longer_chatters(self) -> None:
        _, _, tx = self._jitter(self._tr())
        self.assertIn("set_dec", [b for _, b in tx])
        self.assertEqual(self._fast_reversals(tx), 0, tx)
        self.assertNotIn("set_inc", [b for _, b in tx])

    def test_pre_fix_rules_chatter_on_the_same_drive(self) -> None:
        """Proves the test bites: the run-10 rules alternate Set-/Set+ on this input."""
        _, _, tx = self._jitter(self._tr(**self.OLD), 18.0)
        self.assertGreater(self._fast_reversals(tx), 0, tx)

    def test_band_between_18_and_25_s_holds_recovery(self) -> None:
        tr = self._tr()
        t, clus = slow_down(tr, 38, 27)
        def lead(_t):
            return (40.0, 2.0)  # TTC 20 s, no prebrake demand
        _, _, tx = self._drive(tr, t, clus, 6.0, 30.0, lead=lead)
        self.assertNotIn("set_inc", [b for _, b in tx])
        tr = self._tr(recovery_hold_lead_ttc_s=18.0)
        t, clus = slow_down(tr, 38, 27)
        _, _, tx = self._drive(tr, t, clus, 6.0, 30.0, lead=lead)
        self.assertIn("set_inc", [b for _, b in tx])

    def _first_inc_after_last_dec(self, tr, phase_a, phase_b, v_mph=55.0, a_s=0.6) -> float:
        """A brief demand (a_s: two clicks, too short for the hold latch, as in the log), then phase_b
        for 8 s. Returns seconds from the last Set- to the first Set+."""
        t, clus, _ = self._drive(tr, 0.0, 57, 0.5, v_mph)
        t, clus, tx_a = self._drive(tr, t, clus, a_s, v_mph, **phase_a)
        _, _, tx_b = self._drive(tr, t, clus, 8.0, v_mph, **phase_b)
        tx = tx_a + tx_b
        last_dec = max(t for t, b in tx if b == "set_dec")
        return min(t for t, b in tx if b == "set_inc" and t > last_dec) - last_dec

    def test_dwell_after_a_lead_stops_closing(self) -> None:
        """4321 shape: prebrake Set-, then the lead stops closing (TTC reads 0, no hold); Set+ waits 3 s."""
        a = {"lead": lambda _t: (50.0, 3.0)}
        b = {"lead": lambda _t: (50.0, -1.0)}
        self.assertGreaterEqual(self._first_inc_after_last_dec(self._tr(), a, b), 3.0)
        self.assertLess(self._first_inc_after_last_dec(self._tr(recovery_dwell_s=0.0), a, b), 3.0)

    def test_dwell_after_a_curve_demand_eases(self) -> None:
        """18667 shape: a vision-curve demand clicks down and lifts right after its last click."""
        a = {"extra": lambda _t: {"scc_vision_enabled": True, "scc_vision_active": True,
                                       "scc_vision_v_target_ms": 45 * MPH_TO_MS}}
        b = {}
        self.assertGreaterEqual(self._first_inc_after_last_dec(self._tr(), a, b), 3.0)
        self.assertLess(self._first_inc_after_last_dec(self._tr(recovery_dwell_s=0.0), a, b), 3.0)

    def test_recovery_capped_at_closing_lead_speed(self) -> None:
        """55 mph behind a lead 1 m/s slower (52.8 mph, 60 m: TTC 60 s, no hold): recover to lead + 3 = 56,
        not saved 57 (the old cap allowed own speed + 3 = 58)."""
        def lead(_t):
            return (60.0, 1.0)
        tr = self._tr()
        t, clus = slow_down(tr, 57, 50)
        _, clus, _ = self._drive(tr, t, clus, 15.0, 55.0, lead=lead)
        self.assertEqual(clus, 56)
        tr = self._tr(recovery_cap_to_closing_lead=False)
        t, clus = slow_down(tr, 57, 50)
        _, clus, _ = self._drive(tr, t, clus, 15.0, 55.0, lead=lead)
        self.assertEqual(clus, 57)

    def test_set_minus_is_never_delayed(self) -> None:
        """Only Set+ waits: a fresh prebrake demand right after a recovery clicks down exactly when the
        run-10 rules would."""
        def first_dec(tr) -> float:
            t, clus, _ = self._drive(tr, 0.0, 50, 0.5, 30.0)
            t, clus, tx = self._drive(tr, t, clus, 3.0, 30.0, extra=lambda _t: {
                "scc_vision_enabled": True, "scc_vision_active": True, "scc_vision_v_target_ms": 40 * MPH_TO_MS})
            t, clus, tx = self._drive(tr, t, clus, 12.0, 30.0)  # demand gone; recovery completes
            self.assertEqual(clus, 50)
            _, _, tx = self._drive(tr, t, clus, 2.0, 30.0, lead=lambda _t: (20.0, 4.0))
            return tx[0][0] - t, tx[0][1]
        new, old = first_dec(self._tr()), first_dec(self._tr(**self.OLD))
        self.assertEqual(new[1], "set_dec")
        self.assertEqual(new, old)


class TestAntiSurge(unittest.TestCase):
    """Owner report 2026-12-13: set 45, held at ~35 behind a car, change lanes -> the Ford shoots up to 45.
    On two drives: +10..17 mph at up to 1.4 m/s^2 after the lead left. Anti-surge caps at v+2 and climbs."""

    _drive = staticmethod(TestRecoveryHysteresis._drive)

    @staticmethod
    def _tr(**kw) -> SendingScheduler:
        cfg = {"enable_mtsc": False, "enable_lead_prebrake": True, "enable_antisurge": True}
        cfg.update(kw)
        return SendingScheduler(DaemonConfig(**cfg))

    def _lane_change(self, tr, new_lead=None, secs_after=20.0):
        """35 mph behind a same-speed car 30 m ahead with 45 set; signal 3 s; then the old lead is gone."""
        def follow(_t):
            return (30.0, 0.0)
        t, clus, tx0 = self._drive(tr, 0.0, 45, 2.0, 35.0, lead=follow)
        t, clus, tx1 = self._drive(tr, t, clus, 3.0, 35.0, lead=follow, extra=lambda _t: {"left_blinker": True})
        t_clear = t
        t, clus, tx2 = self._drive(tr, t, clus, secs_after, 35.0, lead=new_lead)
        return t_clear, clus, tx0 + tx1 + tx2

    def test_signal_behind_a_slower_car_caps_then_climbs_gently(self) -> None:
        t_clear, clus, tx = self._lane_change(self._tr())
        decs = [t for t, b in tx if b == "set_dec"]
        incs = [t for t, b in tx if b == "set_inc"]
        self.assertGreaterEqual(len(decs), 7, tx)               # 45 -> 37/38 while signalling
        self.assertTrue(all(t < t_clear for t in decs), tx)    # all of it before the lead leaves
        self.assertEqual(clus, 45)                             # and back to the driver's speed
        self.assertEqual(TestRecoveryHysteresis._fast_reversals(tx), 0, tx)
        # gentle: at most 6 Set+ inside any 2 s (~3 mph/s ramp at saved 45; stock Ford: 10 at once)
        self.assertLessEqual(max(sum(1 for u in incs if t <= u < t + 2.0) for t in incs), 6, incs)

    def test_without_antisurge_the_set_speed_stays_at_45(self) -> None:
        """Proves the test bites: off (as on the truck), nothing caps the set speed, so the Ford surges."""
        _, _, tx = self._lane_change(self._tr(enable_antisurge=False))
        self.assertEqual(tx, [])

    def test_lead_changes_to_a_far_faster_car_without_signalling(self) -> None:
        """No blinker (most cases on those drives); the lead jumps 30 -> 90 m. Pre-fix: no trigger (lead still
        present), and a present lead froze the climb forever."""
        tr = self._tr()
        def follow(_t):
            return (30.0, 0.0)
        t, clus, tx0 = self._drive(tr, 0.0, 45, 2.0, 35.0, lead=follow)
        def far_faster(_t):
            return (90.0, -4.0)  # 90 m, pulling away at 4 m/s
        _, clus, tx1 = self._drive(tr, t, clus, 25.0, 35.0, lead=far_faster)
        self.assertEqual(tx0, [])
        self.assertIn("set_dec", [b for _, b in tx1])
        self.assertEqual(clus, 45)

    def test_driver_raising_the_set_speed_cancels_the_cap(self) -> None:
        """A driver Set+ during the cap is the new set speed: the daemon never presses it back down."""
        tr = self._tr()
        def follow(_t):
            return (30.0, 0.0)
        t, clus, _ = self._drive(tr, 0.0, 45, 2.0, 35.0, lead=follow)
        t, clus, _ = self._drive(tr, t, clus, 3.0, 35.0, lead=follow, extra=lambda _t: {"left_blinker": True})
        self.assertLessEqual(clus, 38)
        # driver taps Set+ up to 50 (physical buttons: the daemon yields, then takes 50 as the new saved speed)
        for k in range(12):
            t = round(t + 0.05, 2)
            tr.step(make_snap(now=t, v_mph=35.0, cluster_mph=clus + 1 + k, lead_status=True, lead_d_rel_m=30.0,
                              lead_v_ms=35.0 * MPH_TO_MS, physical_rx_buttons=("set_inc",)))
        clus = 50
        _, clus, tx = self._drive(tr, t, clus, 10.0, 35.0, lead=follow)
        self.assertNotIn("set_dec", [b for _, b in tx], tx)
        self.assertEqual(clus, 50)

    def test_one_tick_lead_dropout_does_not_trigger(self) -> None:
        """Replay of those drives: single-tick radar dropouts (t 18300, 19043) each pressed Set- 15-19 times."""
        tr = self._tr()
        def blip(t):
            return None if abs(t - 3.0) < 0.06 else (28.0, 0.0)   # one 50 ms tick with no lead
        _, _, tx = self._drive(tr, 0.0, 61, 8.0, 37.0, lead=blip)
        self.assertEqual(tx, [])

    def test_climb_stops_at_a_slower_new_lead_plus_margin(self) -> None:
        """New lane has a car 50 m ahead at 38 mph: cap stops at 38 + 3, the Ford follows it."""
        _t_clear, clus, tx = self._lane_change(self._tr(), new_lead=lambda _t: (50.0, -3.0 * MPH_TO_MS))
        self.assertIn(clus, (40, 41), tx)
        self.assertEqual(TestRecoveryHysteresis._fast_reversals(tx), 0, tx)

    def test_signal_with_no_lead_caps_to_current_speed(self) -> None:
        """Open road, set 45, driver at 35 signals: caps to 36 (+1 mph headroom) even with no radar lead."""
        tr = self._tr()
        t, clus, tx = self._drive(tr, 0.0, 45, 1.0, 35.0)          # no lead at all
        t, clus, tx = self._drive(tr, t, clus, 3.0, 35.0, extra=lambda _t: {"right_blinker": True})
        self.assertEqual(clus, 36)
        self.assertIn("set_dec", [b for _, b in tx])
        _, clus, _ = self._drive(tr, t, clus, 15.0, 35.0)
        self.assertEqual(clus, 45)

    def test_signal_cap_rounds_up_never_below_current_speed(self) -> None:
        """Owner report 2026-12-21: set 78 at 70 mph, signal to change lanes -> cap at 71 (+1 mph headroom)
        rather than 70/69 so Ford ACC holds 70 smoothly without coasting down and ratcheting to 68-69."""
        tr = self._tr()
        t, clus, _ = self._drive(tr, 0.0, 77, 1.0, 69.4)
        t, clus, tx = self._drive(tr, t, clus, 3.0, 69.4, extra=lambda _t: {"left_blinker": True})
        self.assertEqual(clus, 70)                               # floor(69.4 + 0.5) + 1 = 70
        self.assertTrue(all(b == "set_dec" for _, b in tx), tx)
        # Integer speeds get +1 mph cushion (70.0 -> 71, 71.1 -> 72, 35.0 -> 36) to avoid ACC drag
        for v, clus0, want in ((35.0, 45, 36), (70.0, 78, 71), (71.1, 75, 72)):
            arb = TargetArbitrator(DaemonConfig(
                enable_mtsc=False, enable_vtsc=False, enable_lead_prebrake=False, enable_antisurge=True,
            ))
            dec = arb.compute(make_snap(now=1.0, v_mph=v, cluster_mph=clus0, left_blinker=True), saved_mph=clus0)
            self.assertEqual(dec.source, "antiSurge")
            self.assertEqual(dec.target_mph, want, v)

    def test_cap_tracks_current_speed_while_the_signal_stays_on(self) -> None:
        """Traffic slows 35 -> 30 while signalling: the cap follows down (36 -> 31) and holds there."""
        tr = self._tr()
        def bl(_t):
            return {"left_blinker": True}
        t, clus, _ = self._drive(tr, 0.0, 45, 3.0, 35.0, lead=lambda _t: (25.0, 0.0), extra=bl)
        self.assertEqual(clus, 36)
        t, clus, tx = self._drive(tr, t, clus, 3.0, 30.0, lead=lambda _t: (20.0, 0.0), extra=bl)
        self.assertEqual(clus, 31)
        self.assertEqual(tx[-1][1], "set_dec")

    def test_ramp_rate_interpolates_with_set_speed(self) -> None:
        """Ramp-back rate: 3 mph/s up to 45 saved, +0.04/mph above (70 -> 4.0), capped at 4."""
        r = self._tr().arbitrator.anti_surge._rate_mph_s
        self.assertAlmostEqual(r(30), 3.0)
        self.assertAlmostEqual(r(45), 3.0)
        self.assertAlmostEqual(r(60), 3.6)
        self.assertAlmostEqual(r(70), 4.0)
        self.assertAlmostEqual(r(90), 4.0)

    def test_fast_ramp_at_70_mph(self) -> None:
        """Set 70, doing 60, signal then clear: the climb runs ~4 mph/s, not the flat 3 mph/s."""
        tr = self._tr()
        t, clus, _ = self._drive(tr, 0.0, 70, 1.0, 60.0)
        t, clus, _ = self._drive(tr, t, clus, 3.0, 60.0, extra=lambda _t: {"left_blinker": True})
        self.assertEqual(clus, 61)
        _, clus, tx = self._drive(tr, t, clus, 5.0, 60.0)
        incs = [b for _, b in tx]
        self.assertGreaterEqual(len(incs), 7, tx)      # ~4 mph/s after the blinker clears
        self.assertGreaterEqual(clus, 66, tx)

    def test_sustained_burst_with_slow_cluster_acks_never_false_timeouts(self) -> None:
        """Watchlist #1 (routes 24/25, 28): a Set- burst at the 0.20 s pace with ~0.30 s cluster ACKs keeps
        1-2 credits owed for the whole burst. The old watchdog aged the first press of the burst, fired a
        false ack_timeout_retry mid-burst, and the late ACK then read as a driver Set- (saved clobbered)."""
        tr = self._tr()
        follow = {"lead_status": True, "lead_d_rel_m": 30.0, "lead_v_ms": 35.0 * MPH_TO_MS}
        t, clus, acks, tx = 0.0, 45, [], []

        def run(secs: float, blinker: bool) -> None:
            nonlocal t, clus
            for _ in range(int(round(secs / 0.05))):
                t = round(t + 0.05, 2)
                for a in [a for a in acks if a[0] <= t]:
                    clus += a[1]
                    acks.remove(a)
                cmd = tr.step(make_snap(now=t, v_mph=35.0, cluster_mph=clus, left_blinker=blinker, **follow))
                tx.append((t, cmd.button, cmd.reason))
                if cmd.button in ("set_dec", "set_inc"):
                    acks.append((round(t + 0.30, 2), -1 if cmd.button == "set_dec" else 1))

        run(2.0, False)
        run(3.0, True)
        self.assertGreaterEqual(len([x for x in tx if x[1] == "set_dec"]), 7, tx)
        self.assertFalse([r for _, b, r in tx if b and r.startswith("ack_timeout")], tx)
        self.assertEqual(tr.v_cruise_saved_mph, 45)
        self.assertNotEqual(tr.saved_src, "driver")

    def test_signal_at_a_crawl_does_not_arm_antisurge(self) -> None:
        """Watchlist #2 (routes 24, 26): a blinker after a stop is a turn, not a lane-change trim — the
        gap to saved is always huge there. Signal arming needs v_ego >= 30 mph (was: route 24 armed at
        25.9 mph, route 26 at 2.0 mph and walked 39 -> 15 for the whole stop light)."""
        tr = self._tr()
        follow = {"lead_status": True, "lead_d_rel_m": 15.0, "lead_v_ms": 2.0 * MPH_TO_MS}
        t, clus, tx = 0.0, 46, []
        for _ in range(int(3.0 / 0.05)):
            t = round(t + 0.05, 2)
            cmd = tr.step(make_snap(now=t, v_mph=2.0, cluster_mph=clus, right_blinker=True, **follow))
            if cmd.button:
                tx.append((t, cmd.button))
                clus += -1 if cmd.button == "set_dec" else 1
        self.assertEqual(tx, [])
        self.assertEqual(clus, 46)
        # same thing at 25.9 mph (route 24 first sighting)
        tr2 = self._tr()
        t, clus, tx = 0.0, 58, []
        follow = {"lead_status": True, "lead_d_rel_m": 25.0, "lead_v_ms": 25.9 * MPH_TO_MS}
        for _ in range(int(3.0 / 0.05)):
            t = round(t + 0.05, 2)
            cmd = tr2.step(make_snap(now=t, v_mph=25.9, cluster_mph=clus, right_blinker=True, **follow))
            if cmd.button:
                tx.append((t, cmd.button))
                clus += -1 if cmd.button == "set_dec" else 1
        self.assertEqual(tx, [])
        self.assertEqual(clus, 58)

    def test_lead_left_after_a_hard_prebrake_recovers_fast(self) -> None:
        """Route-27 shape: lead closes hard (prebrake + hold latch), then vanishes (lead_left anti-surge).
        Recovery must follow the anti-surge ramp: no 3 s dwell, no pin from the old leadPrebrake hold,
        and the climb runs at the interpolated rate (~3 mph/s at saved 47) back to saved."""
        tr = self._tr()
        t, clus, acks, tx = 0.0, 47, [], []

        def run(secs: float, v_mph: float, lead=None) -> None:
            nonlocal t, clus
            for _ in range(int(round(secs / 0.05))):
                t = round(t + 0.05, 2)
                for a in [a for a in acks if a[0] <= t]:
                    clus += a[1]
                    acks.remove(a)
                kw = {}
                ld = lead(t) if lead else None
                if ld:
                    kw = {"lead_status": True, "lead_d_rel_m": ld[0], "lead_v_ms": v_mph * MPH_TO_MS - ld[1]}
                cmd = tr.step(make_snap(now=t, v_mph=v_mph, cluster_mph=clus, **kw))
                if cmd.button in ("set_dec", "set_inc"):
                    acks.append((round(t + 0.25, 2), -1 if cmd.button == "set_dec" else 1))
                    tx.append((t, cmd.button))

        run(0.5, 47.0)
        for i in range(8):
            k = (i + 1) / 8.0
            run(0.25, 47.0 - 26.0 * k, lead=lambda _t, kk=k: (35.0 - 16.0 * kk, 4.0))
        t_gone = t
        run(14.0, 21.0)
        decs = [x for x in tx if x[1] == "set_dec"]
        incs = [x for x in tx if x[1] == "set_inc" and x[0] > t_gone]
        self.assertTrue(decs and incs, tx)
        self.assertEqual(clus, 47)
        self.assertLessEqual(incs[0][0] - decs[-1][0], 1.0, tx)   # anti-surge skips the 3 s dwell
        self.assertLessEqual(incs[-1][0] - t_gone, 12.0, incs)     # ~3 mph/s ramp, was ~22 s


if __name__ == "__main__":
    unittest.main()
