"""The follow gap."""
from __future__ import annotations

import json
import pathlib
import unittest




GAP_GOLDEN = pathlib.Path(__file__).resolve().parent / "fixtures" / "gap_band_golden.json"


def gap_band_trace(cfg: DaemonConfig) -> list[list]:
    """Deterministic closed-loop drive through every band edge, hysteresis zone and rain/cut-in case.

    Returns compressed rows [t, speed_band, desired_bar, pressed, bars] whenever any of the last four
    change. The golden file was made before the band->bar lookup moved into a tuple; never regenerate it.
    """
    def v_at(t: float) -> float:
        legs = [(0, 20, 25.0), (20, 40, 38.0), (40, 60, 42.0), (60, 80, 58.0), (80, 100, 62.0),
                (100, 120, 52.0), (120, 140, 49.0), (140, 160, 33.0), (160, 180, 29.0),
                (180, 200, 70.0), (200, 220, 12.0), (220, 240, 45.0), (240, 300, 65.0)]
        for a, b, v in legs:
            if a <= t < b:
                return v
        return 65.0

    gc = SendingGapController(cfg)
    bars, popup_until, rows, last = 2, -1.0, [], None
    for i in range(3000):
        t = round(i * 0.1, 1)
        v = v_at(t)
        wiper = 5 if 90 <= t < 110 or 230 <= t < 235 else 0
        cutin = 255 <= t < 256
        cmd = gc.step(make_snap(now=t, v_mph=v, cluster_mph=int(v), gap_bars=bars, wiper_stat=wiper,
                                gap_popup_open=t < popup_until, lead_status=cutin,
                                lead_d_rel_m=16.0 if cutin else 255.0,
                                lead_v_ms=v * MPH_TO_MS if cutin else 0.0))
        pressed = int(cmd is not None)
        if pressed:
            if t < popup_until:
                bars = 4 if bars == 1 else bars - 1
            popup_until = t + 3.0
        row = [gc.speed_band, gc.desired_bar, pressed, bars]
        if row != last or pressed:
            rows.append([t] + row)
            last = row
    return rows
from bluepilot.aicbm.aicbm_daemon import build_arg_parser
from bluepilot.aicbm.car_data import decode_18a_gap
from bluepilot.aicbm.config import DaemonConfig, MPH_TO_MS
from bluepilot.aicbm.tests.helpers import SendingGapController, make_snap


class TestDynamicGapController(unittest.TestCase):
    def test_decode_18a_gap(self) -> None:
        self.assertEqual(decode_18a_gap(bytes([0, 0, 0, 0, 0x02])), (False, 2))
        self.assertEqual(decode_18a_gap(bytes([0, 0, 0, 0, 0x0B])), (True, 3))
        self.assertEqual(decode_18a_gap(bytes([0, 0, 0, 0, 0x00])), (False, 0))
        self.assertEqual(decode_18a_gap(bytes([0, 0, 0, 0, 0x05])), (False, 0))

    def test_speed_bands_hysteresis_and_closed_loop_cycle(self) -> None:
        # Explicit (1, 2, 3): this test is about band transitions; with the (1, 2, 2) default the
        # suburban -> highway transition would need no press and the assertions would prove nothing.
        cfg = DaemonConfig(enable_dynamic_gap=True, gap_band_bars=(1, 2, 3))
        gc = SendingGapController(cfg)

        # Start in suburban (45 mph) at Bar 2 -> already on target, zero presses
        cmd = gc.step(make_snap(now=1.0, v_mph=45, cluster_mph=45, gap_bars=2))
        self.assertIsNone(cmd)
        self.assertEqual(gc.desired_bar, 2)

        # Speed up to 58 mph (inside +5 mph hysteresis below 60) -> MUST NOT change band
        for t in range(2, 15):
            cmd = gc.step(make_snap(now=float(t), v_mph=58, cluster_mph=60, gap_bars=2))
            self.assertIsNone(cmd)

        # Speed up to 65 mph -> needs 8 s persistence before switching 2 -> 3
        cmd = gc.step(make_snap(now=20.0, v_mph=65, cluster_mph=65, gap_bars=2))
        self.assertIsNone(cmd)
        cmd = gc.step(make_snap(now=27.5, v_mph=65, cluster_mph=65, gap_bars=2))
        self.assertIsNone(cmd)

        # At t=28.5 (>=8 s), commits transition 2 -> 3; simulate Maverick popup-then-cycle 2->1->4->3
        bar = 2
        popup = False
        presses = 0
        t = 28.5
        for _ in range(12):
            cmd = gc.step(make_snap(now=t, v_mph=65, cluster_mph=65, gap_bars=bar, gap_popup_open=popup))
            if cmd is not None:
                self.assertEqual(cmd.button, "gap_toggle")
                presses += 1
                if not popup:
                    popup = True
                else:
                    bar = 4 if bar == 1 else (bar - 1)
            t += 0.5
        self.assertEqual(bar, 3)
        self.assertEqual(presses, 4)  # 1 popup + 3 steps (2->1->4->3)

    def test_rain_boost_and_wash_ignored(self) -> None:
        cfg = DaemonConfig(enable_dynamic_gap=True)
        gc = SendingGapController(cfg)
        # Windshield wash (8) does NOT trigger rain boost
        gc.step(make_snap(now=1.0, v_mph=45, cluster_mph=45, gap_bars=2, wiper_stat=8))
        self.assertEqual(gc.desired_bar, 2)
        # Active wiper (5 = MAN_LOW) bumps Bar 2 -> Bar 3 and holds through intermittent pause
        cmd = gc.step(make_snap(now=2.0, v_mph=45, cluster_mph=45, gap_bars=2, wiper_stat=5))
        self.assertIsNotNone(cmd)
        self.assertEqual(cmd.button, "gap_toggle")
        self.assertEqual(gc.desired_bar, 3)
        # Still held at t=20 s even when wiper is in MAN_INT_OFF (3)
        gc.step(make_snap(now=20.0, v_mph=45, cluster_mph=45, gap_bars=3, wiper_stat=3))
        self.assertEqual(gc.desired_bar, 3)

    def test_highway_same_speed_cutin_drops_to_bar_1_immediately(self) -> None:
        # Independent of the highway default: the cut-in drop is the subject, not the base bar.
        cfg = DaemonConfig(enable_dynamic_gap=True, gap_band_bars=(1, 2, 3))
        gc = SendingGapController(cfg)
        # Cruising 72 mph at Bar 3 following steadily at 46 m (1.43 s headway)
        gc.step(make_snap(now=1.0, v_mph=72, cluster_mph=75, gap_bars=3,
                          lead_status=True, lead_d_rel_m=46.0, lead_v_ms=71.0 * MPH_TO_MS))
        self.assertEqual(gc.desired_bar, 3)

        # Single-frame radar glitch (< 0.20 s persist) must NOT trigger cut-in drop
        cmd_glitch = gc.step(make_snap(
            now=1.5, v_mph=72, cluster_mph=75, gap_bars=3,
            lead_status=True, lead_d_rel_m=36.0, lead_v_ms=71.0 * MPH_TO_MS,
        ))
        self.assertIsNone(cmd_glitch)
        self.assertEqual(gc.desired_bar, 3)

        # Real 72 mph highway cut-in (route 0000003c seg 18 shape): d drops 46 -> 36 m (1.12 s, drop=10 m)
        # persists >= 0.20 s -> drops to Bar 1 well before Ford ACC's brake stab
        cmd = gc.step(make_snap(
            now=1.75, v_mph=72, cluster_mph=75, gap_bars=3,
            lead_status=True, lead_d_rel_m=35.5, lead_v_ms=71.0 * MPH_TO_MS,
        ))
        self.assertIsNotNone(cmd)
        self.assertEqual(cmd.button, "gap_toggle")
        self.assertEqual(gc.desired_bar, 1)
        self.assertIn("cutin_drop", cmd.reason)

    def test_cutin_inhibited_in_active_rain_and_steady_gentle_drift(self) -> None:
        cfg = DaemonConfig(enable_dynamic_gap=True, gap_band_bars=(1, 2, 2))
        gc = SendingGapController(cfg)
        # Steady highway following at 38 m (1.21 s, no >=8 m drop in 2 s) must NOT false-trigger
        for i in range(15):
            cmd = gc.step(make_snap(
                now=1.0 + i * 0.1, v_mph=70, cluster_mph=75, gap_bars=2,
                lead_status=True, lead_d_rel_m=38.0 - i * 0.1, lead_v_ms=69.5 * MPH_TO_MS,
            ))
            self.assertIsNone(cmd)
            self.assertEqual(gc.desired_bar, 2)

        # Active rain (wiper=5) must inhibit cut-in Bar-1 drop even on tight 20 m cut-in
        for i in range(10):
            gc.step(make_snap(
                now=5.0 + i * 0.1, v_mph=65, cluster_mph=65, gap_bars=3, wiper_stat=5,
                lead_status=True, lead_d_rel_m=20.0, lead_v_ms=65.0 * MPH_TO_MS,
            ))
        self.assertEqual(gc.desired_bar, 3)

    def test_physical_gap_press_pauses_auto_for_60s_and_max_press_safety_cap(self) -> None:
        cfg = DaemonConfig(enable_dynamic_gap=True)
        gc = SendingGapController(cfg)
        gc.step(make_snap(now=1.0, v_mph=25, cluster_mph=25, gap_bars=3))
        # Physical gap press pauses auto gap for 60 s
        gc.step(make_snap(now=2.0, v_mph=25, cluster_mph=25, gap_bars=2, physical_rx_buttons=("gap_toggle",)))
        self.assertIsNone(gc.step(make_snap(now=30.0, v_mph=25, cluster_mph=25, gap_bars=2)))
        # After 60 s pause expires, if bar is stuck and never changes, stops after max 6 presses
        sent = 0
        t = 65.0
        for _ in range(20):
            cmd = gc.step(make_snap(now=t, v_mph=25, cluster_mph=25, gap_bars=2))
            if cmd is not None:
                sent += 1
            t += 0.5
        self.assertEqual(sent, 6)


class TestGapBandTable(unittest.TestCase):
    """The band->bar lookup from (edges, bars) tuples behaves as the fixed one did."""

    def test_gap_band_two_edges_behavior_neutral(self) -> None:
        golden = json.loads(GAP_GOLDEN.read_text())
        cfg = DaemonConfig(
            enable_dynamic_gap=True,
            gap_band_edges_mph=(35.0, 55.0),
            gap_band_bars=(1, 2, 3),
            gap_cutin_persist_s=0.0,
            gap_cutin_inhibit_in_rain=False,
        )
        self.assertEqual(gap_band_trace(cfg), golden["rows"])

    def test_validation_rejects_bad_tables(self) -> None:
        bad = [((35.0,), (1, 2, 3)), ((35.0, 55.0, 70.0), (1, 2, 3)), ((35.0, 55.0), (1, 2)),
               ((55.0, 35.0), (1, 2, 3)), ((35.0, 55.0), (0, 2, 3)), ((35.0, 55.0), (1, 2, 5)),
               ((35.0, 42.0), (1, 2, 3)), ((-5.0, 55.0), (1, 2, 3))]
        for edges, bars in bad:
            with self.subTest(edges=edges, bars=bars):
                with self.assertRaises(ValueError):
                    SendingGapController(DaemonConfig(gap_band_edges_mph=edges, gap_band_bars=bars))

    def test_validation_accepts_edges_exactly_2x_hysteresis_apart(self) -> None:
        SendingGapController(DaemonConfig(gap_band_edges_mph=(35.0, 45.0)))

    def test_cli_parses_and_defaults(self) -> None:
        p = build_arg_parser()
        args = p.parse_args([])
        self.assertEqual(args.gap_band_edges, (35.0, 55.0))
        self.assertEqual(args.gap_band_bars, DaemonConfig().gap_band_bars)
        args = p.parse_args(["--gap-band-edges", "30,60", "--gap-band-bars", "1,1,2"])
        self.assertEqual(args.gap_band_edges, (30.0, 60.0))
        self.assertEqual(args.gap_band_bars, (1, 1, 2))
        with self.assertRaises(SystemExit):
            p.parse_args(["--gap-band-bars", "1,two,3"])

    def test_press_reason_names_band_and_bar(self) -> None:
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True, gap_band_bars=(1, 2, 3)))
        cmd = gc.step(make_snap(now=1.0, v_mph=45, cluster_mph=45, gap_bars=1))
        self.assertIsNotNone(cmd)
        self.assertTrue(cmd.reason.endswith("band_2_bar_2"), cmd.reason)


class TestGapHighwayDefault(unittest.TestCase):
    """Default (1, 2, 2): highway is 2 bars."""

    def test_highway_default_two_bars(self) -> None:
        self.assertEqual(DaemonConfig().gap_band_bars, (1, 2, 2))
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True))
        cmd = gc.step(make_snap(now=1.0, v_mph=65, cluster_mph=65, gap_bars=2))
        self.assertEqual(gc.speed_band, 3)
        self.assertEqual(gc.desired_bar, 2)
        self.assertIsNone(cmd)  # already on 2 bars at highway speed: no press

    def test_suburban_to_highway_needs_no_press(self) -> None:
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True))
        presses = 0
        for i in range(400):  # 45 mph for 10 s, then 65 mph for 30 s; bars stay at 2
            t = i * 0.1
            cmd = gc.step(make_snap(now=t, v_mph=45 if t < 10 else 65, cluster_mph=45, gap_bars=2))
            presses += cmd is not None
        self.assertEqual(gc.speed_band, 3)
        self.assertEqual(presses, 0)

    def test_wet_highway_is_three_bars(self) -> None:
        """Accepted consequence: rain +1 on the new highway default equals the old dry highway."""
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True))
        gc.step(make_snap(now=1.0, v_mph=65, cluster_mph=65, gap_bars=3, wiper_stat=5))
        self.assertEqual(gc.desired_bar, 3)

    def test_rain_gap_setting_adds_zero_to_three_bars_capped_at_four(self) -> None:
        speeds = (25, 45, 65)
        for extra, want in ((0, (1, 2, 2)), (1, (2, 3, 3)), (2, (3, 4, 4)), (3, (4, 4, 4))):
            for v_mph, dry, wet in zip(speeds, (1, 2, 2), want, strict=False):
                with self.subTest(extra=extra, v_mph=v_mph):
                    cfg = DaemonConfig(enable_dynamic_gap=True, gap_rain_extra_bars=extra)
                    gc = SendingGapController(cfg)
                    gc.step(make_snap(now=1.0, v_mph=v_mph, cluster_mph=v_mph, gap_bars=dry))
                    self.assertEqual(gc.desired_bar, dry)  # dry gap never depends on the rain setting
                    gc.step(make_snap(now=2.0, v_mph=v_mph, cluster_mph=v_mph, gap_bars=dry, wiper_stat=5))
                    self.assertEqual(gc.desired_bar, wet)

    def test_rain_gap_off_presses_nothing_but_keeps_the_cutin_guard(self) -> None:
        """Off adds no distance; it must not start tailgating cut-ins on a wet highway."""
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True, gap_rain_extra_bars=0))
        for i in range(10):
            cmd = gc.step(make_snap(
                now=5.0 + i * 0.1, v_mph=65, cluster_mph=65, gap_bars=2, wiper_stat=5,
                lead_status=True, lead_d_rel_m=20.0, lead_v_ms=65.0 * MPH_TO_MS,
            ))
            self.assertIsNone(cmd)
        self.assertEqual(gc.desired_bar, 2)

    def test_rain_gap_off_labels_presses_by_band_not_rain(self) -> None:
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True, gap_rain_extra_bars=0))
        cmd = gc.step(make_snap(now=1.0, v_mph=65, cluster_mph=65, gap_bars=3, wiper_stat=5))
        self.assertEqual(cmd.reason, "gap_3_to_2:band_3_bar_2")


if __name__ == "__main__":
    unittest.main()
