"""The command line and the logs."""
from __future__ import annotations

import unittest
from bluepilot.aicbm.aicbm_daemon import build_arg_parser
from bluepilot.aicbm.config import DaemonConfig
from bluepilot.aicbm.links import detect_physical_buttons
from bluepilot.aicbm.run_log import format_debug_transition, logged_reason
from bluepilot.aicbm.tests.helpers import SendingGapController, SendingScheduler, make_snap


class TestCliFlagsAndDebug(unittest.TestCase):
    """Uniform on/off feature flags and --debug diagnostic helpers."""

    def test_defaults_match_daemon_config(self):
        a = build_arg_parser().parse_args([])
        cfg = DaemonConfig()
        self.assertEqual(a.vtsc, cfg.enable_vtsc)
        self.assertEqual(a.mtsc, cfg.enable_mtsc)
        self.assertEqual(a.lead_prebrake, cfg.enable_lead_prebrake)
        self.assertEqual(a.antisurge, cfg.enable_antisurge)
        self.assertEqual(a.auto_resume, cfg.enable_auto_resume)
        self.assertEqual(a.saved_restore, cfg.enable_saved_restore)
        self.assertEqual(a.dynamic_gap, cfg.enable_dynamic_gap)
        self.assertTrue(a.dashcam_lock)
        self.assertFalse(a.debug)

    def test_every_feature_flag_toggles_both_ways(self):
        p = build_arg_parser()
        flags = [
            ("vtsc", "vtsc"),
            ("mtsc", "mtsc"),
            ("lead-prebrake", "lead_prebrake"),
            ("antisurge", "antisurge"),
            ("auto-resume", "auto_resume"),
            ("saved-restore", "saved_restore"),
            ("dynamic-gap", "dynamic_gap"),
            ("dashcam-lock", "dashcam_lock"),
            ("debug", "debug"),
        ]
        for flag, attr in flags:
            with self.subTest(flag=flag):
                self.assertTrue(getattr(p.parse_args([f"--{flag}"]), attr))
                self.assertFalse(getattr(p.parse_args([f"--no-{flag}"]), attr))

    def test_debug_transition_and_cluster_ack_events(self):
        tr = SendingScheduler(DaemonConfig(enable_lead_prebrake=True))
        snap0 = make_snap(now=1.0, v_mph=45, cluster_mph=45)
        cmd0 = tr.step(snap0)
        self.assertEqual(tr.debug_events, [])
        snap1 = make_snap(now=1.1, v_mph=45, cluster_mph=44)
        cmd1 = tr.step(snap1)
        self.assertEqual(len(tr.debug_events), 1)
        self.assertEqual(tr.debug_events[0]["event"], "cluster_ack")
        self.assertEqual(tr.debug_events[0]["delta"], -1)
        line = format_debug_transition(12.3, cmd0.reason, cmd1, snap1, tr.last_decision, tr, 2)
        self.assertIn("[DBG t=  12.3s] STATE on_target->driver_yield_cooldown", line)
        self.assertIn("saved=44(driver)", line)
        self.assertIn("gap=0->2", line)

    def test_dynamic_gap_debug_snapshot(self):
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True))
        gc.step(make_snap(now=1.0, v_mph=65, cluster_mph=65, gap_bars=2, wiper_stat=5))
        self.assertEqual(gc.debug_snapshot(1.0, 2), (2, 3, 3, True, False, False))


class TestLoggedReason(unittest.TestCase):
    def test_a_flickering_deny_bit_is_not_logged_over_and_over_with_cruise_off(self) -> None:
        deny = detect_physical_buttons(bytes.fromhex("00e0100002980000"))  # CcAslButtnDeny_B_Actl, on a parked truck
        self.assertEqual(deny, ["raw_b2_0x10"])

        def logged(cruise: bool, hits: list[str]) -> set[str]:
            tp = SendingScheduler(DaemonConfig())
            return {logged_reason(tp.step(make_snap(now=i * 0.05, v_mph=40.0 * cruise, cluster_mph=40, cruise_enabled=cruise,
                                                      physical_rx_buttons=tuple(hits) if i % 2 else ())).reason, cruise)
                    for i in range(20)}

        self.assertEqual(logged(False, deny), {"cruise_not_engaged"})
        # with cruise on it still holds presses off and is logged, and so is a real button at any time
        self.assertIn("physical_rx_yield:raw_b2_0x10", logged(True, deny))
        self.assertIn("physical_rx_yield:res", logged(False, ["res"]))


if __name__ == "__main__":
    unittest.main()
