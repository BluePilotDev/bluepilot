"""Auto Speed."""
from __future__ import annotations

import itertools
import tempfile
import unittest
from types import SimpleNamespace
from bluepilot.aicbm.aicbm_daemon import build_arg_parser
from bluepilot.aicbm.car_data import extract_model_autospeed, extract_model_v_p80
from bluepilot.aicbm.config import DaemonConfig, MPH_TO_MS, MS_TO_MPH
from bluepilot.aicbm.runtime import AicbmParamsSync, Runtime
from bluepilot.aicbm.scheduler import TargetArbitrator
from bluepilot.aicbm.tests.helpers import SendingScheduler, make_params, make_snap


class TestAutospeed(unittest.TestCase):
    """Smoothed --autospeed voice: default off, EMA+hysteresis, highway deadband, 15 mph floor, Set+ floor."""

    def _snap(self, now: float, v_mph: float, clus: int, m_mph: float, a_des: float = 0.0, sstop: bool = False, **kw):
        return make_snap(
            now=now,
            v_mph=v_mph,
            cluster_mph=clus,
            model_v_p20_ms=m_mph / MS_TO_MPH,
            model_desired_accel=a_des,
            model_should_stop=sstop,
            **kw,
        )

    def test_off_by_default_and_starts_clean_when_switched(self) -> None:
        parse = build_arg_parser().parse_args
        self.assertFalse(parse([]).autospeed)
        self.assertTrue(parse(["--autospeed"]).autospeed)
        cfg = DaemonConfig(enable_autospeed=True)
        rt = Runtime(cfg, SendingScheduler(cfg))
        snap = make_snap(now=3.0, v_mph=50, cluster_mph=50, speed_limit_valid=True, speed_limit_mph=45)
        rt.step(snap)
        self.assertEqual(rt.scheduler.v_cruise_saved_mph, 50)
        rt.feature_off("autospeed", snap)
        self.assertFalse(cfg.enable_autospeed)
        self.assertIsNone(rt.scheduler.arbitrator.auto_speed._limit_applied_mph)

    def test_model_part_default_on_and_off_means_limit_only(self) -> None:
        a = build_arg_parser().parse_args([])
        self.assertTrue(a.autospeed_model)
        self.assertFalse(build_arg_parser().parse_args(["--no-autospeed-model"]).autospeed_model)
        self.assertTrue(DaemonConfig().enable_autospeed_model)
        # Model half off: the same model data that walks the speed down with it on is ignored
        arb = TargetArbitrator(DaemonConfig(enable_autospeed=True, enable_autospeed_model=False, enable_vtsc=False))
        for i in range(60):
            dec = arb.compute(self._snap(i * 0.1, 45.0, 45, 25.0, a_des=-0.8), saved_mph=45)
            self.assertEqual(dec.source, "cruise")
        self.assertFalse(arb.auto_speed.active)
        # With it on (default) the same input activates
        arb_on = TargetArbitrator(DaemonConfig(enable_autospeed=True, enable_vtsc=False))
        for i in range(60):
            dec = arb_on.compute(self._snap(i * 0.1, 45.0, 45, 25.0, a_des=-0.8), saved_mph=45)
        self.assertEqual(dec.source, "autospeed")

    def test_straight_45_and_highway_78_vs_72_stay_silent(self) -> None:
        arb = TargetArbitrator(DaemonConfig(enable_autospeed=True, enable_vtsc=False))
        # Straight 45 mph road with model hovering at 43 mph (-0.1 m/s^2)
        for i in range(60):
            dec = arb.compute(self._snap(i * 0.1, 45.0, 45, 43.0, a_des=-0.10), saved_mph=45)
            self.assertEqual(dec.source, "cruise")

        # Interstate 78 mph with model casually preferring 72 mph (-0.25 m/s^2) -> silent (>60 mph needs >=10% and <=-0.40)
        arb.reset()
        for i in range(80):
            dec = arb.compute(self._snap(10.0 + i * 0.1, 78.0, 78, 72.0, a_des=-0.25), saved_mph=78)
            self.assertEqual(dec.source, "cruise")

    def test_curve_slowdown_smoothed_hysteresis_and_dwell_recovery(self) -> None:
        arb = TargetArbitrator(DaemonConfig(enable_autospeed=True, enable_vtsc=False))
        t = 0.0
        dec = arb.compute(self._snap(t, 45.0, 45, 45.0, a_des=0.0), saved_mph=45)
        self.assertEqual(dec.source, "cruise")
        # Model wants 30 mph with -0.6 m/s^2 -> glides down and activates
        activated = False
        for _ in range(40):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 45.0, 45, 30.0, a_des=-0.6), saved_mph=45)
            if dec.source == "autospeed":
                activated = True
        self.assertTrue(activated)
        self.assertLessEqual(dec.target_mph, 35)
        held = dec.target_mph

        # Small +-1.5 mph wiggle while in curve must NOT chatter
        for _ in range(20):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 33.0, held, held - 1.0, a_des=-0.1), saved_mph=45)
            self.assertEqual(dec.target_mph, held)

        # Road opens up to 45 mph -> climbs back up smoothly after dwell and releases
        for _ in range(120):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 35.0, held, 45.0, a_des=0.4), saved_mph=45)
        self.assertEqual(dec.source, "cruise")
        self.assertEqual(dec.target_mph, 45)

    def test_should_stop_respects_15_mph_floor_without_comfort_offset(self) -> None:
        arb = TargetArbitrator(DaemonConfig(enable_autospeed=True, enable_vtsc=False, floor_mph=15))
        t = 0.0
        arb.compute(self._snap(t, 35.0, 35, 35.0, a_des=0.0), saved_mph=35)
        for _ in range(100):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 25.0, 35, 0.0, a_des=-1.2, sstop=True), saved_mph=35)
        self.assertEqual(dec.source, "autospeed")
        self.assertEqual(dec.target_mph, 15)

    def test_physical_set_plus_holds_driver_48_without_rocketing_to_55(self) -> None:
        cfg = DaemonConfig(enable_autospeed=True, enable_vtsc=False)
        tp = SendingScheduler(cfg)
        t = 0.0
        clus = 55
        # Engage at 55 mph, then Autospeed walks cluster down toward ~44 mph (m_mph=42 + 2 offset)
        tp.step(self._snap(t, 55.0, clus, 55.0, a_des=0.0))
        for _ in range(80):
            t = round(t + 0.1, 2)
            cmd = tp.step(self._snap(t, 50.0, clus, 42.0, a_des=-0.6))
            if cmd.button == "set_dec":
                clus -= 1
        self.assertTrue(tp.arbitrator.auto_speed.active)
        self.assertEqual(tp.v_cruise_saved_mph, 55)
        self.assertLessEqual(clus, 46)

        # Driver taps Set+ up to 48
        t = round(t + 0.1, 2)
        tp.step(self._snap(t, 45.0, clus, 42.0, a_des=-0.6, physical_rx_buttons=("set_inc",)))
        t = round(t + 0.5, 2)
        clus = 48
        tp.step(self._snap(t, 46.0, clus, 42.0, a_des=-0.6))
        # After 2 s yield expires, Autospeed must hold 48 (neither Set- back to 45 nor Set+ up to 55)
        t = round(t + 2.5, 2)
        cmd = tp.step(self._snap(t, 48.0, clus, 42.0, a_des=-0.6))
        self.assertIsNone(cmd.button)
        self.assertEqual(cmd.target_mph, 48)
        self.assertEqual(tp.v_cruise_saved_mph, 55)

    def test_extract_model_autospeed(self) -> None:
        mv = SimpleNamespace(
            velocity=SimpleNamespace(t=[0.0, 2.0, 3.0, 5.0, 8.0, 10.0], x=[20.0, 19.0, 18.0, 15.0, 12.0, 10.0]),
            action=SimpleNamespace(desiredAcceleration=-0.55, shouldStop=False),
        )
        vp20, ades, sstop = extract_model_autospeed(mv)
        self.assertAlmostEqual(vp20, 10.0)
        self.assertAlmostEqual(ades, -0.55)
        self.assertFalse(sstop)
        self.assertAlmostEqual(extract_model_v_p80(mv), 15.0)

    def test_lead_car_inhibits_autospeed_and_releases_cleanly(self) -> None:
        arb = TargetArbitrator(DaemonConfig(enable_autospeed=True, enable_vtsc=False))
        t = 0.0
        # Following a lead at 50 m -> autospeed stays silent even if modelV2 drops sharply
        for _ in range(50):
            t = round(t + 0.1, 2)
            dec = arb.compute(
                self._snap(t, 45.0, 50, 28.0, a_des=-0.8, lead_status=True, lead_d_rel_m=50.0, lead_v_ms=35.0 * MPH_TO_MS),
                saved_mph=50,
            )
            self.assertEqual(dec.source, "cruise")
            self.assertFalse(arb.auto_speed.active)

        # Open road slowdown activates, then a lead appears within 120 m -> immediately releases
        for _ in range(40):
            t = round(t + 0.1, 2)
            dec = arb.compute(self._snap(t, 45.0, 50, 30.0, a_des=-0.7), saved_mph=50)
        self.assertEqual(dec.source, "autospeed")
        t = round(t + 0.1, 2)
        dec = arb.compute(
            self._snap(t, 36.0, 34, 30.0, a_des=-0.5, lead_status=True, lead_d_rel_m=60.0, lead_v_ms=34.0 * MPH_TO_MS),
            saved_mph=50,
        )
        self.assertEqual(dec.source, "cruise")
        self.assertFalse(arb.auto_speed.active)

    def test_snappy_recovery_on_pull_away_without_transport_stall(self) -> None:
        cfg = DaemonConfig(enable_autospeed=True, enable_vtsc=False, floor_mph=15)
        tp = SendingScheduler(cfg)
        t = 0.0
        clus = 35
        tp.step(self._snap(t, 35.0, clus, 35.0, a_des=0.0))
        for _ in range(60):
            t = round(t + 0.1, 2)
            cmd = tp.step(self._snap(t, 18.0, clus, 0.0, a_des=-1.2, sstop=True))
            if cmd.button == "set_dec":
                clus -= 1
        self.assertEqual(clus, 15)
        self.assertTrue(tp.arbitrator.auto_speed.active)

        # Light turns green: model demands +1.2 m/s^2 with p80=28 mph -> must step UP within 0.5 s (no 6 s stall)
        t = round(t + 0.25, 2)
        cmd = tp.step(
            self._snap(t, 16.0, clus, 21.0, a_des=1.2, sstop=False, model_v_p80_ms=28.0 / MS_TO_MPH)
        )
        self.assertFalse(tp.arbitrator.auto_speed.active)
        self.assertEqual(cmd.button, "set_inc")
        self.assertEqual(cmd.target_mph, 35)

    def test_speed_limit_plus_offset_and_highway_transition(self) -> None:
        cfg = DaemonConfig(enable_autospeed=True, enable_vtsc=False, autospeed_limit_offset_mph=5)
        tp = SendingScheduler(cfg)
        rc = Runtime(cfg, tp)
        t = 0.0
        clus = 45
        # Engage on 45 mph street -> immediately sets saved=50 (45 + 5)
        cmd = rc.step(self._snap(t, 45.0, clus, 45.0, speed_limit_valid=True, speed_limit_mph=45, speed_limit_source="map"))
        self.assertEqual(tp.v_cruise_saved_mph, 50)
        self.assertEqual(tp.saved_src, "autospeed")
        self.assertEqual(cmd.button, "set_inc")
        clus = 50
        t = round(t + 0.5, 2)
        rc.step(self._snap(t, 49.0, clus, 50.0, speed_limit_valid=True, speed_limit_mph=45, speed_limit_source="map"))

        # Driver nudges physical Set+ to 52 on same 45 road -> must NOT fight driver back to 50
        t = round(t + 0.2, 2)
        rc.step(self._snap(t, 50.0, clus, 50.0, speed_limit_valid=True, speed_limit_mph=45, physical_rx_buttons=("set_inc",)))
        clus = 52
        t = round(t + 0.2, 2)
        rc.step(self._snap(t, 51.0, clus, 52.0, speed_limit_valid=True, speed_limit_mph=45))
        t = round(t + 2.5, 2)
        rc.step(self._snap(t, 51.0, clus, 52.0, speed_limit_valid=True, speed_limit_mph=45))
        self.assertEqual(tp.v_cruise_saved_mph, 52)

        # Merge onto 70 mph highway -> after 1.5 s debounce, saved auto-raises to 75
        for _ in range(18):
            t = round(t + 0.1, 2)
            cmd = rc.step(self._snap(t, 55.0, clus, 65.0, speed_limit_valid=True, speed_limit_mph=70, speed_limit_source="map"))
        self.assertEqual(tp.v_cruise_saved_mph, 75)
        self.assertEqual(cmd.target_mph, 75)

        # Offset changed to +10 -> immediately updates saved to 80
        cfg.autospeed_limit_offset_mph = 10
        tp.arbitrator.auto_speed.forget_limit()
        t = round(t + 0.1, 2)
        rc.step(self._snap(t, 65.0, clus, 75.0, speed_limit_valid=True, speed_limit_mph=70, speed_limit_source="map"))
        self.assertEqual(tp.v_cruise_saved_mph, 80)


class TestRoadOffsets(unittest.TestCase):
    """AicbmAutospeedOffsetMode 1: one offset for streets, one for limits of 55 mph and up."""

    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.params, self.dir = make_params(self.tmp.name)

    def _put(self, **kw: str) -> None:
        for key, value in kw.items():
            (self.dir / key).write_text(value, encoding="utf-8")

    def _rig(self) -> tuple[DaemonConfig, AicbmParamsSync, Runtime]:
        cfg = DaemonConfig(enable_autospeed=True)
        ps = AicbmParamsSync(cfg, self.params)
        ps.load_initial()
        return cfg, ps, Runtime(cfg, SendingScheduler(cfg), params_sync=ps)

    def test_offset_by_limit(self) -> None:
        self._put(AicbmAutospeedOffset="2")
        cfg, _, _ = self._rig()
        self.assertEqual([cfg.limit_offset_for(x) for x in (25, 54, 55, 70)], [2, 2, 2, 2])
        self._put(AicbmAutospeedOffsetMode="1")
        cfg, _, _ = self._rig()
        self.assertEqual([cfg.limit_offset_for(x) for x in (25, 54, 55, 70)], [0, 0, 0, 0])
        self._put(AicbmAutospeedOffsetStreet="3", AicbmAutospeedOffsetHighway="5")
        cfg, _, _ = self._rig()
        self.assertEqual([cfg.limit_offset_for(x) for x in (25, 54, 55, 70)], [3, 3, 5, 5])
        self._put(AicbmAutospeedOffsetHighway="99")  # out of range: its default
        cfg, _, _ = self._rig()
        self.assertEqual((cfg.limit_offset_for(35), cfg.limit_offset_for(70)), (3, 0))

    def test_street_to_highway_moves_the_set_speed_once(self) -> None:
        self._put(AicbmEnabled="1", AicbmAutospeed="1", AicbmAutospeedOffsetMode="1", AicbmAutospeedOffsetStreet="3",
                  AicbmAutospeedOffsetHighway="5")
        _, _, rc = self._rig()
        saved = []
        for i in range(80):
            limit = 45 if i < 40 else 65
            rc.step(make_snap(now=i * 0.1, v_mph=48, cluster_mph=48, speed_limit_valid=True, speed_limit_mph=limit))
            saved.append(rc.scheduler.v_cruise_saved_mph)
        self.assertEqual([k for k, _ in itertools.groupby(saved)], [48, 70])

    def test_live_changes(self) -> None:
        self._put(AicbmEnabled="1", AicbmAutospeed="1", AicbmAutospeedOffset="2")
        cfg, _, rc = self._rig()
        snap = {"v_mph": 47, "cluster_mph": 47, "speed_limit_valid": True, "speed_limit_mph": 45}
        rc.step(make_snap(now=1.0, **snap))
        self.assertEqual(rc.scheduler.v_cruise_saved_mph, 47)
        self._put(AicbmAutospeedOffsetMode="1", AicbmAutospeedOffsetStreet="6", AicbmAutospeedOffsetHighway="5")
        evs = rc.poll(make_snap(now=2.0, **snap))
        self.assertIn("offset=+6/+5(street/highway)", evs[0]["applied"])
        rc.step(make_snap(now=2.1, **snap))
        self.assertEqual(rc.scheduler.v_cruise_saved_mph, 51)
        self.assertEqual((cfg.autospeed_limit_offset_mph, cfg.limit_offset_for(45)), (2, 6))
        self._put(AicbmAutospeedOffsetMode="0")
        rc.poll(make_snap(now=4.0, **snap))
        self.assertEqual(cfg.limit_offset_for(45), 2)


if __name__ == "__main__":
    unittest.main()
