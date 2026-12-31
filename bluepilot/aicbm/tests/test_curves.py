"""Slowing for curves."""
from __future__ import annotations

import dataclasses
import itertools
import json
import pathlib
import tempfile
import unittest
from types import SimpleNamespace
from bluepilot.aicbm.car_data import VehicleSnapshot
from bluepilot.aicbm.config import (
    AICBM_CURVE_AMOUNTS,
    AICBM_CURVE_FEEL_PARAM,
    CURVE_A_LITTLE,
    CURVE_A_LOT,
    CURVE_MEDIUM,
    DaemonConfig,
    MPH_TO_MS,
    MS_TO_MPH,
    apply_aicbm_preset,
    load_aicbm_tuning,
)
from bluepilot.aicbm.curves import SCC_V_HORIZON_S, SCC_V_LAT_ACCEL_MAX, SCC_V_MIN_MS, vision_curve_speed
from bluepilot.aicbm.scheduler import TargetArbitrator, TargetDecision
from bluepilot.aicbm.tests.helpers import SendingScheduler, make_snap


class TestCurveFeel(unittest.TestCase):
    """Watchlist #7: curve target floor (posted limit / current speed) and slower curve Set- pace, whatever AicbmCurveFeel is."""

    @staticmethod
    def _preset_cfg(feel: int | None, **kw) -> DaemonConfig:
        cfg = DaemonConfig(**kw)
        if feel is not None:
            lbl = apply_aicbm_preset(cfg, AICBM_CURVE_FEEL_PARAM, feel)
            assert lbl == f"curveFeel={feel}", lbl
        return cfg

    @staticmethod
    def _curve_decision(cfg, *, saved: int, v_mph: float, limit_mph: int | None, v_target_mph: float) -> TargetDecision:
        arb = TargetArbitrator(cfg)
        kw = {"v_mph": v_mph, "cluster_mph": saved,
                  "scc_vision_enabled": True, "scc_vision_active": True,
                  "scc_vision_v_target_ms": v_target_mph * MPH_TO_MS}
        if limit_mph is not None:
            kw.update(speed_limit_valid=True, speed_limit_mph=limit_mph, speed_limit_source="map")
        arb.compute(make_snap(now=1.0, **kw), saved_mph=saved)
        return arb.compute(make_snap(now=1.4, **kw), saved_mph=saved)

    def test_owner_77_to_68_episode_clamps_by_preset(self) -> None:
        # 2026-12-27 t=8158.9: saved 77, v 76, limit 70, VTSC target 62. First step only: the target follows
        # the car down from there (test_every_preset_reaches_the_curve_speed)
        for feel, want in ((None, 66), (0, 66), (1, 66), (2, 66)):
            dec = self._curve_decision(self._preset_cfg(feel), saved=77, v_mph=76.0, limit_mph=70,
                                       v_target_mph=62.0)
            self.assertEqual(dec.source, "sccVision", f"feel={feel}")
            self.assertEqual(dec.target_mph, want, f"feel={feel}")
            self.assertEqual(dec.reason, f"vtsc={want}mph", f"feel={feel}")

    def test_every_preset_reaches_the_curve_speed(self) -> None:
        # A ramp or sharp bend can need far less than the posted limit: no preset may stop short of the curve's
        # speed because of the limit, whether the set speed is over, at or under it.
        for feel in (None, 0, 1, 2):
            for src, saved, limit, curve in (("vision", 60, 55, 45), ("vision", 55, 55, 42), ("map", 55, 55, 42),
                                             ("vision", 60, 65, 45), ("map", 70, 70, 50), ("vision", 60, None, 45)):
                with self.subTest(feel=feel, src=src, saved=saved, limit=limit):
                    arb = TargetArbitrator(self._preset_cfg(feel, enable_mtsc=True))
                    kw = {f"scc_{src}_enabled": True, f"scc_{src}_active": True, f"scc_{src}_v_target_ms": curve * MPH_TO_MS}
                    if limit is not None:
                        kw |= {"speed_limit_valid": True, "speed_limit_mph": limit}
                    v, targets = float(saved), []
                    for i in range(400):  # stock ACC slows the car toward the set speed
                        dec = arb.compute(make_snap(now=1.0 + i * 0.1, v_mph=v, cluster_mph=saved, **kw), saved_mph=saved)
                        targets.append(dec.target_mph)
                        v = max(float(dec.target_mph), v - 0.2)
                    self.assertEqual(targets[-1], curve)
                    self.assertEqual(targets, sorted(targets, reverse=True))

    def test_floor_is_relative_to_current_speed(self) -> None:
        dec_b = self._curve_decision(self._preset_cfg(1), saved=77, v_mph=76.0, limit_mph=None, v_target_mph=50.0)
        self.assertEqual(dec_b.target_mph, 66)   # 76 - 10
        dec_g = self._curve_decision(self._preset_cfg(0), saved=77, v_mph=76.0, limit_mph=None, v_target_mph=50.0)
        self.assertEqual(dec_g.target_mph, 66)   # the same step for every amount

    def test_mtsc_curve_gets_the_same_floor(self) -> None:
        cfg = self._preset_cfg(1, enable_mtsc=True)
        arb = TargetArbitrator(cfg)
        kw = {"v_mph": 76.0, "cluster_mph": 77, "scc_map_enabled": True, "scc_map_active": True,
                  "scc_map_v_target_ms": 62.0 * MPH_TO_MS, "speed_limit_valid": True, "speed_limit_mph": 70}
        arb.compute(make_snap(now=1.0, **kw), saved_mph=77)
        dec = arb.compute(make_snap(now=1.4, **kw), saved_mph=77)
        self.assertEqual((dec.target_mph, dec.source), (66, "sccMap"))

    def test_preset_labels_and_invalid_index(self) -> None:
        cfg = DaemonConfig()
        self.assertEqual(apply_aicbm_preset(cfg, AICBM_CURVE_FEEL_PARAM, 0), "curveFeel=0")
        self.assertEqual((cfg.curve_amount, cfg.curve_below_current_mph, cfg.curve_set_minus_interval_s), (0, 10, 0.30))
        self.assertIsNone(apply_aicbm_preset(cfg, AICBM_CURVE_FEEL_PARAM, 9))
        self.assertEqual(cfg.curve_amount, 0)  # invalid index leaves cfg untouched

    @staticmethod
    def _run_curve(cfg, saved: int, v_mph: float, limit: int, v_target: float) -> tuple[list, int]:
        """Engage at `saved`, hold a VTSC demand, emulate a 0.25 s cluster ACK per Set- press."""
        tr = SendingScheduler(cfg)
        cluster, t, acks, presses = saved, 0.0, [], []
        tr.step(make_snap(now=t, v_mph=v_mph, cluster_mph=cluster))
        kw = {"v_mph": v_mph, "scc_vision_enabled": True, "scc_vision_active": True,
                  "scc_vision_v_target_ms": v_target * MPH_TO_MS,
                  "speed_limit_valid": True, "speed_limit_mph": limit}
        while t < 10.0:
            t = round(t + 0.05, 2)
            for a in [a for a in acks if a[0] <= t]:
                cluster += a[1]
                acks.remove(a)
            cmd = tr.step(make_snap(now=t, cluster_mph=cluster, **kw))
            if cmd.button == "set_dec":
                presses.append(t)
                acks.append((t + 0.25, -1))
        return presses, cluster

    def test_curve_set_minus_pace_is_the_same_for_every_amount(self) -> None:
        for feel, min_gap, want_presses, want_end in ((0, 0.30, 11, 66), (1, 0.30, 11, 66), (2, 0.30, 11, 66)):
            presses, cluster = self._run_curve(self._preset_cfg(feel), 77, 76.0, 70, 62.0)
            self.assertEqual(len(presses), want_presses, f"feel={feel}")
            self.assertEqual(cluster, want_end, f"feel={feel}")
            gaps = [round(b - a, 2) for a, b in itertools.pairwise(presses)]
            self.assertTrue(all(g >= min_gap - 0.001 for g in gaps), (feel, gaps))

    def test_curve_floor_tuning_json_and_bounds(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            path = pathlib.Path(td) / "aicbm_tuning.json"
            cfg = DaemonConfig()
            path.write_text(json.dumps({"curve_below_limit_mph": 4, "curve_below_current_mph": 12,
                                        "curve_set_minus_interval_s": 0.35}), encoding="utf-8")
            _applied, warnings = load_aicbm_tuning(cfg, str(path))
            self.assertEqual(warnings, [])
            self.assertEqual((cfg.curve_below_limit_mph, cfg.curve_below_current_mph,
                              cfg.curve_set_minus_interval_s), (4, 12, 0.35))
            path.write_text(json.dumps({"curve_below_limit_mph": 120}), encoding="utf-8")
            _, warnings = load_aicbm_tuning(cfg, str(path))
            self.assertEqual(len(warnings), 1)
            self.assertEqual(cfg.curve_below_limit_mph, 4)


class TestCurveAmount(unittest.TestCase):
    """AicbmCurveFeel ("Slow for Curves"): how much to slow for a Vision curve."""

    @staticmethod
    def _entering(v_mph: float, pred: float, limit: float = 1.83, measured: float = 0.0, now: float = 1.0) -> VehicleSnapshot:
        """What sunnypilot publishes while entering a bend (its real controller: test_against_sunnypilots_controller)."""
        a = -0.2 - 0.8 * min(1.0, max(0.0, (pred - 1.3) / 1.7))
        return make_snap(now=now, v_mph=v_mph, cluster_mph=round(v_mph), scc_vision_enabled=True, scc_vision_active=True,
                         scc_vision_entering=True, scc_vision_a_target_ms2=a, scc_vision_pred_lat_accel_ms2=pred,
                         scc_vision_v_target_ms=max(v_mph * MPH_TO_MS * (limit / pred) ** 0.5, SCC_V_MIN_MS) + 4.0 * a,
                         lat_accel_ms2=measured)

    def _mph(self, snap: VehicleSnapshot, amount: int) -> float:
        return vision_curve_speed(snap, amount) * MS_TO_MPH

    def test_vision_constants_match_sunnypilot(self) -> None:
        from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import vision_controller as vc
        self.assertAlmostEqual(SCC_V_MIN_MS, vc.MIN_V)
        self.assertEqual(SCC_V_HORIZON_S, vc._NO_OVERSHOOT_TIME_HORIZON)
        self.assertEqual(SCC_V_LAT_ACCEL_MAX, vc._A_LAT_REG_MAX)

    def test_against_sunnypilots_controller(self) -> None:
        from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import vision_controller as vc
        for v_mph in (30.0, 55.0, 75.0):
            for pred in (1.5, 2.45, 3.5):
                with self.subTest(v=v_mph, pred=pred):
                    ctl = vc.SmartCruiseControlVision()
                    ctl.enabled = True
                    ctl._update_params = lambda: None
                    v = v_mph * MPH_TO_MS
                    sm = {"modelV2": SimpleNamespace(orientationRate=SimpleNamespace(z=[pred / v] * 33),
                                                     velocity=SimpleNamespace(x=[v] * 33)),
                          "controlsState": SimpleNamespace(curvature=0.0)}
                    for _ in range(4):
                        ctl.update(sm, True, False, v, 0.0, v)
                    self.assertEqual(str(ctl.state), str(vc.VisionState.entering))
                    snap = make_snap(v_mph=v_mph, scc_vision_v_target_ms=ctl.output_v_target, scc_vision_entering=True,
                                     scc_vision_a_target_ms2=ctl.output_a_target,
                                     scc_vision_pred_lat_accel_ms2=ctl.max_pred_lat_acc)
                    curve = v * (vc._A_LAT_REG_MAX / pred) ** 0.5
                    self.assertAlmostEqual(vision_curve_speed(snap, CURVE_A_LOT), ctl.output_v_target)
                    self.assertAlmostEqual(vision_curve_speed(snap, CURVE_MEDIUM), curve, places=5)
                    self.assertAlmostEqual(vision_curve_speed(snap, CURVE_A_LITTLE), curve / 0.8 ** 0.5, places=5)

    def test_the_75_mph_bend(self) -> None:
        snap = self._entering(75.0, 2.45)
        for amount, want in ((CURVE_A_LITTLE, 72.5), (CURVE_MEDIUM, 64.8), (CURVE_A_LOT, 58.2)):
            self.assertAlmostEqual(self._mph(snap, amount), want, delta=0.5)

    def test_a_little_gives_way_to_medium_in_a_bend_that_really_is_sharp(self) -> None:
        got = [self._mph(self._entering(75.0, 2.0, measured=m), CURVE_A_LITTLE) for m in (0.0, 1.6, 1.9, 2.0, 2.5)]
        medium = self._mph(self._entering(75.0, 2.0), CURVE_MEDIUM)
        self.assertEqual(got[0], got[1])  # an ordinary bend
        self.assertEqual(got, sorted(got, reverse=True))
        self.assertAlmostEqual(got[3], medium)
        self.assertAlmostEqual(got[4], medium)

    def test_mid_bend_correction_stays(self) -> None:
        # Turning: a_target is sunnypilot slowing for the force the car measures, not for the prediction
        snap = make_snap(v_mph=60, scc_vision_v_target_ms=22.0, scc_vision_a_target_ms2=-0.4,
                         scc_vision_pred_lat_accel_ms2=3.0, lat_accel_ms2=3.0)
        for amount in AICBM_CURVE_AMOUNTS:
            self.assertAlmostEqual(vision_curve_speed(snap, amount), 22.0)

    def test_bad_inputs_and_no_curve(self) -> None:
        snap = self._entering(75.0, 2.45)
        for amount in AICBM_CURVE_AMOUNTS:
            self.assertEqual(vision_curve_speed(make_snap(), amount), 255.0)
            nan_a = dataclasses.replace(snap, scc_vision_a_target_ms2=float("nan"))
            self.assertEqual(vision_curve_speed(nan_a, amount), snap.scc_vision_v_target_ms)
        for pred in (0.0, float("nan")):
            bad = dataclasses.replace(snap, scc_vision_pred_lat_accel_ms2=pred)
            self.assertEqual(self._mph(bad, CURVE_A_LITTLE), self._mph(snap, CURVE_MEDIUM))

    def test_arbitrator_uses_it(self) -> None:
        for amount, want in ((CURVE_A_LITTLE, 72), (CURVE_MEDIUM, 65), (CURVE_A_LOT, 65)):  # a lot: 10 mph a step
            arb = TargetArbitrator(DaemonConfig(curve_amount=amount))
            for now in (1.0, 1.4):
                dec = arb.compute(self._entering(75.0, 2.45, now=now), saved_mph=75)
            self.assertEqual((dec.source, dec.target_mph), ("sccVision", want))


if __name__ == "__main__":
    unittest.main()
