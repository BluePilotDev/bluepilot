"""Settings, the sunnypilot switch and availability."""
from __future__ import annotations

import io
import json
import os
import pathlib
import pty
import tempfile
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from typing import Any
from unittest import mock
from bluepilot.aicbm import availability
from bluepilot.aicbm.aicbm_daemon import build_arg_parser, run_daemon
from bluepilot.aicbm.availability import AICBM_ENABLED_PARAM
from bluepilot.aicbm.config import (
    AICBM_CURVE_AMOUNTS,
    AICBM_CURVE_FEEL_PARAM,
    AICBM_DEBUG_PARAM,
    AICBM_GAP_BAND_PARAMS,
    AICBM_GAP_CUSTOM,
    AICBM_GAP_PROFILES,
    AICBM_GAP_PROFILE_PARAM,
    AICBM_GAP_RAIN_PARAM,
    AICBM_OFFSET_MODE_PARAM,
    AICBM_OFFSET_PARAM,
    AICBM_OFFSET_ROAD_PARAMS,
    AICBM_PREBRAKE_FEELS,
    AICBM_PREBRAKE_FEEL_PARAM,
    AICBM_TRANSPORTS,
    AICBM_TRANSPORT_PARAM,
    AUTOSPEED_OFFSET_MAX,
    AUTOSPEED_OFFSET_MIN,
    CURVE_A_LITTLE,
    CURVE_A_LOT,
    DaemonConfig,
    MPH_TO_MS,
    load_aicbm_tuning,
)
from bluepilot.aicbm.runtime import AICBM_FEATURE_PARAMS, AicbmParamsSync, DashcamLock, Runtime
from bluepilot.aicbm.tests.helpers import (
    NO_FADE,
    FakeCarControlSP,
    REPO_ROOT,
    SendingGapController,
    SendingScheduler,
    fake_cereal,
    make_params,
    make_snap,
    watch_loop,
)


class ToyDrive:
    """Closed loop for dashcam-lock tests: cluster follows each daemon press 0.15 s later."""

    def __init__(self, cfg: DaemonConfig, cluster: int = 45, params: Any = None):
        self.cfg = cfg
        self.tp = SendingScheduler(cfg)
        self.gap = SendingGapController(cfg)
        self.lock = DashcamLock(self.tp, self.gap, params)
        self.runtime = Runtime(cfg, self.tp, self.gap, self.lock)
        self.cluster, self.t, self.acks, self.presses = cluster, 10.0, [], []

    def tick(self, v_mph: float = 45.0, **kw):
        self.t += 0.05
        for a in [a for a in self.acks if a[0] <= self.t]:
            self.cluster += a[1]
            self.acks.remove(a)
        snap = make_snap(now=self.t, v_mph=v_mph, cluster_mph=self.cluster, **kw)
        self.lock.poll(snap)
        cmd = self.runtime.step(snap)
        if cmd.button in ("set_dec", "set_inc"):
            self.acks.append((self.t + 0.15, -1 if cmd.button == "set_dec" else 1))
            self.presses.append((round(self.t, 2), cmd.button, cmd.source))
        return snap, cmd

    def follow_closing_lead(self, secs: float, start_d: float = 60.0):
        d_m = start_d
        snap = None
        for _ in range(int(secs / 0.05)):
            d_m = max(8.0, d_m - 0.05 * 15 * MPH_TO_MS)
            snap, _ = self.tick(lead_status=True, lead_d_rel_m=d_m, lead_v_ms=30 * MPH_TO_MS)
        return snap


class TestDashcamLock(unittest.TestCase):
    """BluePilot enable-sunnypilot switch off = daemon sends nothing; changes apply only when parked."""

    def setUp(self):
        import tempfile
        self._tmp = tempfile.TemporaryDirectory()
        self.params, folder = make_params(self._tmp.name)
        self.param = folder / "OpenpilotEnabledToggle"

    def tearDown(self):
        self._tmp.cleanup()

    def switch(self, on: bool):
        self.param.write_bytes(b"1" if on else b"0")

    def drive(self, on: bool = True) -> ToyDrive:
        self.switch(on)
        return ToyDrive(
            DaemonConfig(enable_lead_prebrake=True, enable_auto_resume=True, enable_saved_restore=True, **NO_FADE),
            params=self.params,
        )

    def test_switch_off_at_start_sends_nothing_however_close_the_lead(self):
        drv = self.drive(on=False)
        self.assertTrue(drv.lock.dashcam)
        snap = drv.follow_closing_lead(15.0)
        self.assertEqual(drv.presses, [])
        self.assertEqual(drv.runtime.step(snap).reason, "dashcam")
        _, cmd = drv.tick(v_mph=0.0, standstill=True, lead_status=True, lead_d_rel_m=60.0)
        self.assertIsNone(cmd.button, "no auto-resume either")

    def test_same_drive_with_the_switch_on_does_press(self):
        drv = self.drive(on=True)
        self.assertFalse(drv.lock.dashcam)
        drv.follow_closing_lead(15.0)
        self.assertGreater(len(drv.presses), 0)

    def test_switching_off_while_cruising_waits_for_cruise_off_then_stays_quiet(self):
        drv = self.drive(on=True)
        drv.tick()
        self.switch(False)
        for _ in range(40):
            drv.tick()
        self.assertFalse(drv.lock.dashcam, "no change while moving with cruise on")
        self.assertTrue(drv.lock.waiting)
        for _ in range(30):
            drv.tick(cruise_enabled=False)
        self.assertTrue(drv.lock.dashcam)
        self.assertFalse(drv.lock.waiting)
        n = len(drv.presses)
        drv.follow_closing_lead(15.0)
        self.assertEqual(drv.presses[n:], [])

    def test_switching_back_on_resumes_only_when_parked(self):
        drv = self.drive(on=False)
        drv.tick()
        self.switch(True)
        for _ in range(40):
            drv.tick()
        self.assertTrue(drv.lock.dashcam, "still quiet while moving with cruise on")
        for _ in range(30):
            drv.tick(v_mph=0.0, standstill=True)
        self.assertFalse(drv.lock.dashcam)
        drv.follow_closing_lead(15.0)
        self.assertGreater(len(drv.presses), 0)

    def test_entering_the_lock_drops_saved_speed_and_memory(self):
        drv = self.drive(on=True)
        drv.follow_closing_lead(3.0)
        drv.tp.memory.mph = 45
        self.switch(False)
        for _ in range(30):
            drv.tick(cruise_enabled=False)
        self.assertTrue(drv.lock.dashcam)
        self.assertIsNone(drv.tp.memory.mph)
        self.assertIsNone(drv.tp.hold_target_mph)

    def test_param_reading(self):
        lock = DashcamLock(SendingScheduler(DaemonConfig()), None, self.params)
        self.assertTrue(lock._read_op_switch(False), "missing param = on, as openpilot treats it")
        self.param.write_bytes(b"0\n")
        self.assertFalse(lock._read_op_switch(True))
        self.param.write_bytes(b"1")
        self.assertTrue(lock._read_op_switch(False))
        none = DashcamLock(SendingScheduler(DaemonConfig()))
        self.assertFalse(none.dashcam, "no params = never locked")

    def test_a_failed_read_keeps_the_last_answer(self):
        lock = DashcamLock(SendingScheduler(DaemonConfig()), None, SimpleNamespace(get=lambda *_a, **_k: 1 / 0))
        self.assertTrue(lock.dashcam, "can't tell at the start = send nothing")
        self.assertFalse(lock._read_op_switch(False))
        self.assertTrue(lock._read_op_switch(True))


class TestAicbmParamsAndTuning(unittest.TestCase):
    """Phase 1 A-ICBM contract: openpilot Params two-way sync, /data/aicbm_tuning.json, and sunnylink parity."""

    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.root = pathlib.Path(self.tmp.name)
        self.params, self.params_dir = make_params(self.root / "params")
        self.tuning_path = self.root / "aicbm_tuning.json"

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def _put(self, key: str, value: str) -> None:
        (self.params_dir / key).write_text(value, encoding="utf-8")

    def test_load_initial_overrides_only_present_params(self) -> None:
        self._put("AicbmEnabled", "0")
        self._put("AicbmLeadPrebrake", "0")
        self._put("AicbmAutospeed", "1")
        self._put("AicbmAutospeedOffset", "9")
        self._put("AicbmDebug", "1")
        # Absent params (e.g. AicbmAntiSurge) keep CLI/config defaults; Vision/Map follow SmartCruiseControl* directly.
        cfg = DaemonConfig(enable_vtsc=True, enable_lead_prebrake=True, enable_antisurge=True, enable_autospeed=False)
        ps = AicbmParamsSync(cfg, self.params, initial_debug=False)
        applied = ps.load_initial()
        self.assertFalse(ps.enabled)
        self.assertTrue(ps.debug)
        self.assertTrue(cfg.enable_vtsc)
        self.assertTrue(cfg.enable_antisurge)
        self.assertFalse(cfg.enable_lead_prebrake)
        self.assertTrue(cfg.enable_autospeed)
        self.assertEqual(cfg.autospeed_limit_offset_mph, 9)
        self.assertIn("offset=+9", applied)

        self.assertTrue(cfg.enable_dynamic_gap)  # no file: the default from params_keys.h

        # Out-of-range offset is safely ignored
        self._put("AicbmAutospeedOffset", "99")
        cfg2 = DaemonConfig(autospeed_limit_offset_mph=5)
        AicbmParamsSync(cfg2, self.params).load_initial()
        self.assertEqual(cfg2.autospeed_limit_offset_mph, 5)

    def test_live_param_poll_safety_gates_and_pending_apply(self) -> None:
        self._put("AicbmEnabled", "1")
        self._put("AicbmDynamicGap", "0")
        cfg = DaemonConfig(
            enable_vtsc=True, enable_lead_prebrake=True, enable_antisurge=True,
            enable_dynamic_gap=False, enable_autospeed=False,
        )
        ps = AicbmParamsSync(cfg, self.params, initial_debug=False)
        ps.load_initial()
        tp = SendingScheduler(cfg)
        gc = SendingGapController(cfg)
        rc = Runtime(cfg, tp, gc, params_sync=ps)

        # Mid-drive: turning leadPrebrake OFF applies immediately; turning dynamicGap ON pends; autospeed ON applies immediately
        self._put("AicbmLeadPrebrake", "0")
        self._put("AicbmDynamicGap", "1")
        self._put("AicbmAutospeed", "1")
        self._put("AicbmAutospeedOffset", "7")
        self._put("AicbmDebug", "1")
        evs = rc.poll(make_snap(now=1.0, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertFalse(cfg.enable_lead_prebrake)
        self.assertFalse(cfg.enable_dynamic_gap)  # held pending until cruise off / standstill
        self.assertIn("dynamicGap", ps.pending_features)
        self.assertTrue(cfg.enable_autospeed)
        self.assertEqual(cfg.autospeed_limit_offset_mph, 7)
        self.assertTrue(ps.debug)
        self.assertTrue(any(e.get("event") == "aicbm_params" for e in evs))

        # At standstill: pending dynamicGap activates automatically
        rc.poll(make_snap(now=2.5, v_mph=0.0, cluster_mph=65, cruise_enabled=True, standstill=True))
        self.assertTrue(cfg.enable_dynamic_gap)
        self.assertEqual(ps.pending_features, {})

        # AicbmEnabled=0 quiets immediately even while engaged; AicbmEnabled=1 waits until cruise off / standstill
        self._put("AicbmEnabled", "0")
        evs = rc.poll(make_snap(now=4.0, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertIsNotNone(rc.quiet_reason)
        self.assertTrue(any(e.get("event") == "aicbm_enabled" and e["on"] is False for e in evs))
        cmd = rc.step(make_snap(now=4.1, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertIsNone(cmd.button)
        self.assertEqual(cmd.reason, "aicbm_disabled")

        self._put("AicbmEnabled", "1")
        rc.poll(make_snap(now=5.5, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertIsNotNone(rc.quiet_reason)
        self.assertTrue(ps.waiting_enable)

        evs = rc.poll(make_snap(now=7.0, v_mph=65, cluster_mph=0, cruise_enabled=False))
        self.assertIsNone(rc.quiet_reason)
        self.assertFalse(ps.waiting_enable)
        self.assertTrue(any(e.get("event") == "aicbm_enabled" and e["on"] is True for e in evs))

    def test_aicbm_tuning_json_validates_types_ranges_and_bands(self) -> None:
        self.tuning_path.write_text(json.dumps({
            "lead_prebrake_max_ttc_s": 24.5,
            "antisurge_ramp_max_mph_s": 3.5,
            "floor_mph": 20,
            "gap_band_edges_mph": [30, 50],
            "gap_band_bars": [1, 2, 3],
            "gap_rain_hold_s": 60.0,
            "gap_cutin_min_v_mph": 55.0,
            "gap_cutin_hold_s": 10.0,
            "gap_cutin_inhibit_in_rain": False,
            # Invalid entries that must be rejected cleanly without raising
            "curve_max_drop_frac": 0.99,
            "lead_follow_cap_margin_mph": True,
            "gap_cutin_inhibit_in_rain_bad": "yes",
            "gap_band_edges_mph_bad": [50, 30],
            "recovery_dwell_s": "fast",
            "unknown_knob": 42,
        }), encoding="utf-8")
        cfg = DaemonConfig()
        applied, warnings = load_aicbm_tuning(cfg, str(self.tuning_path))
        self.assertEqual(cfg.lead_prebrake_max_ttc_s, 24.5)
        self.assertEqual(cfg.antisurge_ramp_max_mph_s, 3.5)
        self.assertEqual(cfg.floor_mph, 20)
        self.assertEqual(cfg.gap_band_edges_mph, (30.0, 50.0))
        self.assertEqual(cfg.gap_band_bars, (1, 2, 3))
        self.assertEqual(cfg.gap_rain_hold_s, 60.0)
        self.assertEqual(cfg.gap_cutin_min_v_mph, 55.0)
        self.assertEqual(cfg.gap_cutin_hold_s, 10.0)
        self.assertFalse(cfg.gap_cutin_inhibit_in_rain)
        self.assertEqual(cfg.curve_max_drop_frac, 0.30)  # unchanged
        self.assertEqual(cfg.lead_follow_cap_margin_mph, 3)  # unchanged
        self.assertEqual(len(applied), 9)
        self.assertEqual(len(warnings), 6)

        # Cross-field invariants & hysteresis-safe gap_band_edges validation (H1)
        inv_path = self.root / "invert.json"
        inv_path.write_text(json.dumps({
            "lead_prebrake_max_ttc_s": 28.0,
            "recovery_hold_lead_ttc_s": 25.0,
            "antisurge_ramp_base_mph_s": 4.2,
            "antisurge_ramp_max_mph_s": 3.0,
            "gap_cutin_inhibit_in_rain": "not_a_bool",
            "gap_band_edges_mph": [35, 40],  # span 5 < 2*hyst (10) -> must warn & keep prior, never crash
        }), encoding="utf-8")
        cfg_inv = DaemonConfig()
        _, w_inv = load_aicbm_tuning(cfg_inv, str(inv_path))
        self.assertEqual(cfg_inv.lead_prebrake_max_ttc_s, 28.0)
        self.assertEqual(cfg_inv.recovery_hold_lead_ttc_s, 32.0)  # auto-raised to >= prebrake + 4 s
        self.assertEqual(cfg_inv.antisurge_ramp_base_mph_s, 4.2)
        self.assertEqual(cfg_inv.antisurge_ramp_max_mph_s, 4.2)  # auto-raised to >= base
        self.assertTrue(cfg_inv.gap_cutin_inhibit_in_rain)  # invalid non-bool ignored
        self.assertEqual(cfg_inv.gap_band_edges_mph, (35.0, 55.0))
        self.assertEqual(len(w_inv), 4)
        # DynamicGapController must succeed without raising ValueError / SystemExit
        self.assertIsNotNone(SendingGapController(cfg_inv))

        # Low band edge < gap_hysteresis_mph (5 mph) is also rejected so band 2 can return to band 1
        low_path = self.root / "low_edge.json"
        low_path.write_text(json.dumps({"gap_band_edges_mph": [3, 20]}), encoding="utf-8")
        _, w_low = load_aicbm_tuning(cfg_inv, str(low_path))
        self.assertEqual(cfg_inv.gap_band_edges_mph, (35.0, 55.0))
        self.assertEqual(len(w_low), 1)

        # Missing or malformed JSON never raises
        a_miss, w_miss = load_aicbm_tuning(cfg, str(self.root / "missing.json"))
        self.assertEqual((a_miss, w_miss), ([], []))
        bad = self.root / "bad.json"
        bad.write_text("{not json", encoding="utf-8")
        a_bad, w_bad = load_aicbm_tuning(cfg, str(bad))
        self.assertEqual(a_bad, [])
        self.assertEqual(len(w_bad), 1)

    def test_aicbm_schema_parity_with_params_keys_and_sunnylink(self) -> None:
        repo = REPO_ROOT
        hdr = (repo / "openpilot" / "common" / "params_keys.h").read_text(encoding="utf-8")
        ui = json.loads((repo / "openpilot" / "sunnypilot" / "sunnylink" / "settings_ui.json").read_text(encoding="utf-8"))
        cruise = next(p for p in ui["panels"] if p["id"] == "cruise")
        sp = next(s for s in cruise["sections"][0]["sub_panels"] if s["id"] == "aicbm_settings")
        self.assertEqual(sp["trigger_key"], AICBM_ENABLED_PARAM)
        # The master toggle is its own row: it must not need stock ICBM, which the TRON Fords don't have
        master = next(i for i in cruise["sections"][0]["items"] if i["key"] == AICBM_ENABLED_PARAM)
        self.assertNotIn("icbm_available", json.dumps(master["visibility"]))
        ui_keys = {AICBM_ENABLED_PARAM} | {it["key"] for it in sp["items"]}
        expected = {
            AICBM_ENABLED_PARAM,
            AICBM_TRANSPORT_PARAM,
            AICBM_OFFSET_PARAM,
            AICBM_DEBUG_PARAM,
            AICBM_GAP_PROFILE_PARAM,
            AICBM_PREBRAKE_FEEL_PARAM,
            AICBM_OFFSET_MODE_PARAM,
            *AICBM_OFFSET_ROAD_PARAMS,
            AICBM_CURVE_FEEL_PARAM,
            AICBM_GAP_RAIN_PARAM,
            *AICBM_GAP_BAND_PARAMS,
            *AICBM_FEATURE_PARAMS.values(),
        }
        self.assertEqual(ui_keys, expected)
        int_keys = {
            AICBM_TRANSPORT_PARAM,
            AICBM_OFFSET_PARAM,
            AICBM_GAP_PROFILE_PARAM,
            AICBM_PREBRAKE_FEEL_PARAM,
            AICBM_OFFSET_MODE_PARAM,
            *AICBM_OFFSET_ROAD_PARAMS,
            AICBM_CURVE_FEEL_PARAM,
            AICBM_GAP_RAIN_PARAM,
            *AICBM_GAP_BAND_PARAMS,
        }
        for k in expected:
            want_type = "INT" if k in int_keys else "BOOL"
            self.assertIn(f'{{"{k}", {{PERSISTENT | BACKUP, {want_type},', hdr)
        by_key = {it["key"]: it for it in sp["items"]}
        self.assertEqual(by_key[AICBM_OFFSET_PARAM]["min"], AUTOSPEED_OFFSET_MIN)
        self.assertEqual(by_key[AICBM_OFFSET_PARAM]["max"], AUTOSPEED_OFFSET_MAX)
        self.assertEqual([o["value"] for o in by_key[AICBM_TRANSPORT_PARAM]["options"]], sorted(AICBM_TRANSPORTS))
        # Software (Panda) is the default and needs nothing else turned on
        self.assertIn('{"AicbmTransport", {PERSISTENT | BACKUP, INT, "1"}}', hdr)
        self.assertFalse([o for o in by_key[AICBM_TRANSPORT_PARAM]["options"] if "enablement" in o])
        self.assertEqual([o["value"] for o in by_key[AICBM_GAP_PROFILE_PARAM]["options"]],
                         [*sorted(AICBM_GAP_PROFILES), AICBM_GAP_CUSTOM])
        # Custom rows show only while Custom is picked, and start at the daemon's own per-band defaults.
        for k, dflt in zip(AICBM_GAP_BAND_PARAMS, DaemonConfig().gap_band_bars, strict=False):
            self.assertEqual([o["value"] for o in by_key[k]["options"]], [1, 2, 3, 4])
            self.assertEqual(by_key[k]["visibility"],
                             [{"type": "param", "key": AICBM_GAP_PROFILE_PARAM, "equals": AICBM_GAP_CUSTOM}])
            self.assertIn(f'{{"{k}", {{PERSISTENT | BACKUP, INT, "{dflt}"}}}}', hdr)
        self.assertEqual([o["value"] for o in by_key[AICBM_GAP_RAIN_PARAM]["options"]], [0, 1, 2, 3])
        self.assertIn(f'{{"{AICBM_GAP_RAIN_PARAM}", {{PERSISTENT | BACKUP, INT, "1"}}}}', hdr)
        self.assertEqual([o["value"] for o in by_key[AICBM_PREBRAKE_FEEL_PARAM]["options"]], sorted(AICBM_PREBRAKE_FEELS))
        self.assertEqual([o["value"] for o in by_key[AICBM_OFFSET_MODE_PARAM]["options"]], [0, 1])
        for k in AICBM_OFFSET_ROAD_PARAMS:
            self.assertEqual((by_key[k]["min"], by_key[k]["max"]), (AUTOSPEED_OFFSET_MIN, AUTOSPEED_OFFSET_MAX))
        self.assertIn('{"AicbmAutospeedOffsetMode", {PERSISTENT | BACKUP, INT, "0"}}', hdr)
        # For someone who only turns A-ICBM on: nothing goes over the limit or relies on the driving model unless asked
        for k in (AICBM_OFFSET_PARAM, *AICBM_OFFSET_ROAD_PARAMS):
            self.assertIn(f'{{"{k}", {{PERSISTENT | BACKUP, INT, "0"}}}}', hdr)
        for k in ("AicbmAutospeed", "AicbmAutospeedModel"):
            self.assertIn(f'{{"{k}", {{PERSISTENT | BACKUP, BOOL, "0"}}}}', hdr)
        self.assertEqual([o["value"] for o in by_key[AICBM_CURVE_FEEL_PARAM]["options"]], list(AICBM_CURVE_AMOUNTS))
        self.assertIn(f'{{"{AICBM_CURVE_FEEL_PARAM}", {{PERSISTENT | BACKUP, INT, "0"}}}}', hdr)  # A little

    def test_audit_hardening_bad_values_failed_reads_cancel_pending_and_debug_floor(self) -> None:
        # Empty/corrupt BOOL files never fail-open into True (especially AicbmAutospeed mid-drive)
        self._put("AicbmAutospeed", "")
        self._put("AicbmDynamicGap", "false")
        self._put("AicbmEnabled", "0")
        cfg = DaemonConfig(enable_autospeed=False, enable_mtsc=False, enable_dynamic_gap=False, enable_lead_prebrake=True)
        ps = AicbmParamsSync(cfg, self.params, initial_debug=True)
        self._put("AicbmDebug", "0")  # CLI --debug remains a floor even if AicbmDebug="0" on disk
        ps.load_initial()
        self.assertFalse(cfg.enable_autospeed)
        self.assertFalse(cfg.enable_dynamic_gap)
        self.assertFalse(ps.enabled)
        self.assertTrue(ps.debug)

        tp = SendingScheduler(cfg)
        gc = SendingGapController(cfg)
        rc = Runtime(cfg, tp, gc, params_sync=ps)

        # A failed read while AicbmEnabled=0 preserves disabled state (does NOT fail open)
        with mock.patch.object(ps, "params") as broken:
            broken.get.side_effect = RuntimeError("unreadable")
            rc.poll(make_snap(now=2.5, v_mph=0.0, cluster_mph=0, cruise_enabled=False))
        self.assertFalse(ps.enabled)
        self.assertGreater(ps.errors, 0)

        # Re-enable cleanly with real b"1" while cruise off
        self._put("AicbmEnabled", "1")
        rc.poll(make_snap(now=4.0, v_mph=0.0, cluster_mph=0, cruise_enabled=False))
        self.assertTrue(ps.enabled)

        # Corrupt AicbmAutospeed written mid-drive does NOT enable autospeed
        self._put("AicbmAutospeed", "corrupt")
        rc.poll(make_snap(now=5.5, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertFalse(cfg.enable_autospeed)

        # Switched off again before it could apply: stays off at the next stop
        self._put("AicbmDynamicGap", "1")
        rc.poll(make_snap(now=7.0, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertFalse(cfg.enable_dynamic_gap)
        self.assertIn("dynamicGap", ps.pending_features)
        self._put("AicbmDynamicGap", "0")
        rc.poll(make_snap(now=8.0, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertEqual(ps.pending_features, {})
        rc.poll(make_snap(now=9.0, v_mph=0.0, cluster_mph=65, cruise_enabled=True, standstill=True))
        self.assertFalse(cfg.enable_dynamic_gap)

        # Live AicbmGapProfile change resets _presses_in_transition so it won't trip 30 s cooldown
        gc._presses_in_transition = 4
        gc._active_target_bar = 2
        self._put("AicbmGapProfile", "2")
        rc.poll(make_snap(now=10.5, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertEqual(cfg.gap_band_bars, (2, 3, 4))
        self.assertEqual(gc._presses_in_transition, 0)
        self.assertIsNone(gc._active_target_bar)

        # Mid-slowdown feature OFF via sunnylink latches saved speed to landing speed (no surge)
        tp.v_cruise_saved_mph = 70
        tp.hold_target_mph = 58
        tp.hold_source = "leadPrebrake"
        self._put("AicbmLeadPrebrake", "0")
        rc.poll(make_snap(now=12.0, v_mph=58, cluster_mph=58, cruise_enabled=True))
        self.assertFalse(cfg.enable_lead_prebrake)
        self.assertEqual(tp.v_cruise_saved_mph, 58)
        self.assertEqual(tp.saved_src, "feature_off")

    def test_presets_boot_live_poll_and_tuning_precedence(self) -> None:
        self._put("AicbmGapProfile", "2")      # Relaxed (2/3/4)
        self._put("AicbmPrebrakeFeel", "2")    # Early (26/34 s)
        self._put("AicbmCurveFeel", "0")       # A little
        cfg = DaemonConfig(enable_dynamic_gap=True, enable_lead_prebrake=True, enable_antisurge=True)
        ps = AicbmParamsSync(cfg, self.params)
        applied = ps.load_initial()
        self.assertEqual(cfg.gap_band_bars, (2, 3, 4))
        self.assertEqual(cfg.lead_prebrake_max_ttc_s, 26.0)
        self.assertEqual(cfg.recovery_hold_lead_ttc_s, 34.0)
        self.assertEqual(cfg.lead_prebrake_comfort_decel, 0.80)
        self.assertEqual(cfg.curve_amount, CURVE_A_LITTLE)
        self.assertIn("gapProfile=2(2/3/4)", applied)
        self.assertIn("prebrakeFeel=2", applied)
        self.assertIn("curveFeel=0", applied)

        # Explicit tuning JSON overrides a preset field while leaving other preset fields intact
        self.tuning_path.write_text(json.dumps({"gap_band_bars": [1, 3, 3]}), encoding="utf-8")
        load_aicbm_tuning(cfg, str(self.tuning_path))
        self.assertEqual(cfg.gap_band_bars, (1, 3, 3))
        self.assertEqual(cfg.lead_prebrake_max_ttc_s, 26.0)

        # Live sunnylink preset changes update cfg safely; invalid index is ignored
        tp = SendingScheduler(cfg)
        gc = SendingGapController(cfg)
        rc = Runtime(cfg, tp, gc, params_sync=ps)
        self._put("AicbmGapProfile", "1")      # Balanced (1/2/3)
        self._put("AicbmPrebrakeFeel", "0")    # Gentle (18/26 s)
        self._put("AicbmCurveFeel", "2")       # A lot
        evs = rc.poll(make_snap(now=1.0, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertEqual(cfg.gap_band_bars, (1, 2, 3))
        self.assertEqual(cfg.lead_prebrake_max_ttc_s, 18.0)
        self.assertEqual(cfg.recovery_hold_lead_ttc_s, 26.0)
        self.assertEqual(cfg.curve_amount, CURVE_A_LOT)
        self.assertTrue(any(e.get("event") == "aicbm_params" for e in evs))

        self._put("AicbmGapProfile", "99")
        self._put("AicbmCurveFeel", "9")
        rc.poll(make_snap(now=3.0, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertEqual(cfg.gap_band_bars, (1, 2, 3))  # unchanged on invalid index
        self.assertEqual(cfg.curve_amount, CURVE_A_LOT)  # unchanged on invalid index

    def _gap_rig(self) -> tuple:
        cfg = DaemonConfig(enable_dynamic_gap=True)
        ps = AicbmParamsSync(cfg, self.params)
        applied = ps.load_initial()
        gc = SendingGapController(cfg)
        rc = Runtime(cfg, SendingScheduler(cfg), gap_ctrl=gc,
                              params_sync=ps)
        return cfg, applied, gc, rc

    def test_gap_settings_default_to_todays_behavior(self) -> None:
        cfg, _, _, _ = self._gap_rig()
        self.assertEqual((cfg.gap_band_bars, cfg.gap_rain_extra_bars), ((1, 2, 2), 1))

    def test_custom_gap_profile_and_rain_gap_load_at_boot(self) -> None:
        for key, val in (("AicbmGapProfile", "3"), ("AicbmGapCity", "2"), ("AicbmGapSuburban", "4"),
                         ("AicbmGapHighway", "1"), ("AicbmGapRain", "3")):
            self._put(key, val)
        cfg, applied, _, _ = self._gap_rig()
        self.assertEqual(cfg.gap_band_bars, (2, 4, 1))
        self.assertEqual(cfg.gap_rain_extra_bars, 3)
        self.assertIn("gapProfile=3(2/4/1)", applied)
        self.assertIn("gapRain=+3", applied)

    def test_custom_gap_missing_or_bad_values_fall_back_per_band(self) -> None:
        self._put("AicbmGapProfile", "3")
        self._put("AicbmGapCity", "9")
        self._put("AicbmGapHighway", "4")  # suburban missing
        cfg, _, _, _ = self._gap_rig()
        self.assertEqual(cfg.gap_band_bars, (1, 2, 4))

    def test_custom_gap_live_edits_apply_only_in_custom(self) -> None:
        cfg, _, gc, rc = self._gap_rig()
        now = 1.0

        def poll() -> list:
            nonlocal now
            now += 1.5
            return rc.poll(make_snap(now=now, v_mph=65, cluster_mph=65, cruise_enabled=True))

        self._put("AicbmGapHighway", "4")
        self.assertEqual(poll(), [])
        self.assertEqual(cfg.gap_band_bars, (1, 2, 2))  # still on Close
        self._put("AicbmGapProfile", "3")
        poll()
        self.assertEqual(cfg.gap_band_bars, (1, 2, 4))
        gc._presses_in_transition, gc._active_target_bar = 4, 4
        self._put("AicbmGapHighway", "3")
        poll()
        self.assertEqual(cfg.gap_band_bars, (1, 2, 3))
        self.assertEqual((gc._presses_in_transition, gc._active_target_bar), (0, None))
        self._put("AicbmGapProfile", "0")
        poll()
        self.assertEqual(cfg.gap_band_bars, (1, 2, 2))

    def test_rain_gap_live_edit_and_invalid_value(self) -> None:
        cfg, _, gc, rc = self._gap_rig()
        gc._presses_in_transition, gc._active_target_bar = 4, 3
        self._put("AicbmGapRain", "0")
        rc.poll(make_snap(now=2.0, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertEqual(cfg.gap_rain_extra_bars, 0)
        self.assertEqual((gc._presses_in_transition, gc._active_target_bar), (0, None))
        # out of range: what was running stays; not a number: the default from params_keys.h
        for i, (bad, want) in enumerate((("4", 0), ("-1", 0), ("", 1), ("0", 0), ("x", 1))):
            self._put("AicbmGapRain", bad)
            rc.poll(make_snap(now=4.0 + 2.0 * i, v_mph=65, cluster_mph=65, cruise_enabled=True))
            self.assertEqual(cfg.gap_rain_extra_bars, want)

    def test_unrelated_poll_keeps_a_tuning_file_gap_override(self) -> None:
        cfg, _, _, rc = self._gap_rig()
        cfg.gap_band_bars = (1, 3, 3)  # as load_aicbm_tuning applies it after boot
        self._put("AicbmGapRain", "2")
        rc.poll(make_snap(now=2.0, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertEqual(cfg.gap_band_bars, (1, 3, 3))

    def test_run_daemon_loads_params_and_tuning_and_enables_dynamic_gap_live(self) -> None:
        self._put("AicbmEnabled", "1")
        self._put("AicbmAutospeed", "1")
        self._put("AicbmAutospeedOffset", "11")
        self._put("AicbmDynamicGap", "0")
        self.tuning_path.write_text(json.dumps({"floor_mph": 18}), encoding="utf-8")

        subscribed: list[str] = []
        curve = SimpleNamespace(enabled=False, active=False, vTarget=255.0)
        data = {
            "carState": SimpleNamespace(cruiseState=SimpleNamespace(speedCluster=0.0, enabled=False), aEgo=0.0),
            "carControl": SimpleNamespace(),
            "longitudinalPlanSP": SimpleNamespace(smartCruiseControl=SimpleNamespace(map=curve, vision=curve)),
            "radarState": SimpleNamespace(leadOne=SimpleNamespace(present=False)),
            "can": [],
            "modelV2": SimpleNamespace(velocity=SimpleNamespace(t=[], x=[]), action=SimpleNamespace(desiredAcceleration=0.0)),
        }

        class FakeSubMaster:
            def __init__(self, services: list[str]) -> None:
                subscribed.extend(services)
                self.updated = dict.fromkeys(services, False)
                self.valid = dict.fromkeys(services, True)

            def update(self, _timeout: int) -> None:
                pass

            def __getitem__(self, svc: str):
                return data[svc]

        master_fd, slave_fd = pty.openpty()
        try:
            with redirect_stdout(io.StringIO()), fake_cereal(FakeSubMaster), watch_loop() as loop:
                args = build_arg_parser().parse_args([
                    "--port", os.ttyname(slave_fd), "--dry-run", "--no-dashcam-lock", "--seconds", "0.35",
                    "--no-dynamic-gap",
                    "--tuning-file", str(self.tuning_path),
                ])
                self.assertFalse(run_daemon(args, params=self.params))
            self.assertIn("can", subscribed)
            cfg = loop[-1][0].cfg
            self.assertTrue(cfg.enable_autospeed)
            self.assertFalse(cfg.enable_dynamic_gap)
            self.assertEqual((cfg.autospeed_limit_offset_mph, cfg.floor_mph), (11, 18))
            self.assertEqual(loop[-1][0].quiet_reason, None)
        finally:
            os.close(master_fd)
            os.close(slave_fd)

    def test_opt_in_default_disabled_when_aicbm_enabled_absent(self) -> None:
        # 1. Off without AicbmEnabled
        cfg = DaemonConfig()
        ps = AicbmParamsSync(cfg, self.params)
        applied = ps.load_initial()
        self.assertFalse(ps.enabled)
        self.assertIn("enabled=False", applied)
        tp = SendingScheduler(cfg)
        rc = Runtime(cfg, tp, params_sync=ps)
        self.assertIsNotNone(rc.quiet_reason)
        cmd = rc.step(make_snap(now=1.0, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertEqual(cmd.reason, "aicbm_disabled")

        # 2. Deleting AicbmEnabled while running quiets immediately (missing -> False)
        self._put("AicbmEnabled", "1")
        rc.poll(make_snap(now=2.5, v_mph=0.0, cluster_mph=0, cruise_enabled=False))
        self.assertTrue(ps.enabled)
        (self.params_dir / "AicbmEnabled").unlink()
        rc.poll(make_snap(now=4.0, v_mph=65, cluster_mph=65, cruise_enabled=True))
        self.assertFalse(ps.enabled)


class TestAvailability(unittest.TestCase):
    """A-ICBM runs where BP 8 keeps stock ICBM off (TRON), and never lets stock ICBM press there."""

    CP = SimpleNamespace(brand="ford", openpilotLongitudinalControl=False)

    @staticmethod
    def _params(**on: bool) -> SimpleNamespace:
        return SimpleNamespace(get_bool=lambda k: on.get(k, False), get=lambda k, return_default=False: int(on.get(k, return_default)))

    def test_enabled_only_with_the_switch_on_a_stock_acc_ford(self) -> None:
        for brand, has_long, on, want in (("ford", False, True, True), ("ford", False, False, False),
                                          ("ford", True, True, False), ("honda", False, True, False)):
            with self.subTest(brand=brand, has_long=has_long, on=on):
                self.assertEqual(availability.aicbm_enabled(SimpleNamespace(brand=brand), has_long, self._params(AicbmEnabled=on)), want)
        self.assertFalse(availability.aicbm_enabled(None, False, self._params(AicbmEnabled=True)))

    def test_tron_panda_transport_follows_the_setting_and_stock_icbm_stays_blocked(self) -> None:
        from bluepilot.aicbm import panda_bridge as pb
        tron = SimpleNamespace(intelligentCruiseButtonManagementAvailable=False)
        for chosen, software in (({"AicbmTransport": True}, True), ({"AicbmTransport": False}, False), ({}, True)):
            with self.subTest(chosen=chosen):
                b = pb.AicbmPandaBridge.from_car(self.CP, tron, self._params(
                    AicbmEnabled=True, IntelligentCruiseButtonManagement=True, **chosen))
                self.assertTrue(b.aicbm_active)
                self.assertEqual(b.panda_tx_active, software)
                # Stock ICBM never presses there
                self.assertEqual(b.filter_stock_icbm(FakeCarControlSP("increase")).intelligentCruiseButtonManagement.sendButton, "none")

    def test_stock_icbm_follows_its_own_switch_with_aicbm_off(self) -> None:
        from bluepilot.aicbm import panda_bridge as pb
        car_sp = SimpleNamespace(intelligentCruiseButtonManagementAvailable=True)
        for icbm, want in ((True, "increase"), (False, "none")):
            b = pb.AicbmPandaBridge.from_car(self.CP, car_sp, self._params(IntelligentCruiseButtonManagement=icbm))
            self.assertEqual(b.filter_stock_icbm(FakeCarControlSP("increase")).intelligentCruiseButtonManagement.sendButton, want)

    def test_aicbm_turns_stock_icbm_off(self) -> None:
        for brand, aicbm, icbm, icbm_after in (("ford", True, True, False), ("ford", False, True, True),
                                               ("ford", True, False, False), ("honda", True, True, True)):
            with self.subTest(brand=brand, aicbm=aicbm, icbm=icbm):
                on = {"AicbmEnabled": aicbm, availability.ICBM_PARAM: icbm}
                params = self._live_params(on)
                self.assertEqual(availability.settle_aicbm(SimpleNamespace(brand=brand), False, params), brand == "ford" and aicbm)
                self.assertEqual(on.get(availability.ICBM_PARAM, False), icbm_after)

    @staticmethod
    def _live_params(on: dict[str, bool]) -> SimpleNamespace:
        return SimpleNamespace(get_bool=lambda k: on.get(k, False), remove=lambda k: on.pop(k, None),
                               put_bool=lambda k, v, block=False: on.__setitem__(k, v))

    def test_switching_it_on_switches_on_vision_once(self) -> None:
        on: dict[str, bool] = {}
        params = self._live_params(on)

        def vision(**change: bool) -> bool:
            on.update(change)
            for _ in range(3):  # the UI looks again and again
                availability.settle_aicbm(self.CP, False, params)
            return on.get(availability.VISION_PARAM, False)

        self.assertFalse(vision())
        self.assertTrue(vision(AicbmEnabled=True))
        self.assertFalse(vision(SmartCruiseControlVision=False))  # the driver's choice stands
        self.assertFalse(vision(AicbmEnabled=False))
        self.assertTrue(vision(AicbmEnabled=True))  # switched on again
        self.assertTrue(vision(AicbmEnabled=False))  # not switched off with it

    def test_vision_is_left_alone_on_other_cars(self) -> None:
        for brand, has_long in (("honda", False), ("ford", True)):
            on = {"AicbmEnabled": True}
            self.assertFalse(availability.settle_aicbm(SimpleNamespace(brand=brand), has_long, self._live_params(on)))
            self.assertEqual(on, {"AicbmEnabled": True})

    def test_manager_runs_it_only_with_the_car_on(self) -> None:
        other = SimpleNamespace(brand="honda", openpilotLongitudinalControl=False)
        op_long = SimpleNamespace(brand="ford", openpilotLongitudinalControl=True)
        for started, on, cp, want in ((True, True, self.CP, True), (True, False, self.CP, False), (False, True, self.CP, False),
                                      (True, True, other, False), (True, True, op_long, False)):
            with self.subTest(started=started, on=on, cp=cp):
                self.assertEqual(availability.should_run(started, self._params(AicbmEnabled=on), cp), want)


if __name__ == "__main__":
    unittest.main()
