"""Presses through the panda and card.py."""
from __future__ import annotations

import io
import json
import pathlib
import tempfile
import time
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from typing import Any
from unittest import mock
from bluepilot.aicbm import aicbm_daemon as d
from bluepilot.aicbm.aicbm_daemon import build_arg_parser, resolve_transport, run_daemon
from bluepilot.aicbm.buttons import ADDR_083
from bluepilot.aicbm.config import DaemonConfig
from bluepilot.aicbm.links import AdapterUnavailableError, PandaFordLink, build_083_tx_payload
from bluepilot.aicbm.runtime import AicbmParamsSync, Runtime, read_transport_param
from bluepilot.aicbm.tests.helpers import (
    FakeCarControlSP,
    REPO_ROOT,
    SendingScheduler,
    fake_cereal,
    make_params,
    make_snap,
    watch_loop,
)


class TestPandaFordTransport(unittest.TestCase):
    """Zero-hardware-mod Ford panda button transport: PandaFordLink + AicbmPandaBridge safety & loop."""

    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.root = pathlib.Path(self.tmp.name)
        self.tx_path = self.root / "aicbm_panda_tx.json"

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_bridge_ineligible_or_disabled_is_inert_and_suppresses_stock_icbm_when_active(self) -> None:
        from bluepilot.aicbm import panda_bridge as pb

        class FakeParams:
            def __init__(self, vals: dict[str, Any]) -> None:
                self.vals = vals

            def get_bool(self, k: str) -> bool:
                return bool(self.vals.get(k, False))

            def get(self, k: str) -> Any:
                return self.vals.get(k)

        # Non-Ford / ineligible never activates even if params are true
        pressing = FakeCarControlSP("decrease")
        b_non_ford = pb.AicbmPandaBridge(path=str(self.tx_path), ford_stock_icbm_eligible=False)
        b_non_ford.update_params(FakeParams({"AicbmEnabled": True, "AicbmTransport": b"1", "ShowAdvancedControls": True}))
        self.assertFalse(b_non_ford.aicbm_active)
        self.assertFalse(b_non_ford.panda_tx_active)
        self.assertIs(b_non_ford.filter_stock_icbm(pressing), pressing)

        # Eligible Ford with A-ICBM off: stock ICBM's presses pass untouched
        b = pb.AicbmPandaBridge(path=str(self.tx_path), ford_stock_icbm_eligible=True)
        b.update_params(FakeParams({"AicbmEnabled": False}))
        self.assertFalse(b.aicbm_active)
        self.assertIs(b.filter_stock_icbm(pressing), pressing)

        # A-ICBM on, USB CAN: stock ICBM blocked, panda TX off
        b.update_params(FakeParams({"AicbmEnabled": True, "AicbmTransport": b"0"}))
        self.assertTrue(b.aicbm_active)
        self.assertFalse(b.panda_tx_active)
        self.assertEqual(b.filter_stock_icbm(pressing).intelligentCruiseButtonManagement.sendButton, "none")
        self.assertEqual(pressing.intelligentCruiseButtonManagement.sendButton, "decrease")  # the message is not edited

        # AicbmTransport=1 (Software Panda) stays locked out unless ShowAdvancedControls=True
        for advanced in (False, True):
            b.update_params(FakeParams({"AicbmEnabled": True, "AicbmTransport": b"1", "ShowAdvancedControls": advanced}))
            self.assertEqual(b.panda_tx_active, advanced)

        # Turning off panda_tx_active clears any pending dual_hold second pulse
        b._second_pulse = (51.0, 51.1, "res", bytes(8), (0, 2))
        b.update_params(FakeParams({"AicbmEnabled": True, "AicbmTransport": b"1", "ShowAdvancedControls": False}))
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=51.05), [])
        self.assertIsNone(b._second_pulse)

    def test_stock_icbm_cannot_take_over_during_a_drive_with_aicbm(self) -> None:
        from bluepilot.aicbm import panda_bridge as pb

        def params(**on: Any) -> SimpleNamespace:
            return SimpleNamespace(get_bool=lambda k: bool(on.get(k)), get=lambda k: b"1" if on.get(k) else b"0")

        b = pb.AicbmPandaBridge(path=str(self.tx_path), ford_stock_icbm_eligible=True)
        # Both on at once, which the settings and car start prevent. No daemon is running: A-ICBM crashed, or no adapter.
        # Then every settings change that could hand over, down to A-ICBM switched off while driving.
        for aicbm, transport, advanced in ((1, 1, 0), (1, 1, 1), (1, 1, 0), (1, 0, 0), (0, 0, 0)):
            with self.subTest(aicbm=aicbm, transport=transport, advanced=advanced):
                b.update_params(params(AicbmEnabled=aicbm, AicbmTransport=transport, ShowAdvancedControls=advanced,
                                       IntelligentCruiseButtonManagement=1))
                self.assertEqual(b.filter_stock_icbm(FakeCarControlSP("increase")).intelligentCruiseButtonManagement.sendButton, "none")

    def test_bridge_validates_ttl_seq_bits_controls_allowed_collision_and_dual_hold(self) -> None:
        from bluepilot.aicbm import panda_bridge as pb

        b = pb.AicbmPandaBridge(path=str(self.tx_path), ford_stock_icbm_eligible=True)
        b.panda_tx_active = True
        b.aicbm_active = True
        idle = bytes.fromhex("00e0000002980000")

        # 1. Valid set_dec emits on bus 0 & 2 when controls_allowed=True & cruise_engaged=True, once per seq
        p_dec = build_083_tx_payload(idle, "set_dec")
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 1, "set_dec", p_dec, now_mono=100.0))
        sends = b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=100.01)
        self.assertEqual([(m.address, m.src, m.dat) for m in sends], [(0x083, 0, p_dec), (0x083, 2, p_dec)])
        # Same seq is never replayed
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=100.02), [])

        # 2. Expired or absurdly-future TTL rejected
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 2, "set_dec", p_dec, now_mono=100.0))
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=100.50), [])
        self.tx_path.write_text(json.dumps({
            "seq": 3, "mono_exp": 999.0, "button": "set_dec", "payload_hex": p_dec.hex(), "buses": [0, 2],
        }), encoding="utf-8")
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=101.0), [])

        # 3. Forbidden cancel bit AND mixed multi-button payloads (gap_toggle + set_inc) rejected by strict whitelist
        bad_payload = bytearray(p_dec)
        bad_payload[1] |= 0x01  # cancel bit
        self.tx_path.write_text(json.dumps({
            "seq": 4, "mono_exp": 102.05, "button": "set_dec", "payload_hex": bytes(bad_payload).hex(), "buses": [0, 2],
        }), encoding="utf-8")
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=102.0), [])
        mixed_payload = bytearray(build_083_tx_payload(idle, "gap_toggle"))
        mixed_payload[3] |= 0x08  # sneaky set_inc bit inside gap_toggle request
        self.tx_path.write_text(json.dumps({
            "seq": 5, "mono_exp": 102.55, "button": "gap_toggle", "payload_hex": bytes(mixed_payload).hex(), "buses": [0, 2],
        }), encoding="utf-8")
        self.assertEqual(b.extend_can_sends([], controls_allowed=False, cruise_engaged=True, now_mono=102.50), [])

        # 4. controls_allowed=False OR cruise_engaged=False blocks Set+/Set-/Res+, while gap_toggle uses cruise_engaged
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 6, "set_inc", build_083_tx_payload(idle, "set_inc"), now_mono=103.0))
        self.assertEqual(b.extend_can_sends([], controls_allowed=False, cruise_engaged=True, now_mono=103.01), [])
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 7, "set_inc", build_083_tx_payload(idle, "set_inc"), now_mono=103.5))
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=False, now_mono=103.51), [])
        p_gap = build_083_tx_payload(idle, "gap_toggle")
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 8, "gap_toggle", p_gap, now_mono=104.0))
        sends_gap = b.extend_can_sends([], controls_allowed=False, cruise_engaged=True, now_mono=104.01)
        self.assertEqual(len(sends_gap), 2)

        # 5. Yields when CarController already emitted 0x083 (both CanData and plain 3-tuple)
        existing = [pb.CanData(0x083, idle, 0)]
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 9, "set_dec", p_dec, now_mono=105.0))
        out = b.extend_can_sends(list(existing), controls_allowed=True, cruise_engaged=True, now_mono=105.01)
        self.assertEqual(out, existing)
        existing_tuple: list[Any] = [(0x083, idle, 0)]
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 10, "set_dec", p_dec, now_mono=105.2))
        self.assertEqual(b.extend_can_sends(list(existing_tuple), controls_allowed=True, cruise_engaged=True, now_mono=105.21), existing_tuple)

        # 6. dual_hold emits initial frame + second pulse 50 ms later within TTL, and aborts on driver intervention or file clear
        p_res = build_083_tx_payload(idle, "res")
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 11, "res", p_res, now_mono=106.0, dual_hold=True))
        s1 = b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=106.01)
        self.assertEqual(len(s1), 2)
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=106.03), [])
        s2 = b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=106.07)
        self.assertEqual(len(s2), 2)
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=106.10), [])

        # Driver intervention clears scheduled second pulse immediately
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 12, "res", p_res, now_mono=106.2, dual_hold=True))
        self.assertEqual(len(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=106.21)), 2)
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=106.23, driver_intervened=True), [])
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=106.27), [])
        b._driver_yield_until = -1e9

        # Removing the TX file also aborts a scheduled second pulse
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 13, "res", p_res, now_mono=106.4, dual_hold=True))
        self.assertEqual(len(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=106.41)), 2)
        pb.clear_panda_tx_request(str(self.tx_path))
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=106.47), [])

        # 7. Daemon restart bumps session so seq=1 is accepted immediately; older session is rejected
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 1, "set_dec", p_dec, now_mono=107.0, session=2000))
        self.assertEqual(len(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=107.01)), 2)
        self.assertTrue(pb.write_panda_tx_request(str(self.tx_path), 99, "set_dec", p_dec, now_mono=107.5, session=1000))
        self.assertEqual(b.extend_can_sends([], controls_allowed=True, cruise_engaged=True, now_mono=107.51), [])

    def test_driver_input_cancels_a_pending_press_and_holds_off_new_ones(self) -> None:
        from bluepilot.aicbm import panda_bridge as pb

        b = pb.AicbmPandaBridge(path=str(self.tx_path), ford_stock_icbm_eligible=True)
        b.panda_tx_active = True
        idle = bytes.fromhex("00e0000002980000")
        for i, button in enumerate(("set_dec", "set_inc", "res", "gap_toggle")):
            with self.subTest(button=button):
                t0 = 100.0 + 10 * i
                payload = build_083_tx_payload(idle, button)
                write = lambda seq, t: pb.write_panda_tx_request(str(self.tx_path), seq, button, payload, t, dual_hold=True)  # noqa: B023, E731
                tick = lambda t, driver=False: b.extend_can_sends([], True, True, t, driver_intervened=driver)  # noqa: E731
                self.assertTrue(write(10 * i + 1, t0))
                # buttonEvents shows the press for one 10 ms frame only; the driver may still be holding the button
                self.assertEqual(tick(t0 + 0.01, driver=True), [])
                sent = [t for k in range(2, 195) if tick(t := t0 + k * 0.01)]
                self.assertEqual(sent, [])
                # a request the daemon wrote before it saw the driver is held off as well
                self.assertTrue(write(10 * i + 2, t0 + 1.0))
                self.assertEqual(tick(t0 + 1.01), [])
                # and A-ICBM is back after the hold-off
                self.assertTrue(write(10 * i + 3, t0 + 2.1))
                self.assertEqual(len(tick(t0 + 2.11)), 2)

    def test_daemon_withdraws_its_request_when_it_sees_the_driver(self) -> None:
        link = PandaFordLink(tx_path=str(self.tx_path), dry_run=False)
        idle = bytes.fromhex("00e0000002980000")
        link.ingest_083_frame(idle, 10.0)
        self.assertTrue(link.send_button("set_dec", 10.1)[0])
        self.assertTrue(self.tx_path.exists())
        self.assertEqual(link.ingest_083_frame(build_083_tx_payload(idle, "set_inc"), 10.12), ["set_inc"])
        self.assertFalse(self.tx_path.exists())

    def test_panda_ford_link_and_run_daemon_panda_mode_end_to_end(self) -> None:
        # Transport resolution & ShowAdvancedControls gate: default/unset -> slcan (Hardware), 1 -> panda ONLY with ShowAdvancedControls=1
        params, pdir = make_params(self.root / "p")
        parse = build_arg_parser().parse_args
        with mock.patch.object(d, "find_acm_ports", return_value=[]):
            # Unset AicbmTransport defaults to Hardware (USB CAN) -> never silently falls back to untested panda
            for args, p in ((parse([]), params), (parse(["--no-params"]), None)):
                with self.assertRaises(AdapterUnavailableError):
                    resolve_transport(args, p)
            # AicbmTransport=1 without ShowAdvancedControls stays locked to Hardware (USB CAN)
            (pdir / "AicbmTransport").write_text("1", encoding="utf-8")
            self.assertEqual(read_transport_param(params), "slcan")
            # Enabling ShowAdvancedControls=1 unlocks Software (Panda)
            (pdir / "ShowAdvancedControls").write_text("1", encoding="utf-8")
            self.assertEqual(resolve_transport(parse([]), params), ("panda", None))
        with mock.patch.object(d, "find_acm_ports", return_value=["/dev/ttyACM0"]):
            # With AicbmTransport=1 + ShowAdvancedControls=1, forces panda even if ACM is attached
            self.assertEqual(resolve_transport(parse([]), params), ("panda", None))
            (pdir / "AicbmTransport").write_text("0", encoding="utf-8")  # Hardware (USB CAN)
            self.assertEqual(resolve_transport(parse([]), params), ("slcan", "/dev/ttyACM0"))
            self.assertEqual(resolve_transport(parse(["--transport", "panda"]), params), ("panda", None))

        # Changing AicbmTransport (or disabling ShowAdvancedControls while in panda mode) defers restart while driving,
        # then triggers once cruise turns off
        (pdir / "AicbmTransport").write_text("1", encoding="utf-8")
        cfg_tr = DaemonConfig()
        ps_tr = AicbmParamsSync(cfg_tr, params)
        ps_tr.load_initial()
        rc_tr = Runtime(cfg_tr, SendingScheduler(cfg_tr), params_sync=ps_tr)
        (pdir / "ShowAdvancedControls").write_text("0", encoding="utf-8")
        rc_tr.poll(make_snap(now=1.0, v_mph=65.0, cluster_mph=65, cruise_enabled=True))
        self.assertFalse(ps_tr.transport_restart_requested)
        rc_tr.poll(make_snap(now=2.5, v_mph=0.0, cluster_mph=0, cruise_enabled=False))
        self.assertTrue(ps_tr.transport_restart_requested)

        # PandaFordLink ingests bus-0 RX 0x083 (wiper + idle + physical abort) and sends live TX file
        link = PandaFordLink(tx_path=str(self.tx_path), dry_run=False)
        link.open()
        self.assertFalse(link.send_button("set_dec", now=10.0)[0])  # stale/missing 0x083
        idle_rain = bytes([0x04, 0xE0, 0x00, 0x00, 0x02, 0x98, 0x00, 0x00])
        self.assertEqual(link.ingest_083_frame(idle_rain, now=10.0), [])
        self.assertEqual(link.last_wiper_stat, 4)
        phys_set_plus = build_083_tx_payload(idle_rain, "set_inc")
        self.assertEqual(link.ingest_083_frame(phys_set_plus, now=10.1), ["set_inc"])
        self.assertEqual(link.last_083, idle_rain)  # physical press never overwrites idle mirror
        ok, info, _ = link.send_button("set_dec", now=10.2)
        self.assertTrue(ok)
        self.assertIn("panda_tx:", info)
        req = json.loads(self.tx_path.read_text(encoding="utf-8"))
        self.assertEqual(req["button"], "set_dec")
        self.assertEqual(req["seq"], 1)
        link.close()
        self.assertFalse(self.tx_path.exists())

        # Real run_daemon() in --transport panda mode drains non-conflated can_sock (src=0 internal panda),
        # and ignores src=128 TX echo
        subscribed: list[str] = []
        raw_sub_calls: list[tuple[str, bool]] = []
        curve = SimpleNamespace(enabled=False, active=False, vTarget=255.0)
        can_batches = [
            SimpleNamespace(can=[
                SimpleNamespace(src=0, address=ADDR_083, dat=idle_rain),
                SimpleNamespace(src=128, address=ADDR_083, dat=phys_set_plus),  # TX echo must be ignored
            ]),
        ]
        data = {
            "carState": SimpleNamespace(cruiseState=SimpleNamespace(speedCluster=0.0, enabled=False), aEgo=0.0),
            "carControl": SimpleNamespace(),
            "longitudinalPlanSP": SimpleNamespace(smartCruiseControl=SimpleNamespace(map=curve, vision=curve)),
            "radarState": SimpleNamespace(leadOne=SimpleNamespace(present=False)),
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

        def fake_sub_sock(svc: str, conflate: bool = False):
            raw_sub_calls.append((svc, conflate))
            return "fake_can_sock"

        def fake_drain_sock(_sock: Any):
            return list(can_batches)

        with redirect_stdout(io.StringIO()), watch_loop() as loop, \
                fake_cereal(FakeSubMaster, sub_sock=fake_sub_sock, drain_sock=fake_drain_sock):
            args = build_arg_parser().parse_args([
                "--transport", "panda", "--dry-run", "--no-dashcam-lock", "--seconds", "0.25",
                "--no-params", "--tuning-file", "",
                "--panda-tx-path", str(self.tx_path),
            ])
            self.assertFalse(run_daemon(args))
        self.assertNotIn("can", subscribed)  # panda mode must NOT use conflated SubMaster("can")
        self.assertEqual(raw_sub_calls, [("can", False)])
        self.assertTrue(loop)
        self.assertTrue(all(not snap.physical_rx_buttons for _, snap in loop))  # src=128 echo ignored


class TestCardAicbmWiring(unittest.TestCase):
    """Verify openpilot/selfdrive/car/card.py A-ICBM hook invariants and real-struct execution."""

    def test_card_py_aicbm_hook_invariants(self) -> None:
        card_src = (REPO_ROOT / "openpilot" / "selfdrive" / "car" / "card.py").read_text(encoding="utf-8")
        # Never regress to nonexistent log.PandaState.SafetyModel (causes onroad AttributeError)
        self.assertNotIn("log.PandaState.SafetyModel", card_src)
        self.assertNotIn("SafetyModel", card_src.split("aicbm_bridge.add_presses")[1])  # the bridge decides which pandas count
        # Single-panda branch: no dead bus_offset plumbing
        self.assertNotIn("bus_offset", card_src)

    def test_card_controls_update_real_cereal_structs(self) -> None:
        try:
            from openpilot.cereal import custom, log
            from opendbc.car import structs
            from opendbc.car.structs import car
            from openpilot.selfdrive.car import card
            from bluepilot.aicbm import panda_bridge as pb
        except ImportError as exc:
            self.skipTest(f"openpilot cereal/opendbc not available on host: {exc}")

        with tempfile.TemporaryDirectory() as tmp:
            root = pathlib.Path(tmp)
            tx_path = root / "aicbm_panda_tx.json"

            class FakeParams:
                def __init__(self, vals: dict[str, Any]) -> None:
                    self.vals = vals

                def get_bool(self, k: str) -> bool:
                    return bool(self.vals.get(k, False))

                def get(self, k: str) -> Any:
                    return self.vals.get(k)

            class FakeCI:
                def __init__(self) -> None:
                    self.seen_send_buttons: list[Any] = []

                def apply(self, _cc: Any, cc_sp: Any, _now_nanos: int):
                    self.seen_send_buttons.append(cc_sp.intelligentCruiseButtonManagement.sendButton)
                    return structs.CarControl.Actuators(), []

            class FakeSM:
                def __init__(self, panda_states: list[Any]) -> None:
                    self.panda_states = panda_states

                def all_alive(self, _svcs: list[str]) -> bool:
                    return True

                def __getitem__(self, k: str) -> Any:
                    if k == "pandaStates":
                        return self.panda_states
                    raise KeyError(k)

            class FakePM:
                def __init__(self) -> None:
                    self.sent: list[tuple[str, bytes]] = []

                def send(self, svc: str, msg: bytes) -> None:
                    self.sent.append((svc, msg))

            def make_ps(model: Any, controls_allowed: bool) -> Any:
                m = log.PandaState.new_message()
                m.safetyModel = model
                m.controlsAllowed = controls_allowed
                return m.as_reader()

            def make_cc_sp(send_btn: str) -> Any:
                m = custom.CarControlSP.new_message()
                m.intelligentCruiseButtonManagement.sendButton = send_btn
                return m.as_reader()

            def make_car(panda_states: list[Any], bridge: Any) -> tuple[Any, FakeCI, FakePM]:
                c = object.__new__(card.Car)
                c.initialized_prev = True
                c.sm = FakeSM(panda_states)
                c.CI = FakeCI()
                c.pm = FakePM()
                c.aicbm_bridge = bridge
                c.last_actuators_output = structs.CarControl.Actuators()
                c.CC_prev = car.CarControl.new_message()
                return c, c.CI, c.pm

            def run_tick(c: Any, cc_enabled: bool, cruise_enabled: bool, brake: bool = False, send_btn: str = "increase") -> None:
                cs = structs.CarState()
                cs.canValid = True
                cs.cruiseState.enabled = cruise_enabled
                cs.brakePressed = brake
                cc = car.CarControl.new_message()
                cc.enabled = cc_enabled
                with mock.patch.object(card, "is_bluepilot", return_value=False):
                    c.controls_update(cs, cc.as_reader(), make_cc_sp(send_btn))

            idle = bytes.fromhex("00e0000002980000")
            p_dec = build_083_tx_payload(idle, "set_dec")

            # 1. A-ICBM off: controls_update succeeds and passes stock ICBM's press through
            b = pb.AicbmPandaBridge(path=str(tx_path), ford_stock_icbm_eligible=True)
            b.update_params(FakeParams({"AicbmEnabled": False}))
            c_hw, ci_hw, pm_hw = make_car([make_ps(structs.CarParams.SafetyModel.ford, True)], b)
            run_tick(c_hw, cc_enabled=True, cruise_enabled=True)
            self.assertEqual(str(ci_hw.seen_send_buttons[-1]), "increase")
            self.assertEqual(len(pm_hw.sent), 1)

            # 2. Software (Panda) mode + [ford(True), silent(False), noOutput(False)]:
            #    suppresses stock ICBM AND injects validated 0x083 frames on buses (0, 2) into sendcan!
            b.update_params(FakeParams({
                "AicbmEnabled": True,
                "AicbmTransport": b"1", "ShowAdvancedControls": True,
            }))
            self.assertTrue(b.panda_tx_active)
            c_sw, ci_sw, pm_sw = make_car([
                make_ps(structs.CarParams.SafetyModel.ford, True),
                make_ps(structs.CarParams.SafetyModel.silent, False),
                make_ps(structs.CarParams.SafetyModel.noOutput, False),
            ], b)
            self.assertTrue(pb.write_panda_tx_request(str(tx_path), 1, "set_dec", p_dec, now_mono=time.monotonic(), session=1))
            run_tick(c_sw, cc_enabled=True, cruise_enabled=True)
            self.assertEqual(str(ci_sw.seen_send_buttons[-1]), "none")
            with log.Event.from_bytes(pm_sw.sent[-1][1]) as evt:
                frames = [(m.address, m.src, bytes(m.dat)) for m in evt.sendcan]
            self.assertEqual(frames, [(0x083, 0, p_dec), (0x083, 2, p_dec)])

            # 3. ford controlsAllowed=False blocks set_dec (zero sendcan frames)
            c_blocked, _, pm_blocked = make_car([make_ps(structs.CarParams.SafetyModel.ford, False)], b)
            self.assertTrue(pb.write_panda_tx_request(str(tx_path), 2, "set_dec", p_dec, now_mono=time.monotonic(), session=1))
            run_tick(c_blocked, cc_enabled=True, cruise_enabled=True)
            with log.Event.from_bytes(pm_blocked.sent[-1][1]) as evt:
                self.assertEqual(list(evt.sendcan), [])

            # 4. Brake pressed (driver_intervened) blocks TX
            self.assertTrue(pb.write_panda_tx_request(str(tx_path), 3, "set_dec", p_dec, now_mono=time.monotonic(), session=1))
            run_tick(c_sw, cc_enabled=True, cruise_enabled=True, brake=True)
            run_tick(c_sw, cc_enabled=True, cruise_enabled=True)  # brake released again: still held off
            for _, msg in pm_sw.sent[-2:]:
                with log.Event.from_bytes(msg) as evt:
                    self.assertEqual(list(evt.sendcan), [])


if __name__ == "__main__":
    unittest.main()
