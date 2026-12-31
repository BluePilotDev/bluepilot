"""When A-ICBM must send nothing: openpilot not engaged, broken car data, a car it isn't for, or an adapter in use.

Each of these was possible on the USB CAN adapter, which has no panda between the daemon and the truck.
"""

from __future__ import annotations

import io
import os
import pathlib
import pty
import signal
import tempfile
import threading
import time
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from typing import Any
from unittest import mock

from opendbc.car.structs import car as structs_car

IDLE = bytes.fromhex("00e0000002980000")
LIVE = ("--live-tx", "--confirm-tx")


def curve_snap(now: float, **kw: Any) -> VehicleSnapshot:
    """45 mph with a map curve that asks for 35."""
    return make_snap(now=now, v_mph=45, cluster_mph=45, scc_map_enabled=True, scc_map_active=True,
                     scc_map_v_target_ms=35.0 * MPH_TO_MS, **kw)


def stopped_snap(now: float, **kw: Any) -> VehicleSnapshot:
    return make_snap(now=now, v_mph=0.0, cluster_mph=30, standstill=True, cruise_standstill=True, **kw)


def ticks(start: float, seconds: float, dt: float = 0.02) -> list[float]:
    return [round(start + i * dt, 3) for i in range(int(seconds / dt) + 1)]
from bluepilot.aicbm import aicbm_daemon as d, car_data, links, run_log, runtime
from bluepilot.aicbm.buttons import ADDR_083
from bluepilot.aicbm.car_data import (
    CerealFreshness,
    PreSendCarCheck,
    VehicleSnapshot,
    build_snapshot_from_cereal,
    op_engaged,
)
from bluepilot.aicbm.config import DaemonConfig, MPH_TO_MS
from bluepilot.aicbm.links import (
    AdapterUnavailableError,
    PandaFordLink,
    SlcanDisconnectedError,
    SlcanHs2Link,
    detect_physical_buttons,
    ensure_port_access,
    format_slcan_tx,
    parse_slcan_line,
)
from bluepilot.aicbm.run_log import AICBM_LOG_KEEP, RunLog
from bluepilot.aicbm.runtime import AicbmParamsSync, CarGate, Runtime
from bluepilot.aicbm.tests.helpers import SendingGapController, SendingScheduler, fake_cereal, make_params, make_snap


class TestOpenpilotNotEngaged(unittest.TestCase):
    def test_no_slowdown_or_resume_or_gap_press_while_only_the_trucks_cruise_is_on(self) -> None:
        cfg = DaemonConfig(enable_mtsc=True, enable_auto_resume=True, enable_dynamic_gap=True)
        for engaged in (True, False):
            with self.subTest(engaged=engaged):
                tr = SendingScheduler(cfg)
                curve = [tr.step(curve_snap(t, op_engaged=engaged)) for t in ticks(1.0, 3.0)]
                self.assertEqual(any(c.button for c in curve), engaged)
                tr = SendingScheduler(cfg)
                stop = [tr.step(stopped_snap(t, op_engaged=engaged, cc_resume=True, lead_status=True,
                                             lead_d_rel_m=5.0, lead_v_ms=2.0)) for t in ticks(1.0, 3.0)]
                self.assertEqual(any(c.button == "res" for c in stop), engaged)
                gc = SendingGapController(cfg)
                gap = [gc.step(make_snap(now=t, v_mph=25, cluster_mph=25, gap_bars=3, op_engaged=engaged))
                       for t in ticks(1.0, 1.0)]
                self.assertEqual(any(gap), engaged)

    def test_does_not_climb_back_to_the_old_speed_after_openpilot_drops_out_in_a_slowdown(self) -> None:
        tr = SendingScheduler(DaemonConfig(enable_mtsc=True, enable_saved_restore=True))
        tr.step(make_snap(now=1.0, v_mph=60, cluster_mph=60))
        self.assertEqual(tr.v_cruise_saved_mph, 60)
        for t in ticks(1.1, 1.0):  # slowed to 50, then openpilot drops out while cruise stays on
            self.assertIsNone(tr.step(make_snap(now=t, v_mph=50, cluster_mph=50, op_engaged=False)).button)
        for t in ticks(2.2, 20.0):
            cmd = tr.step(make_snap(now=t, v_mph=50, cluster_mph=50))
            self.assertIsNone(cmd.button)
        self.assertEqual(tr.v_cruise_saved_mph, 50)

    def test_a_brake_still_remembers_the_speed_when_openpilot_drops_out_with_it(self) -> None:
        tr = SendingScheduler(DaemonConfig(enable_mtsc=True, enable_saved_restore=True))
        tr.step(make_snap(now=1.0, v_mph=60, cluster_mph=60))
        tr.last_cluster_mph = 50
        tr.step(make_snap(now=1.1, v_mph=50, cluster_mph=50, op_engaged=False, brake_pressed=True))
        self.assertEqual(tr.memory.mph, 60)
        tr.step(make_snap(now=1.2, v_mph=48, cluster_mph=50, cruise_enabled=False, op_engaged=False, brake_pressed=True))
        # Resume: cruise comes on a moment before openpilot does
        tr.on_physical_rx(["res"], 5.0, False, 50)
        tr.step(make_snap(now=5.1, v_mph=48, cluster_mph=50, op_engaged=False))
        tr.step(make_snap(now=5.2, v_mph=48, cluster_mph=50))
        self.assertEqual(tr.v_cruise_saved_mph, 60)

    def test_cancel_request_counts_as_not_engaged(self) -> None:
        for enabled, cancel, want in ((True, False, True), (True, True, False), (False, True, False), (False, False, False)):
            cc = SimpleNamespace(enabled=enabled, cruiseControl=SimpleNamespace(cancel=cancel))
            self.assertEqual(op_engaged(cc), want)


class TestBrokenCarData(unittest.TestCase):
    def test_no_press_on_invalid_data_and_one_bad_message_keeps_the_saved_speed(self) -> None:
        tr = SendingScheduler(DaemonConfig(enable_mtsc=True))
        tr.step(make_snap(now=0.9, v_mph=45, cluster_mph=45))
        for t in ticks(1.0, 3.0):
            cmd = tr.step(curve_snap(t, car_data_valid=False))
            self.assertIsNone(cmd.button)
            self.assertEqual(cmd.reason, "car_data_invalid")
        self.assertEqual(tr.v_cruise_saved_mph, 45)
        self.assertTrue(any(tr.step(curve_snap(t)).button == "set_dec" for t in ticks(4.1, 1.0)))

    def test_no_gap_press_on_invalid_data(self) -> None:
        gc = SendingGapController(DaemonConfig(enable_dynamic_gap=True))
        self.assertFalse(any(gc.step(make_snap(now=t, v_mph=25, cluster_mph=25, gap_bars=3, car_data_valid=False))
                             for t in ticks(1.0, 1.0)))


class TestBadRadar(unittest.TestCase):
    """A car ahead that drops out of bad radar data must not look like an empty road."""

    def test_never_speeds_up_without_radar_but_still_slows_down(self) -> None:
        cfg = DaemonConfig(enable_mtsc=True, enable_lead_prebrake=True)
        for radar_ok in (True, False):
            tr = SendingScheduler(cfg)
            tr.step(make_snap(now=1.0, v_mph=65, cluster_mph=65))
            tr.last_cluster_mph = 45  # slowed to 45 behind a car, 65 saved; then no lead in the data
            up = [tr.step(make_snap(now=t, v_mph=45, cluster_mph=45, radar_ok=radar_ok)) for t in ticks(20.0, 4.0)]
            self.assertEqual(any(c.button == "set_inc" for c in up), radar_ok)
            tr = SendingScheduler(cfg)
            tr.step(make_snap(now=0.9, v_mph=45, cluster_mph=45))
            down = [tr.step(curve_snap(t, radar_ok=radar_ok)) for t in ticks(1.0, 2.0)]
            self.assertTrue(any(c.button == "set_dec" for c in down))

    def test_bad_radar_keeps_the_lead_but_is_not_good_enough_to_speed_up(self) -> None:
        curve = SimpleNamespace(enabled=False, active=False, vTarget=255.0, currentLateralAccel=0.0, state="disabled",
                                aTarget=0.0, maxPredictedLateralAccel=0.0)
        lp = SimpleNamespace(smartCruiseControl=SimpleNamespace(map=curve, vision=curve))
        rs = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=40.0, vLead=20.0))
        fr = CerealFreshness()
        for svc in ("carState", "carControl", "radarState"):
            fr.mark_updated(svc, 10.0)
        for valid, age, want in ((True, 0.1, True), (False, 0.1, False), (True, 0.4, False)):
            snap = build_snapshot_from_cereal(10.0 + age, car(), controls(), lp, rs, fr, 45, 2, False, 0, (),
                                                car_data_valid=True, radar_valid=valid)
            self.assertEqual(snap.radar_ok, want)
            self.assertTrue(snap.lead_status)


class TestResumeNeedsMoreThanOneReading(unittest.TestCase):
    def run_stop(self, reading: Any) -> list[tuple[float, str]]:
        """Stopped 5 s behind a car 4 m away, then `reading(seconds since)` for 3 s. Returns the presses."""
        tr = SendingScheduler(DaemonConfig(enable_auto_resume=True))
        still = {"lead_status": True, "lead_d_rel_m": 4.0, "lead_v_ms": 0.0}
        for t in ticks(1.0, 5.0):
            self.assertIsNone(tr.step(stopped_snap(t, **still)).button)
        out = []
        for t in ticks(6.02, 3.0):
            cmd = tr.step(stopped_snap(t, **{**still, **(reading(t - 6.02) or {})}))
            if cmd.button:
                out.append((round(t - 6.02, 2), cmd.button))
        return out

    def test_one_odd_reading_does_nothing(self) -> None:
        self.assertEqual(self.run_stop(lambda s: {"lead_v_ms": 3.0} if 1.0 <= s < 1.05 else None), [])
        self.assertEqual(self.run_stop(lambda s: {"lead_d_rel_m": 60.0, "lead_v_ms": 3.0} if 1.0 <= s < 1.05 else None), [])
        self.assertEqual(self.run_stop(lambda s: {"cc_resume": True} if 1.0 <= s < 1.05 else None), [])

    def test_two_odd_readings_around_a_hole_in_the_data_do_nothing(self) -> None:
        for hole in ("car_data_valid", "radar_ok"):
            def reading(s: float, hole: str = hole) -> dict[str, Any] | None:
                if 1.0 <= s < 1.05 or 1.4 <= s < 1.45:
                    return {"lead_v_ms": 3.0}
                return {"lead_v_ms": 3.0, hole: False} if 1.05 <= s < 1.4 else None
            with self.subTest(hole):
                self.assertEqual(self.run_stop(reading), [])

    def test_a_car_that_drives_off_still_resumes(self) -> None:
        for name, reading in {
            "lead drives off": lambda s: {"lead_v_ms": 1.5, "lead_d_rel_m": 4.0 + 1.5 * s},
            "openpilot asks": lambda s: {"cc_resume": True},
        }.items():
            with self.subTest(name):
                first = self.run_stop(reading)[0]
                self.assertEqual(first[1], "res")
                self.assertLessEqual(first[0], 0.4)

    def test_a_far_car_never_seen_closer_does_nothing(self) -> None:
        tr = SendingScheduler(DaemonConfig(enable_auto_resume=True))
        for t in ticks(1.0, 10.0):
            self.assertIsNone(tr.step(stopped_snap(t, lead_status=True, lead_d_rel_m=60.0, lead_v_ms=5.0)).button)


class FakeSM:
    """A SubMaster that has a new valid message on every update, unless told otherwise."""

    def __init__(self, cs: Any, cc: Any) -> None:
        self.data = {"carState": cs, "carControl": cc}
        self.updated = dict.fromkeys(self.data, True)
        self.valid = dict.fromkeys(self.data, True)
        self.age = dict.fromkeys(self.data, 0.0)
        self.logMonoTime = dict.fromkeys(self.data, 0)

    def update(self, _timeout: int) -> None:
        self.logMonoTime = {s: int((time.monotonic() - age) * 1e9) for s, age in self.age.items()}

    def __getitem__(self, svc: str) -> Any:
        return self.data[svc]


def car(v_mph: float = 45.0, **kw: Any) -> SimpleNamespace:
    return SimpleNamespace(
        vEgo=v_mph * MPH_TO_MS, aEgo=0.0, standstill=False, gasPressed=False, brakePressed=False,
        leftBlinker=False, rightBlinker=False,
        cruiseState=SimpleNamespace(enabled=True, available=True, standstill=False, speedCluster=v_mph * MPH_TO_MS),
        **kw,
    )


def car_params(brand: str = "ford", op_long: bool = False) -> bytes:
    return structs_car.CarParams.new_message(brand=brand, openpilotLongitudinalControl=op_long).to_bytes()


def controls(enabled: bool = True) -> SimpleNamespace:
    return SimpleNamespace(enabled=enabled, cruiseControl=SimpleNamespace(resume=False, cancel=not enabled))


class TestLastLookBeforeSending(unittest.TestCase):
    def test_each_reason_to_hold_back(self) -> None:
        self.assertIsNone(PreSendCarCheck(FakeSM(car(), controls()))())
        self.assertEqual(PreSendCarCheck(FakeSM(car(), controls(False)))(), "openpilot_not_engaged")
        for field in ("brakePressed", "gasPressed"):
            cs = car()
            setattr(cs, field, True)
            self.assertEqual(PreSendCarCheck(FakeSM(cs, controls()))(), "pedal")
        cs = car()
        cs.cruiseState.enabled = False
        self.assertEqual(PreSendCarCheck(FakeSM(cs, controls()))(), "cruise_off")
        for svc in ("carState", "carControl"):
            sm = FakeSM(car(), controls())
            sm.age[svc] = 0.2
            self.assertEqual(PreSendCarCheck(sm)(), f"old_{svc}")
            sm = FakeSM(car(), controls())
            sm.valid[svc] = False
            self.assertEqual(PreSendCarCheck(sm)(), f"invalid_{svc}")

    def test_both_transports_send_nothing_when_told_no(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tx = pathlib.Path(tmp) / "tx.json"
            panda = PandaFordLink(tx_path=str(tx), dry_run=False)
            panda.ingest_083_frame(IDLE, 10.0)
            self.assertEqual(panda.send_button("set_dec", 10.0, pre_send=lambda: "pedal"), (False, "aborted_car_state:pedal", []))
            self.assertFalse(tx.exists())
            self.assertTrue(panda.send_button("set_dec", 10.0, pre_send=lambda: None)[0])
            self.assertTrue(tx.exists())

        r_fd, w_fd = os.pipe()
        link = SlcanHs2Link("x", dry_run=False, delay_ms=0.0)
        link.fd = w_fd
        sent: list[bytes] = []
        try:
            with mock.patch.object(link, "poll", return_value=[]), \
                    mock.patch.object(links.os, "write", side_effect=lambda _fd, b: sent.append(b)):
                def fresh() -> float:
                    link.last_083, link.last_083_time = IDLE, time.monotonic()
                    return link.last_083_time
                self.assertEqual(link.send_button("set_dec", fresh(), pre_send=lambda: "pedal"), (False, "aborted_car_state:pedal", []))
                self.assertEqual(sent, [])
                # a Resume is two frames: a brake between them stops the second
                answers = iter([None, "pedal"])
                ok, info, _ = link.send_button("res", fresh(), dual_hold=True, pre_send=lambda: next(answers))
                self.assertTrue(ok)
                self.assertIn("dual_aborted_car_state:pedal", info)
                self.assertEqual(len(sent), 1)
                link.send_button("res", fresh(), dual_hold=True, pre_send=lambda: None)
                self.assertEqual(len(sent), 3)
        finally:
            link.fd = None
            os.close(r_fd)
            os.close(w_fd)


class TestCarGate(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.params, self.dir = make_params(tmp.name)

    def test_only_a_ford_on_its_own_acc(self) -> None:
        for raw, want in ((car_params(), True), (car_params(op_long=True), False), (car_params("toyota"), False),
                          (b"garbage", False), (b"", False), (None, False)):
            with self.subTest(raw=raw):
                path = self.dir / "CarParams"
                path.unlink(missing_ok=True)
                if raw is not None:
                    path.write_bytes(raw)
                gate = CarGate(self.params)
                gate.poll(0.0)
                self.assertEqual(gate.ok, want)
        gate = CarGate(None)
        gate.poll(0.0)
        self.assertFalse(gate.ok)

    def test_follows_the_next_car_start_and_forgets_the_old_speed(self) -> None:
        path = self.dir / "CarParams"
        path.write_bytes(car_params())
        cfg = DaemonConfig(enable_mtsc=True)
        tr = SendingScheduler(cfg)
        rc = Runtime(cfg, tr, car_gate=CarGate(self.params))
        self.assertEqual(rc.poll(make_snap(now=1.0))[0], {"event": "car", "ok": True})
        self.assertTrue(any(rc.step(curve_snap(t)).button for t in ticks(1.0, 1.0)))
        path.write_bytes(car_params(op_long=True))  # openpilot longitudinal was turned on
        self.assertEqual(rc.poll(make_snap(now=3.0))[0], {"event": "car", "ok": False})
        self.assertIsNone(tr.v_cruise_saved_mph)
        cmds = [rc.step(curve_snap(t)) for t in ticks(3.0, 2.0)]
        self.assertFalse(any(c.button for c in cmds))
        self.assertEqual(cmds[-1].reason, "car_not_supported")
        self.assertIsNotNone(rc.quiet_reason)  # also what keeps the gap controller from pressing

    def test_an_unreadable_on_switch_is_off(self) -> None:
        for raw, want in ((b"1", True), (b"0", False), (b"", False), (b"\x00\x01", False)):
            (self.dir / "AicbmEnabled").write_bytes(raw)
            ps = AicbmParamsSync(DaemonConfig(), self.params)
            ps.load_initial()
            self.assertEqual(ps.enabled, want)
        ps = AicbmParamsSync(DaemonConfig(), self.params)
        with mock.patch.object(self.params, "get", side_effect=RuntimeError("unreadable")), \
                mock.patch.object(runtime, "read_transport_param", return_value="slcan"):
            ps.load_initial()
        self.assertFalse(ps.enabled)


class TestOneDaemonPerAdapter(unittest.TestCase):
    def test_second_daemon_is_refused_and_leaves_the_first_alone(self) -> None:
        master_fd, slave_fd = pty.openpty()
        port = os.ttyname(slave_fd)
        first, second = SlcanHs2Link(port), SlcanHs2Link(port)
        try:
            first.open()
            os.close(slave_fd)  # the exclusive claim lasts until the last one closes the port
            slave_fd = -1
            os.set_blocking(master_fd, False)
            os.read(master_fd, 4096)
            with self.assertRaises(OSError):
                second.open()
            second.close()
            with self.assertRaises(BlockingIOError):  # not even a "close the channel" to the adapter
                os.read(master_fd, 4096)
            first.close()
            second.open()  # free again
        finally:
            first.close()
            second.close()
            os.close(master_fd)
            if slave_fd != -1:
                os.close(slave_fd)


class TestWholeLoopOnTheAdapter(unittest.TestCase):
    """The real daemon loop, live, on a pretend adapter: what reaches the truck's bus."""

    def frames_sent(self, cs: Any = None, cc: Any = None, valid: bool = True, params: bytes | None = b"ford",
                    last_look: Any = None) -> int:
        """Presses in 1.2 s. `last_look`: the car state only the check right before sending gets to see."""
        cs, cc = cs or car(), cc or controls()
        off = SimpleNamespace(enabled=False, active=False, vTarget=255.0, currentLateralAccel=0.0, state="disabled",
                              aTarget=0.0, maxPredictedLateralAccel=0.0)
        bend = SimpleNamespace(enabled=True, active=True, vTarget=35.0 * MPH_TO_MS)
        resolver = SimpleNamespace(speedLimitValid=False, speedLimit=0.0, speedLimitFinal=0.0, source="none")
        data = {
            "carState": cs, "carControl": cc, "can": [],
            "longitudinalPlanSP": SimpleNamespace(smartCruiseControl=SimpleNamespace(map=bend, vision=off),
                                                  speedLimit=SimpleNamespace(resolver=resolver)),
            "radarState": SimpleNamespace(leadOne=SimpleNamespace(present=False)),
        }

        class LiveSM:
            def __init__(self, services: list[str]) -> None:
                self.updated = dict.fromkeys(services, True)
                self.valid = {s: valid or s not in ("carState", "carControl") for s in services}
                self.logMonoTime: dict[str, int] = {}
                self.data = {**data, "carState": last_look} if last_look and "radarState" not in services else data

            def update(self, _timeout: int) -> None:
                self.logMonoTime = dict.fromkeys(self.updated, int(time.monotonic() * 1e9))

            def __getitem__(self, svc: str) -> Any:
                return self.data[svc]

        master_fd, slave_fd = pty.openpty()
        os.set_blocking(master_fd, False)
        got = bytearray()
        stop = threading.Event()

        def truck() -> None:  # the steering column: an idle 0x083 every 100 ms
            while not stop.is_set():
                os.write(master_fd, format_slcan_tx(ADDR_083, IDLE))
                stop.wait(0.1)
                try:
                    got.extend(os.read(master_fd, 65536))
                except BlockingIOError:
                    pass

        thread = threading.Thread(target=truck)
        try:
            with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()), \
                    fake_cereal(LiveSM, log_from_bytes=runtime.messaging.log_from_bytes):
                store, root = make_params(tmp)
                (root / "AicbmEnabled").write_bytes(b"1")
                if params is not None:
                    (root / "CarParams").write_bytes(car_params() if params == b"ford" else params)
                args = d.build_arg_parser().parse_args(
                    ["--port", os.ttyname(slave_fd), *LIVE, "--mtsc", "--no-dashcam-lock", "--seconds", "1.2", "--tuning-file", "",
                     "--log-dir", os.path.join(tmp, "logs")])
                thread.start()
                self.assertFalse(d.run_daemon(args, params=store))
        finally:
            stop.set()
            thread.join()
            os.close(master_fd)
            os.close(slave_fd)
        frames = [f for f in (parse_slcan_line(line) for line in bytes(got).split(b"\r")) if f and f[0] == ADDR_083]
        # An idle frame coming back is Linux's echo of the truck's first one, from before the daemon set up the port
        self.assertTrue(all(dat == IDLE or detect_physical_buttons(dat) for _, dat in frames), frames)
        return sum(dat != IDLE for _, dat in frames)

    def test_presses_only_when_everything_is_right(self) -> None:
        self.assertGreater(self.frames_sent(), 0)
        braking = car()
        braking.brakePressed = True
        cases: dict[str, dict[str, Any]] = {
            "brake pressed after the decision": {"last_look": braking},
            "openpilot dropped out, cruise still on": {"cc": controls(False)},
            "CAN gone, card repeats the last car state": {"valid": False},
            "openpilot longitudinal": {"params": car_params(op_long=True)},
            "not a Ford": {"params": car_params("toyota")},
            "no car start yet": {"params": None},
        }
        for name, case in cases.items():
            with self.subTest(name):
                self.assertEqual(self.frames_sent(**case), 0)


class TestRunByManager(unittest.TestCase):
    """What the boot script used to do: wait for the adapter, open it, start again, keep logs, stop when told."""

    @staticmethod
    def args(*flags: str) -> Any:
        return d.build_arg_parser().parse_args(["--no-params", "--tuning-file", "", *flags])

    def test_waits_for_the_adapter_comes_back_after_an_unplug_and_stops_when_told(self) -> None:
        stop, calls = threading.Event(), []

        def run(_args: Any, _stop: threading.Event, subs: Any, wait_to_enable: bool) -> bool:
            calls.append((subs, wait_to_enable))
            if len(calls) <= 2:
                raise AdapterUnavailableError("no USB CAN adapter")
            if len(calls) == 3:
                raise SlcanDisconnectedError("unplugged")
            return len(calls) == 4  # the transport changed: again at once; then a clean stop
        with mock.patch.object(d, "run_daemon", run), mock.patch.object(d, "ADAPTER_RETRY_S", 0.01), \
                mock.patch.object(d.cloudlog, "warning") as warn:
            d.supervise(self.args(), stop)
        self.assertTrue(all(c[0] is calls[0][0] for c in calls))  # the same sockets every time
        # waits for a stop until it has run once; after an unplug or a transport change it goes on
        self.assertEqual([c[1] for c in calls], [True, True, True, False, False])
        self.assertEqual(warn.call_count, 2)  # once per problem, not once per try

        thread = threading.Thread(target=d.supervise, args=(self.args(), stop))
        with mock.patch.object(d, "find_acm_ports", return_value=[]):
            thread.start()
            time.sleep(0.1)
            self.assertTrue(thread.is_alive())
            stop.set()
            thread.join(1.0)
        self.assertFalse(thread.is_alive())

    def test_manager_entry_is_live_and_ends_on_the_managers_signal(self) -> None:
        seen: list[Any] = []

        def supervise(args: Any, stop: threading.Event) -> None:
            seen.append(args)
            self.assertFalse(stop.is_set())
            os.kill(os.getpid(), signal.SIGINT)
            self.assertTrue(stop.wait(1.0))
        before = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
        try:
            with mock.patch.object(d, "supervise", supervise):
                d.main()
        finally:
            for sig, handler in before.items():
                signal.signal(sig, handler)
        self.assertFalse(d.resolve_tx_mode(seen[0]))
        self.assertTrue(seen[0].params and seen[0].dashcam_lock and seen[0].mtsc)
        self.assertEqual(seen[0].log_dir, d.AICBM_LOG_DIR)

    def test_subscribes_to_nothing_until_the_adapter_is_open(self) -> None:
        for error in (OSError("busy"), links.termios.error("gone while opening")):
            with mock.patch.object(SlcanHs2Link, "_open", side_effect=error), mock.patch.object(car_data.messaging, "SubMaster") as sm, \
                    self.assertRaises(AdapterUnavailableError):
                d.run_daemon(self.args("--port", "/dev/x"))
            sm.assert_not_called()

    def test_turned_on_in_the_middle_of_a_drive_it_waits_for_cruise_off_or_a_stop(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            params, folder = make_params(tmp)
            (folder / "AicbmEnabled").write_bytes(b"1")

            def rig() -> tuple[AicbmParamsSync, Runtime]:
                cfg = DaemonConfig()
                ps = AicbmParamsSync(cfg, params)
                ps.load_initial(wait_to_enable=True)
                return ps, Runtime(cfg, SendingScheduler(cfg), params_sync=ps)
            ps, rc = rig()
            rc.poll(make_snap(now=0.0, v_mph=0, cluster_mph=0, cruise_enabled=False, car_data_valid=False))  # nothing heard yet
            self.assertIsNotNone(rc.quiet_reason)
            for t in range(1, 30):
                rc.poll(make_snap(now=float(t), v_mph=60, cluster_mph=60))
                self.assertTrue(rc.quiet_reason and ps.waiting_enable)
            rc.poll(make_snap(now=31.0, v_mph=50, cluster_mph=60, cruise_enabled=False))
            self.assertIsNone(rc.quiet_reason)
            _, rc = rig()  # car just started: on at once
            rc.poll(make_snap(now=0.0, v_mph=0, cluster_mph=0, cruise_enabled=False))
            self.assertIsNone(rc.quiet_reason)
            _, rc = rig()  # parked: nothing is ever heard
            for t in (0.0, 1.1, 2.2):
                rc.poll(make_snap(now=t, v_mph=0, cluster_mph=0, cruise_enabled=False, car_data_valid=False))
            self.assertIsNone(rc.quiet_reason)

    def test_opens_an_adapter_the_os_left_to_root(self) -> None:
        for allowed, want in ((True, []), (False, [["sudo", "-n", "chown", "root:dialout", "/dev/x"], ["sudo", "-n", "chmod", "660", "/dev/x"]])):
            with mock.patch.object(links.os, "access", return_value=allowed), mock.patch.object(links.subprocess, "run") as run:
                ensure_port_access("/dev/x")
            self.assertEqual([c.args[0] for c in run.call_args_list], want)

    def test_logs_are_limited_and_presses_go_to_the_drives_own_log(self) -> None:
        tx = {"t": 1.0, "event": "tx", "button": "set_dec", "tx_info": "tx", "cluster_mph": 45, "target_mph": 40, "source": "s", "reason": "r"}
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(run_log, "AICBM_LOG_MAX_BYTES", 2000), \
                mock.patch.object(run_log.cloudlog, "event") as event:
            log = RunLog(tmp + "/logs")
            for i in range(500):
                log.line(f"line {i} " + "x" * 80)
                log.event(tx)
            log.close()
            files = sorted(os.listdir(tmp + "/logs"))
            self.assertEqual(len(files), 2 * (AICBM_LOG_KEEP + 1))
            self.assertLess(sum(os.path.getsize(f"{tmp}/logs/{f}") for f in files), 2 * 2000 * (AICBM_LOG_KEEP + 1) + 1)
            self.assertEqual(event.call_count, 500)
            self.assertEqual(event.call_args.kwargs["button"], "set_dec")

    def test_registered_with_manager_and_never_stops_openpilot(self) -> None:
        from openpilot.bluepilot.system.manager.restarting_process import RestartingPythonProcess
        from openpilot.system.manager.process_config import managed_processes
        from bluepilot.aicbm import availability
        proc = managed_processes[availability.PROCESS]
        self.assertIsInstance(proc, RestartingPythonProcess)
        self.assertIs(__import__(proc.module, fromlist=["main"]).main, d.main)
        import openpilot.selfdrive.selfdrived.selfdrived as sd
        self.assertIn(f"ignored_processes.add('{availability.PROCESS}')", pathlib.Path(sd.__file__).read_text())


if __name__ == "__main__":
    unittest.main()
