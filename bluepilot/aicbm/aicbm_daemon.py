"""BluePilot A-ICBM (Advanced ICBM) daemon: moves Ford's stock ACC set speed and follow gap with cruise button presses.

Manager runs it (openpilot/system/manager/process_config.py) while the car is on and A-ICBM is on. It reads the car, the
planner and the radar from cereal, decides on a set speed, and presses the buttons over a USB CAN adapter on the
steering-column bus or, by the driver's choice, through the panda. Stock ACC and AEB stay in control of throttle and brakes,
and a button or pedal of the driver's always wins. README.md has the features and the safety rules.

By hand, from the openpilot folder with A-ICBM off, listening only (it can't send without --live-tx and --confirm-tx):
  python -m bluepilot.aicbm.aicbm_daemon --dry-run --debug
"""

from __future__ import annotations

import argparse
import signal
import threading
import time
from typing import Any

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from bluepilot.aicbm.car_data import CarReader, PreSendCarCheck, SubMasters
from bluepilot.aicbm.config import AICBM_TUNING_FILE, DaemonConfig, load_aicbm_tuning
from bluepilot.aicbm.follow_gap import DynamicGapController
from bluepilot.aicbm.links import AdapterUnavailableError, PandaFordLink, SlcanDisconnectedError, SlcanHs2Link, ensure_port_access, find_acm_ports
from bluepilot.aicbm.panda_bridge import PANDA_TX_PATH
from bluepilot.aicbm.run_log import AICBM_LOG_DIR, Reporter, RunLog
from bluepilot.aicbm.runtime import AicbmParamsSync, CarGate, DashcamLock, Runtime, read_transport_param
from bluepilot.aicbm.scheduler import PressScheduler

ADAPTER_RETRY_S = 5.0


def parse_gap_band_arg(text: str, kind: type) -> tuple:
    try:
        return tuple(kind(x) for x in text.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"expected comma-separated {kind.__name__}s, got {text!r}") from exc


def resolve_tx_mode(args: argparse.Namespace) -> bool:
    """Return dry_run (True = listen-only, False = live TX); fail loud on ambiguous flags."""
    if args.dry_run and args.live_tx:
        raise SystemExit("Refusing ambiguous flags: --dry-run cannot be combined with --live-tx.")
    if args.live_tx and not args.confirm_tx:
        raise SystemExit("Refusing live TX without BOTH --live-tx and --confirm-tx.")
    return not (args.live_tx and args.confirm_tx)


def resolve_transport(args: argparse.Namespace, params: Any) -> tuple[str, str | None]:
    """('slcan', port) or ('panda', None): the command line's choice, then the setting. Never one in place of the other."""
    choice = "slcan" if args.port else args.transport or (read_transport_param(params) if params is not None else "slcan")
    if choice == "panda":
        return "panda", None
    ports = [args.port] if args.port else find_acm_ports()
    if not ports:
        raise AdapterUnavailableError("no USB CAN adapter (/dev/ttyACM*)")
    return "slcan", ports[0]


def run_daemon(
    args: argparse.Namespace, stop: threading.Event | None = None, params: Any = None,
    subs: SubMasters | None = None, wait_to_enable: bool = False,
) -> bool:
    """Run until `stop` or --seconds. True to be started again at once: the driver picked the other transport."""
    if params is None and args.params:
        params = Params()
    dry_run = resolve_tx_mode(args)
    _, port = resolve_transport(args, params)
    link: SlcanHs2Link | PandaFordLink
    if port is not None:
        ensure_port_access(port)
        link = SlcanHs2Link(port=port, dry_run=dry_run, delay_ms=args.delay_ms)
    else:
        link = PandaFordLink(tx_path=args.panda_tx_path, dry_run=dry_run)
    try:
        link.open()  # before anything is subscribed to (SubMasters)
        return _run_loop(args, stop or threading.Event(), params, subs or SubMasters(), wait_to_enable, link, dry_run)
    finally:
        link.close()


def _run_loop(
    args: argparse.Namespace, stop: threading.Event, params: Any, subs: SubMasters, wait_to_enable: bool,
    link: SlcanHs2Link | PandaFordLink, dry_run: bool,
) -> bool:
    cfg = DaemonConfig(
        floor_mph=args.floor_mph,
        enable_vtsc=args.vtsc,
        enable_mtsc=args.mtsc,
        enable_lead_prebrake=args.lead_prebrake,
        enable_antisurge=args.antisurge,
        enable_auto_resume=args.auto_resume,
        enable_saved_restore=args.saved_restore,
        enable_dynamic_gap=args.dynamic_gap,
        enable_autospeed=args.autospeed,
        enable_autospeed_model=args.autospeed_model,
        gap_band_edges_mph=args.gap_band_edges,
        gap_band_bars=args.gap_band_bars,
    )
    # The flags, then the settings over them, then the tuning file over those
    params_sync = AicbmParamsSync(cfg, params, initial_debug=bool(args.debug))
    settings = params_sync.load_initial(wait_to_enable)
    tuning, tuning_warnings = load_aicbm_tuning(cfg, args.tuning_file)
    scheduler = PressScheduler(cfg)
    try:
        gap_ctrl = DynamicGapController(cfg)
    except ValueError as exc:
        raise SystemExit(f"Refusing to start: {exc}") from exc
    runtime = Runtime(
        cfg, scheduler, gap_ctrl, DashcamLock(scheduler, gap_ctrl, params if args.dashcam_lock else None), params_sync,
        car_gate=None if dry_run else CarGate(params),
    )
    reader = CarReader(cfg, link, subs, dry_run)
    pre_send = None if dry_run else PreSendCarCheck(subs.get(["carState", "carControl"], "pre_send"))
    start_t = time.monotonic()
    log = RunLog(args.log_dir)
    report = Reporter(log, cfg, scheduler, gap_ctrl, link, start_t, args.status_interval_s)

    transport = "panda" if isinstance(link, PandaFordLink) else f"slcan:{link.port}"
    log.line(f"[AICBM] Starting on {transport} | {'DRY-RUN, sending nothing' if dry_run else 'LIVE-TX'} | services={reader.services}")
    log.line(f"[AICBM] Settings: {', '.join(settings) or 'not used'} | dashcamLock={args.dashcam_lock}")
    log.line(f"[AICBM] Config: {cfg}")
    if runtime.dashcam_lock.dashcam:
        log.line("[AICBM] DASHCAM lock ON -- sending nothing")
    if tuning:
        log.line(f"[AICBM] Tuning ({args.tuning_file}): {', '.join(tuning)}")
    for warning in tuning_warnings:
        log.line(f"[AICBM] WARNING tuning ({args.tuning_file}): {warning}")
    log.event({"event": "start", "t": 0.0, "mono": round(start_t, 3), "transport": transport.split(":", maxsplit=1)[0], "live": not dry_run})

    try:
        while not stop.is_set():
            now = time.monotonic()
            if 0 < args.seconds <= now - start_t:
                break
            snap = reader.read(now, link.poll(timeout_s=0.02))
            if pre_send is not None:
                pre_send.drain()

            changes = runtime.poll(snap)
            report.debug = params_sync.debug
            report.buttons(snap)
            report.changes(now, changes, runtime.dashcam_lock.waiting)
            if params_sync.transport_restart_requested:
                log.line("[AICBM] Button Transport changed; starting again on the other one.")
                return True

            cmd = runtime.step(snap)
            report.decision(now)
            busy = cmd.button is not None or scheduler.pending_dec > 0 or scheduler.pending_inc > 0 or now < scheduler.driver_yield_until
            gap_cmd = None if runtime.quiet_reason else gap_ctrl.step(snap, busy_with_speed=busy)
            report.gap(snap)
            if cmd.button is None and gap_cmd is not None:
                cmd = gap_cmd

            if cmd.button is None:
                report.no_press(snap, cmd)
            else:
                ok, tx_info, driver_buttons = link.send_button(cmd.button, now, dual_hold=cmd.dual_hold, pre_send=pre_send)
                if ok and dry_run:
                    reader.pretend(cmd.button)
                if ok:
                    (gap_ctrl if cmd is gap_cmd else scheduler).sent(cmd, now)
                if driver_buttons:  # the driver was faster
                    pressed_t = time.monotonic()
                    scheduler.on_physical_rx(driver_buttons, pressed_t, snap.cruise_enabled, snap.cluster_mph)
                    if "gap_toggle" in driver_buttons:
                        gap_ctrl.on_physical_gap(pressed_t)
                report.press(snap, cmd, tx_info)
            report.status(snap, cmd)
        return False
    finally:
        log.line(f"[AICBM] Stopped. 0x083_rx={link.rx_083_count}, tx={link.tx_count}")
        log.close()


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="BluePilot A-ICBM (Advanced ICBM) daemon (Alpha)")
    p.add_argument("--transport", choices=("slcan", "panda"), default=None,
                   help="Button transport (default: the Button Transport setting)")
    p.add_argument("--port", default=None, help="Serial device path for slcan (forces --transport slcan)")
    p.add_argument("--panda-tx-path", default=PANDA_TX_PATH,
                   help=f"Short-TTL IPC path for Ford panda bridge in card.py (default: {PANDA_TX_PATH})")
    p.add_argument("--dry-run", action="store_true", help="Listen-only M1+O (default when --live-tx not set)")
    p.add_argument("--live-tx", action="store_true", help="Enable active HS2 CAN TX (requires --confirm-tx)")
    p.add_argument("--confirm-tx", action="store_true", help="Required safety confirmation with --live-tx")
    p.add_argument("--floor-mph", type=int, default=15, help="Minimum ACC set speed in mph (default: 15)")
    p.add_argument("--delay-ms", type=float, default=12.0, help="Post-RX TX delay in ms (default: 12)")
    p.add_argument("--seconds", type=float, default=0.0, help="Run for N seconds then exit (0 = indefinite)")
    p.add_argument("--status-interval-s", type=float, default=5.0, help="How often to log a status line (s)")
    p.add_argument("--log-dir", default=None, help="Folder for aicbm.log and aicbm.jsonl (default: print, and keep no events)")
    p.add_argument("--debug", action=argparse.BooleanOptionalAction, default=False,
                   help="Enhanced diagnostic logging (state transitions, ACKs, physical RX, gap/prebrake probes)")

    # Uniform on/off feature flags
    p.add_argument("--vtsc", action=argparse.BooleanOptionalAction, default=True,
                   help="BluePilot Vision Turn Speed Control curve slowdown (default: on)")
    p.add_argument("--mtsc", action=argparse.BooleanOptionalAction, default=False,
                   help="BluePilot Map Turn Speed Control curve slowdown (default: off)")
    p.add_argument("--lead-prebrake", action=argparse.BooleanOptionalAction, default=False,
                   help="Smooth lead pre-braking + recovery hysteresis + traffic cap (default: off)")
    p.add_argument("--antisurge", action=argparse.BooleanOptionalAction, default=False,
                   help="Lane-change / lead-clear anti-surge ramp (default: off)")
    p.add_argument("--auto-resume", action=argparse.BooleanOptionalAction, default=False,
                   help="Standstill Res+ auto-resume on lead departure (default: off)")
    p.add_argument("--saved-restore", action=argparse.BooleanOptionalAction, default=False,
                   help="Restore pre-slowdown speed on Res after braking (default: off)")
    p.add_argument("--dynamic-gap", action=argparse.BooleanOptionalAction, default=False,
                   help="Dynamic ACC follow-gap switching via 0x18A + wipers + cut-in (default: off)")
    p.add_argument("--autospeed", action=argparse.BooleanOptionalAction, default=False,
                   help="Smoothed modelV2 scene-based speed control down to 15 mph floor (default: off)")
    p.add_argument("--autospeed-model", action=argparse.BooleanOptionalAction, default=True,
                   help="Auto Speed also slows for the model's predicted stops/turns (off = posted limit + offset only; default: on)")
    p.add_argument("--dashcam-lock", action=argparse.BooleanOptionalAction, default=True,
                   help="Obey BluePilot OpenpilotEnabledToggle dashcam switch (default: on)")

    p.add_argument("--gap-band-edges", type=lambda s: parse_gap_band_arg(s, float),
                   default=DaemonConfig.gap_band_edges_mph,
                   help="city|suburban and suburban|highway edges in mph (default: 35,55)")
    p.add_argument("--gap-band-bars", type=lambda s: parse_gap_band_arg(s, int),
                   default=DaemonConfig.gap_band_bars,
                   help="follow-gap bar for city,suburban,highway, each 1..4 (default: 1,2,2)")
    p.add_argument("--params", action=argparse.BooleanOptionalAction, default=True,
                   help="Follow the A-ICBM settings, which then decide over the feature flags (default: on)")
    p.add_argument("--tuning-file", default=AICBM_TUNING_FILE,
                   help=f"Optional deep-tuning JSON file loaded at start (default: {AICBM_TUNING_FILE}; empty disables)")
    return p


# What manager runs. The settings (Params) decide which features are on.
MANAGED_FLAGS = ("--live-tx", "--confirm-tx", "--mtsc", "--log-dir", AICBM_LOG_DIR)


def supervise(args: argparse.Namespace, stop: threading.Event) -> None:
    """Keep the daemon running until `stop`: wait for the adapter, and start again after an unplug or a transport change."""
    last_problem = ""
    subs = SubMasters()
    first = True  # until it has run: after an unplug it goes on where it was, a new process waits (load_initial)
    while not stop.is_set():
        wait_s = 0.0
        try:
            if not run_daemon(args, stop, subs=subs, wait_to_enable=first):
                return
            first, last_problem = False, ""
        except OSError as exc:
            first = first and isinstance(exc, AdapterUnavailableError)
            if str(exc) != last_problem:
                last_problem = str(exc)
                cloudlog.warning(f"A-ICBM can't use its button transport, trying again: {exc}")
            wait_s = ADAPTER_RETRY_S
        stop.wait(wait_s)


def _stop_on_signal() -> threading.Event:
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    return stop


def main() -> None:
    supervise(build_arg_parser().parse_args(MANAGED_FLAGS), _stop_on_signal())


if __name__ == "__main__":
    try:
        run_daemon(build_arg_parser().parse_args(), _stop_on_signal())
    except SlcanDisconnectedError as _exc:
        raise SystemExit(f"[AICBM] {_exc}") from _exc
