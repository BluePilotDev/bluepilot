"""Shared by the A-ICBM tests."""
from __future__ import annotations

import contextlib
import pathlib
from collections.abc import Iterator
from types import SimpleNamespace
from typing import Any
from unittest import mock

from openpilot.common.params import Params
from bluepilot.aicbm import car_data, runtime
from bluepilot.aicbm.car_data import VehicleSnapshot
from bluepilot.aicbm.config import MPH_TO_MS, DaemonConfig
from bluepilot.aicbm.follow_gap import DynamicGapController
from bluepilot.aicbm.scheduler import ActionCommand, PressScheduler

# Pre-braking as it was before it faded out with speed: for tests of its other rules, which use moving cars at 35-55 mph
NO_FADE: dict[str, Any] = {"lead_prebrake_moving_max_v_mph": 99, "lead_prebrake_fade": ()}

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]


def make_params(root: str | pathlib.Path) -> tuple[Params, pathlib.Path]:
    """Real Params kept under `root`, and the folder with their files."""
    params = Params(str(root))
    folder = pathlib.Path(params.get_param_path())
    folder.mkdir(parents=True, exist_ok=True)
    return params, folder


def make_snap(
    now: float = 10.0,
    v_mph: float = 45.0,
    cluster_mph: int = 45,
    cruise_enabled: bool = True,
    **kwargs,
) -> VehicleSnapshot:
    return VehicleSnapshot(
        now=now,
        v_ego_ms=v_mph * MPH_TO_MS,
        cluster_mph=cluster_mph,
        cruise_enabled=cruise_enabled,
        cruise_available=True,
        standstill=kwargs.pop("standstill", v_mph < 0.2),
        gas_pressed=kwargs.pop("gas_pressed", False),
        brake_pressed=kwargs.pop("brake_pressed", False),
        left_blinker=kwargs.pop("left_blinker", False),
        right_blinker=kwargs.pop("right_blinker", False),
        op_engaged=kwargs.pop("op_engaged", True),
        car_data_valid=kwargs.pop("car_data_valid", True),
        radar_ok=kwargs.pop("radar_ok", True),
        **kwargs,
    )


class SendingScheduler(PressScheduler):
    """A PressScheduler whose presses always go out, as they nearly always do."""

    def step(self, snap: VehicleSnapshot) -> ActionCommand:
        cmd = super().step(snap)
        if cmd.button is not None:
            self.sent(cmd, snap.now)
        return cmd


class SendingGapController(DynamicGapController):
    """The same for the follow gap."""

    def step(self, snap: VehicleSnapshot, busy_with_speed: bool = False) -> ActionCommand | None:
        cmd = super().step(snap, busy_with_speed)
        if cmd is not None:
            self.sent(cmd, snap.now)
        return cmd


class FakeCarControlSP:
    """The part of a capnp CarControlSP reader that filter_stock_icbm uses."""

    def __init__(self, send_button: str) -> None:
        self.intelligentCruiseButtonManagement = SimpleNamespace(sendButton=send_button)

    def as_builder(self) -> FakeCarControlSP:
        return FakeCarControlSP(self.intelligentCruiseButtonManagement.sendButton)

    def as_reader(self) -> FakeCarControlSP:
        return self


def slowdown_cfg(**kw) -> DaemonConfig:
    # Fast curve feel: MTSC here is only the setup that steps the cluster down (no curve floor/pace).
    base = {"enable_mtsc": True, "enable_saved_restore": True,
                "curve_below_limit_mph": 99, "curve_below_current_mph": 99, "curve_set_minus_interval_s": 0.20}
    base.update(kw)
    return DaemonConfig(**base)


def slow_down(tr: SendingScheduler, saved: int, target: int) -> tuple[float, int]:
    """Engage at `saved`, let an MTSC demand step the cluster down to `target` with real ACKs."""
    t, clus, acks = 0.0, saved, []
    tr.step(make_snap(now=t, v_mph=saved, cluster_mph=clus))
    while t < 8.0:
        t = round(t + 0.05, 2)
        for a in [a for a in acks if a[0] <= t]:
            clus += a[1]
            acks.remove(a)
        cmd = tr.step(make_snap(now=t, v_mph=saved, cluster_mph=clus, scc_map_enabled=True,
                                scc_map_active=True, scc_map_v_target_ms=target * MPH_TO_MS))
        if cmd.button == "set_dec":
            acks.append((t + 0.25, -1))
        if clus == target and not acks:
            break
    return t, clus


@contextlib.contextmanager
def fake_cereal(sub_master: Any, **sockets: Any) -> Iterator[None]:
    """The daemon on `sub_master` instead of the real one."""
    fake = SimpleNamespace(SubMaster=sub_master, **sockets)
    with mock.patch.object(car_data, "messaging", fake), mock.patch.object(runtime, "messaging", fake):
        yield


@contextlib.contextmanager
def watch_loop() -> Iterator[list[tuple[runtime.Runtime, VehicleSnapshot]]]:
    """Every (runtime, snapshot) the daemon's loop decides on."""
    seen: list[tuple[runtime.Runtime, VehicleSnapshot]] = []
    step = runtime.Runtime.step

    def record(self: runtime.Runtime, snap: VehicleSnapshot) -> ActionCommand:
        seen.append((self, snap))
        return step(self, snap)
    with mock.patch.object(runtime.Runtime, "step", record):
        yield seen
