# BluePilot Advanced ICBM (A-ICBM) (Alpha) — Ford Stock ACC

A-ICBM is `aicbm` in the code, params and logs. On BluePilot 7.1 it was called ACBM (`Acbm*` params, `/data/acbm*` files).

Advanced ICBM for BluePilot 8 (**Alpha — use at your own risk; only road-tested on a 2025 Ford Maverick with USB CAN**).
Stock Ford ACC ships with no curve slow-down and no automated follow-distance change. This daemon adds both plus lead
pre-braking, anti-surge, standstill auto-resume, saved-speed restore, and Auto Speed without touching Ford longitudinal
CAN or panda firmware: it presses the steering column's own cruise buttons, so stock Ford ACC and AEB stay 100% in
control of the throttle and brakes.

**Alpha safety notice — use at your own risk:** A-ICBM is strictly **opt-in** (`AicbmEnabled` defaults to `0`). Only the
**Hardware (USB CAN / `slcan`)** path has been road-tested (on a 2025 Ford Maverick XLT Hybrid); the **Software (Panda)**
path is currently **untested on-road** (unit-tested only). It transmits frames on a safety-relevant bus—read this whole
page before enabling it live. Stock Ford ACC and AEB stay 100% in control of throttle and brakes, and any physical
steering-wheel button press wins immediately.

## What it does

Every driving feature has its own `--<feature>` / `--no-<feature>` CLI toggle:

| feature | CLI flag | mechanism |
|---|---|---|
| Vision curve slow-down (VTSC) | `--vtsc` / `--no-vtsc` (default: on) | reads `longitudinalPlanSP.smartCruiseControl.vision.vTarget`, converts a target below the saved set speed into `Set−` clicks |
| Map curve slow-down (MTSC) | `--mtsc` / `--no-mtsc` (default: off) | reads `longitudinalPlanSP.smartCruiseControl.map.vTarget` through the same curve pipeline |
| Lead pre-braking | `--lead-prebrake` / `--no-lead-prebrake` (default: off) | `radarState.leadOne` closing-rate + 22 s TTC gate → early `Set−` steps whose target glides down (≤ 2.5 mph/s at the threshold, faster with higher `a_req`), plus 30 s TTC recovery hold, 3 s dwell, and closing-lead recovery cap |
| Anti-surge | `--antisurge` / `--no-antisurge` (default: off) | on turn-signal while moving (v ≥ 30 mph; a blinker at a crawl/stop is a turn, not a lane-change trim) and set speed is ≥ 3.5 mph above current speed, lead or no lead; or after a slower limiting lead clears: drops set speed to current speed rounded up to the next mph (a cap below v made Ford ACC brake; 69.4 mph -> 70), holds while signalling (tracking down if traffic slows), then ramps back to saved: 3 mph/s at ≤ 45 mph, +0.04 mph/s per mph above (4 mph/s at 70, cap 4); Set+ paced at 0.20 s (5 mph/s) so the ramp can run, anti-surge takes the hold latch over and skips the 3 s recovery dwell; the tx reason carries `trg=blinker\|lead_left` |
| Standstill auto-resume | `--auto-resume` / `--no-auto-resume` (default: off) | forwards `carControl.cruiseControl.resume` or lead departure at standstill onto the `Res+` button (`dual_hold`) |
| Saved-speed restore after brake | `--saved-restore` / `--no-saved-restore` (default: off) | if you brake while the daemon has lowered the set speed, a `Res` within 180 s climbs back to your pre-slowdown speed (`Set+` engage still sets current speed) |
| Dynamic follow gap | `--dynamic-gap` / `--no-dynamic-gap` (default: off) | cycles `Gap` from 3 speed bands (`--gap-band-edges` `35,55`, `--gap-band-bars` `1,2,2`) + rain wiper bars (`AicbmGapRain`, default `+1`) + highway same-speed close cut-in drop to Bar 1; no presses below 15 mph |
| Dashcam lock | `--dashcam-lock` / `--no-dashcam-lock` (default: on) | polls BluePilot's `OpenpilotEnabledToggle` switch once/s; sends nothing while off (changes apply only with cruise off or at standstill) |
| Enhanced logging | `--debug` / `--no-debug` (default: off) | logs state transitions, cluster ACK deltas, physical RX buttons, dynamic-gap state changes, and pre-brake candidate probes |

## Transports & Hardware

A-ICBM supports two interchangeable button transports, selectable in sunnylink under **Button Transport** (`AicbmTransport`):

1. **Hardware (USB CAN / `slcan`, default — road-tested on 2025 Maverick TRON):**
   - Default transport (`AicbmTransport = 0`); recommended, above all on the 16-byte (TRON) Fords, where BP 8 keeps stock ICBM off. On the **2025 Ford Maverick** the `0x083` steering-column button bus is not available for panda TX.
   - Tap **SCCM `C226A` pins 5/6** (`VDB25 GN-OG` / `VDB26 GY-BU`) — HS2 CAN, 500 kbps. Back-probe or Posi-Tap; the connector sits behind the lower steering-column shroud and contains no airbag wiring.
   - Any **isolated `slcan` USB-CAN adapter** (CANable 2.0 class) with the 120 Ω terminator switch OFF.
   - On AGNOS 19.9 the adapter enumerates as `/dev/ttyACM0` via `cdc_acm`; the `comma` user is in `dialout`, so no `sudo` is needed. AGNOS 20 creates it as `root` only, so `aicbm_autostart.sh` sets `root:dialout` 0660 on it before each start.
   - `0x083` `Steering_Data_FD1` is received at a stable 10.0 Hz — the daemon phase-locks its transmissions to that cadence.

2. **Software (Panda) Transport (`AicbmTransport = 1`, zero hardware mod — UNTESTED ON-ROAD, requires `ShowAdvancedControls`):**
   - **Locked/grayed out in sunnylink** until **Developer → Show Advanced Controls** (`ShowAdvancedControls = 1`) is enabled, and enforced at runtime in `aicbm_autostart.sh`, `aicbm_daemon.py`, and `card.py`.
   - For single-internal-panda Fords on stock ACC, with no hardware mod. Most likely to work where stock ICBM is available.
   - It can be tried on the TRON Fords too, where BP 8 keeps stock ICBM off because panda presses are untried. Expect it may do nothing: on a 2025 Maverick, cancel presses sent through the panda had no effect. If the set speed doesn't change, use the adapter. Stock ICBM itself stays off there.
   - Drains non-conflated `can` `0x083` (`Steering_Data_FD1`) RX frames (`src == 0`, never panda TX echo `>= 128`) and sends short-TTL (`<= 140 ms`) button pulses through `bluepilot/aicbm/panda_bridge.py` hooked into `openpilot/selfdrive/car/card.py` on buses `0` + `2` using existing `ford.h` panda safety rules.
   - *Validation status:* **Untested on-road — use at your own risk.** Unit-tested only; awaiting road verification on any Ford.

## Params required

The planners only publish a target speed when these are enabled. Turn on A-ICBM in sunnylink's **Cruise** page, reboot,
then turn on **Smart Cruise Control → Vision** (and **Map** if you want map curves):

| param | value | why |
|---|---|---|
| `AicbmEnabled` | `1` | turns A-ICBM on, and keeps the two settings below on Fords where stock ICBM is off (`availability.py`) |
| `SmartCruiseControlVision` | `1` | camera/VTSC curve targets |
| `SmartCruiseControlMap` | `1` | optional map-based curve targets (only used with `--mtsc`) |

Also set these once after a fresh install:

* **Vehicle:** **Settings → BluePilot → vehicle → select vehicle → Ford** (e.g. **Ford Maverick 2025-26**; writes `CarPlatformBundle`).
* **Auto updates:** **Settings → BluePilot → disable auto updates** (`DisableUpdates = true`) keeps the branch pinned.
* **Dashcam lock:** **Settings → Toggles → enable sunnypilot** (`OpenpilotEnabledToggle`, on by default) must stay on;
  while it is off the daemon sends nothing.

Stock ICBM (`IntelligentCruiseButtonManagement`) is not needed, and the two are never on together: each is grayed out while
the other is on. If both are on anyway (a restored 7.1 backup), A-ICBM stays on and ICBM is turned off. With A-ICBM on, `card.py`
also drops any stock ICBM press until the next car start, so ICBM can't take over in the middle of a drive: if A-ICBM stops, the
set speed stays where it is. Speed Limit Assist's Assist mode and custom speed intervals need ICBM, so they are off with A-ICBM.
`pcmCruiseSpeed` is left alone. In Software (Panda) mode A-ICBM sends no presses for 2 s after a driver button press or brake.

### A-ICBM settings in sunnylink

On a Ford with stock ACC, sunnylink's **Cruise** page shows **`[BluePilot] Advanced ICBM (A-ICBM) (Alpha)`**. Turning it on
reveals the **`[BluePilot] A-ICBM Settings`** sub-panel, backed by `PERSISTENT | BACKUP` params in
`openpilot/common/params_keys.h` (screenshots are from BP 7.1, before the rename):

| sunnylink Cruise | A-ICBM Sub-Panel |
|---|---|
| <img src="docs/sunnylink_cruise.jpg" alt="sunnylink Cruise page showing A-ICBM sub-panel" width="280" /> | <img src="docs/sunnylink_aicbm_panel.jpg" alt="sunnylink A-ICBM Alpha settings sub-panel" width="280" /> |

| param | default | controls |
|---|---|---|
| `AicbmEnabled` | `0` | opt-in master A-ICBM enable (live quiet lock when `0`; reboot after first enable) |
| `AicbmTransport` | `0` | button transport: `0` Hardware (USB CAN), `1` Software (Panda — untested on-road, requires `ShowAdvancedControls`) |
| `AicbmLeadPrebrake` | `1` | lead pre-braking (`--lead-prebrake`) |
| `AicbmPrebrakeFeel` | `1` | "How Early to Slow" for a car ahead: `0` Late, `1` Medium, `2` Early |
| `AicbmCurveFeel` | `1` | "Slow for Curves", how much to slow for a Vision curve: `0` A little (a bend 80% as sharp as predicted), `1` Medium (the curve speed), `2` A lot (sunnypilot's published target, up to 9 mph lower) |
| `AicbmAntiSurge` | `1` | anti-surge (`--antisurge`) |
| `AicbmDynamicGap` | `1` | dynamic follow gap (`--dynamic-gap`) |
| `AicbmGapProfile` | `0` | follow-gap bars preset: `0` Close (1/2/2), `1` Medium (1/2/3), `2` Far (2/3/4), `3` Custom |
| `AicbmGapCity` / `AicbmGapSuburban` / `AicbmGapHighway` | `1` / `2` / `2` | bars (`1`..`4`) per speed band, used only by the Custom gap profile |
| `AicbmGapRain` | `1` | bars added while the wipers run, capped at 4: `0` Off, `1` +1, `2` +2, `3` always 4 (the wet cut-in guard stays on at `0`) |
| `AicbmAutoResume` | `1` | standstill auto-resume (`--auto-resume`) |
| `AicbmSavedRestore` | `1` | saved-speed restore after brake (`--saved-restore`) |
| `AicbmAutospeed` | `0` | Auto Speed (`--autospeed`) |
| `AicbmAutospeedModel` | `1` | with Auto Speed: also slow for the model's predicted stops and slower road (`--autospeed-model`); off = posted limit + offset only |
| `AicbmAutospeedOffsetMode` | `0` | "Speed Over the Limit": `0` Same Everywhere, `1` Streets and Highways |
| `AicbmAutospeedOffset` | `5` | offset on every road, mode `0` (`-5`..`+15 mph`) |
| `AicbmAutospeedOffsetStreet` / `AicbmAutospeedOffsetHighway` | `3` / `5` | mode `1`: offset for posted limits below 55 mph / 55 mph and up (`-5`..`+15 mph`) |
| `AicbmDebug` | `0` | enhanced debug logging (`--debug`) |

Vision and Map curve slow-downs are controlled directly by sunnypilot's **Cruise → Smart Cruise Control → Vision** (`SmartCruiseControlVision`) and **Map** (`SmartCruiseControlMap`) toggles—no duplicate A-ICBM curve switches are needed.

The daemon reads `/data/params/d/Aicbm*` (`--params-dir`) at startup and polls at 1 Hz using the same safety gates
(turning OFF applies immediately; turning ON applies with cruise off or at standstill, except Auto Speed ON). Feature
toggles and speed-limit offset changes sent via `--control` (companion side screen) persist back to these params so
sunnylink and companion stay in sync; `paused` and `cruise_mph` remain strictly ephemeral. Optional deep-tuning numeric
overrides can be placed in `/data/aicbm_tuning.json` (`--tuning-file`), validated against safe bounds on startup. Note
that `/data/params/d` persistence requires the branch's updated `params_keys.h` C++ build (`Params::clearAll` removes
unregistered keys), and standalone manual CLI runs without `aicbm_autostart.sh` start with optional features off
unless passed on the CLI or persisted in params.

## `0x083` button bit map (2025 Maverick SCCM)

Idle frame is `00e0000002980000`, 10.0 Hz, 100 ms median period.

| button | byte | mask | notes |
|---|---|---|---|
| Cruise On/Off | 4 | `0x40` | `CcButtnOnOffPress` |
| Set+ | 3 | `0x08` | `CcAslButtnSetIncPress` |
| Set− | 3 | `0x10` | `CcAslButtnSetDecPress` |
| Res+ | 3 | `0x02` | `CcAsllButtnResPress` (not `res_inc`) |
| Cancel | 1 | `0x01` | `CcAslButtnCnclPress` |
| Follow Gap | 4 | `0x01` | `AccButtnGapTogglePress`, single button that cycles 4→3→2→1 |
| Lane Centering | 5 | `0x01` | `TjaButtnOnOffPress` |

## Decision pipeline

1. `Set+`/`Set−` are the only speed actuators; target = `min(saved speed, active vTarget)`, floored at 15 mph.
2. While entering a bend, sunnypilot's Vision target is the curve speed plus `aTarget` × 4 s, which is there for
   openpilot's own longitudinal control. As a cruise set speed it is only extra slowing (up to 9 mph), so Medium and
   A little (`AicbmCurveFeel`) leave it out. A little's discount fades out as the measured cornering force nears 2.0 m/s².
   Curve slowdowns are capped to a 30% drop of the saved speed, so noise cannot command 15 mph. The target stays within
   10 mph of the current speed and curve `Set−` is paced at 0.30 s (3.3 mph/s); it follows the car down to the curve's
   speed, below the posted limit when the curve needs it. `curve_below_limit_mph` in the tuning file can add a
   posted-limit floor; it is off (99).
3. A curve entry must exceed a minimum drop (2 mph), persist (0.15 s), and tolerate a short flicker gap (0.25 s);
   a debounced downward ratchet (0.5 s) keeps one speed through the bend.
4. Recovery is blocked while lateral acceleration is above `0.75 m/s²`, at standstill, and for 3 s after
   the daemon's last `Set−` (the anti-surge ramp is exempt: its own rate limit meters the climb). When `--lead-prebrake` is enabled, recovery is also held while a lead is limiting
   or closing inside 30 s TTC (pre-braking starts at 22 s, so the two never meet), for 3 s after the last
   closing-lead reading inside 30 s TTC, and capped at a closing lead's speed + 3 mph. None of this ever
   delays a `Set−`. The pre-brake target itself is rate-limited: it starts one press below the current set
   speed (never above the saved speed) and falls at most `lead_prebrake_max_drop_mph_s` (2.5 mph/s) scaled
   by `max(1, a_req / a_req_thresh)`, so a gentle closure trims and a hard one (`a_req` ≥ 1.9) still falls at the 5 mph/s press pace.
5. Every physical steering-wheel button press seen on the bus wins instantly: TX is yielded for 2 s.

## Transport: why a click is not just a frame

The SCCM re-sends its own `0x083` every 100 ms and stomps a synthetic frame that lands too close to
its idle slot. The daemon therefore waits for a fresh SCCM frame and transmits in the `[12 ms, 35 ms]`
window after it, guaranteeing ~65–88 ms of clean hold. Measured: frames with ≥39 ms until the next
idle were acknowledged 36/36; frames within 32 ms of it were dropped 9/9.

Clicks are counted, not assumed: a `Set−`/`Set+` stays owed until `carState.cruiseState.speedCluster`
actually moves. The timeout watchdog ages the oldest *owed* press (each press carries its own
timestamp), so a sustained burst with ~0.3 s cluster ACKs never trips it. Timeouts retry up to 3
times, and a dead bus latches stalled instead of silently spinning. Credits dropped by a timeout are
remembered for 2× `ack_timeout_s`: a late cluster ACK within that window is credited to the
timed-out press instead of being read as a driver set-speed change (which would clobber `saved`).

## Safety properties

* `--dry-run` is the default: the adapter is put in hardware listen-only mode (`M1+O`), so TX is impossible.
* Live TX requires **both** `--live-tx` and `--confirm-tx`.
* Any physical steering-wheel button on the bus aborts TX immediately.
* Brake or gas pedal, disengagement, or a cluster speed below 15 mph resets state.
* Dashcam lock (`--dashcam-lock`, default on) obeys BluePilot's **enable sunnypilot** switch (`OpenpilotEnabledToggle`),
  applying changes only with cruise off or at standstill.
* The daemon never touches throttle, brakes, steering, or the panda firmware.

## Known limits

* It can only move the **ACC set speed** (and follow-gap bars). It cannot brake; a real deceleration
  still has to come from stock ACC reacting to a lead vehicle.
* 15 mph floor. Below that the set-speed buttons do nothing useful.
* Requires ACC engaged and a saved set speed; `cruiseState` must be valid.
* Follow-gap changes are visible on the cluster; each press pops the gap menu.
* Only road-validated on a 2025 Maverick XLT Hybrid via the **Hardware (USB CAN / `slcan`)** transport. The
  zero-hardware-mod **Software (Panda)** transport is **untested on-road** (unit-tested only)—use at your own risk.

## Enable and run

A-ICBM is an **opt-in alpha feature** — **use at your own risk** (completely inert—no tmux
session, no log files, and no `/dev/ttyACM0` access—unless `AicbmEnabled=1`).

1. For the recommended Hardware transport (needed on the 2025 Maverick), wire the isolated `slcan` adapter (see
   **Transports & Hardware**) and plug it in. Software (Panda) needs no hardware mod
   but is untested on-road.
2. Pick the vehicle, then turn on **sunnylink → Cruise → `[BluePilot] Advanced ICBM (A-ICBM) (Alpha)`**.
3. Turn on **Smart Cruise Control → Vision** for curve slowdowns (see **Params required** above). In
   **`[BluePilot] A-ICBM Settings`**, choose **Button Transport** (**Hardware (USB CAN)** by default; to unlock
   and test **Software (Panda)** without a hardware mod, first enable **Developer → Show Advanced Controls**), and
   reboot once.
4. At boot `launch_openpilot.sh` calls `bluepilot/aicbm/aicbm_autostart.sh`, which starts the supervisor in tmux session
   `aicbm` and runs:
   ```
   --live-tx --confirm-tx --vtsc --mtsc --lead-prebrake --antisurge --auto-resume --saved-restore --dynamic-gap --dashcam-lock --status-interval-s 5
   ```
   In default **Hardware (USB CAN)** mode it waits cleanly for `/dev/ttyACM*`; in **Software (Panda)** mode (only when
   `ShowAdvancedControls=1`) it launches directly over the panda bridge; and it restarts the daemon if it exits. To run
   only the listen-only smoke test first, leave `AicbmEnabled` off (or `touch /data/aicbm_autostart.disabled`).

```bash
# off switch (checked at boot and before every restart)
touch /data/aicbm_autostart.disabled
# enable enhanced --debug logging on next daemon start (remove file to turn off)
touch /data/aicbm.debug
# optional extra CLI flags appended on daemon start (e.g. --live-state / --control)
# /data/aicbm.extra_flags
# stop / restart supervisor (reboot re-arms if opted in and .disabled does not exist)
tmux kill-session -t aicbm
bash /data/openpilot/bluepilot/aicbm/aicbm_autostart.sh

# logs
#   /data/aicbm_live.log  /data/aicbm_live.jsonl  /data/aicbm_supervisor.log
#   /data/aicbm_logs/   (previous runs, last 30 kept)

# listen-only smoke test with enhanced logging, zero TX possible (stop supervisor first):
touch /data/aicbm_autostart.disabled
tmux kill-session -t aicbm
/usr/local/venv/bin/python /data/openpilot/bluepilot/aicbm/aicbm_daemon.py --dry-run --debug --seconds 30
```

`--live-state PATH` writes what the daemon is doing as JSON, 4 times a second, for a side display. One field comes
straight from the truck: `light`, its ambient light sensor (`0x3B3` `Litval`: 5 day, 4 to 1 twilight, 0 night, `null` when
not heard for 10 s). It is sent as read: it drops for 1 to 2 s under an overpass, and can say 4 for the first 12 s after a
start at night. Nothing in the daemon acts on it.

Host unit tests (no device needed):

```bash
python tools/test_runner.py bluepilot/aicbm
```

## License

Provided as-is, no warranty, for research use on your own vehicle. The surrounding repo is MIT;
treat this file the same way. Ford module programming, airbag wiring, and any change to the ACC
radar or IPMA are out of scope and were never attempted.
