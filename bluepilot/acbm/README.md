# BluePilot Adaptive Cruise Button Management (ACBM) (Beta) — 2025 Ford Maverick

Adaptive Cruise Button Management (ACBM) for BluePilot `bp-7.1-tron` (**Beta — only tested on a 2025 Ford Maverick**).
The truck ships ACC with no curve slow-down and no automated follow-distance change. This daemon adds both plus lead
pre-braking, anti-surge, standstill auto-resume, saved-speed restore, and Auto Speed without touching Ford longitudinal
CAN or panda firmware: it presses the steering column's own cruise buttons on the HS2 CAN bus, so stock Ford ACC and AEB
stay 100% in control of the throttle and brakes.

**Beta safety notice:** ACBM is strictly **opt-in** (`AcbmEnabled` defaults to `0`) and has only been tested on a
2025 Ford Maverick XLT Hybrid with an HS2 CAN slcan adapter. It transmits frames on a safety-relevant bus—read this
whole page before enabling it live. Stock Ford ACC and AEB stay 100% in control of throttle and brakes, and any
physical steering-wheel button press wins immediately.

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
| Dynamic follow gap | `--dynamic-gap` / `--no-dynamic-gap` (default: off) | cycles `Gap` from 3 speed bands (`--gap-band-edges` `35,55`, `--gap-band-bars` `1,2,2`) + rain wiper `+1` bar + highway same-speed close cut-in drop to Bar 1; no presses below 15 mph |
| Dashcam lock | `--dashcam-lock` / `--no-dashcam-lock` (default: on) | polls BluePilot's `OpenpilotEnabledToggle` switch once/s; sends nothing while off (changes apply only with cruise off or at standstill) |
| Enhanced logging | `--debug` / `--no-debug` (default: off) | logs state transitions, cluster ACK deltas, physical RX buttons, dynamic-gap state changes, and pre-brake candidate probes |

## Hardware (2025 Maverick TRON)

The HS2 CAN `slcan` tap below was required on the **2025 Ford Maverick (TRON)** because its `0x083` steering-column
button bus is not available for panda TX. **Vehicles where stock sunnypilot ICBM already works over panda may not need
any hardware mod** once ACBM's decision layer is wired to the native panda/stock-ICBM button transport; this initial
Beta implementation ships the `slcan` transport validated on the 2025 Maverick.

* Tap **SCCM `C226A` pins 5/6** (`VDB25 GN-OG` / `VDB26 GY-BU`) — HS2 CAN, 500 kbps. Back-probe or
  Posi-Tap; the connector sits behind the lower steering-column shroud and contains no airbag wiring.
* Any **isolated `slcan` USB-CAN adapter** (CANable 2.0 class) with the 120 Ω terminator switch OFF.
* On AGNOS 19.9 the adapter enumerates as `/dev/ttyACM0` via `cdc_acm`; the `comma` user is in
  `dialout`, so no `sudo` is needed.
* `0x083` `Steering_Data_FD1` is received at a stable 10.0 Hz — the daemon phase-locks its
  transmissions to that cadence.

## Params required

The planners only publish a target speed when these are enabled. On a comma four (mici UI) they are toggles in
**Settings → BluePilot → long. tuning**; enable **Intelligent Cruise Button Management (ICBM)** first, then
**Smart Cruise Control - Vision** (and **Smart Cruise Control - Map** if using `--mtsc`):

| param | value | why |
|---|---|---|
| `IntelligentCruiseButtonManagement` | `1` | enables the in-tree ICBM gate (also sets `pcmCruiseSpeed = False`) |
| `SmartCruiseControlVision` | `1` | camera/VTSC curve targets |
| `SmartCruiseControlMap` | `1` | optional map-based curve targets (only used with `--mtsc`) |

Also set these once after a fresh install:

* **Vehicle:** **Settings → BluePilot → vehicle → select vehicle → Ford → Ford Maverick 2025-26** (writes `CarPlatformBundle`).
* **Auto updates:** **Settings → BluePilot → disable auto updates** (`DisableUpdates = true`) keeps the branch pinned.
* **Dashcam lock:** **Settings → Toggles → enable sunnypilot** (`OpenpilotEnabledToggle`, on by default) must stay on;
  while it is off the daemon sends nothing.

### Adaptive Cruise Button Management (ACBM) settings in sunnylink

When `IntelligentCruiseButtonManagement` is enabled, sunnylink's **Cruise** page reveals a collapsed
**`[BluePilot] Adaptive Cruise Button Management (ACBM) (Beta)`** sub-panel (hidden for non-ICBM users) backed by
`PERSISTENT | BACKUP` params in `openpilot/common/params_keys.h`:

| sunnylink Cruise | ACBM Sub-Panel |
|---|---|
| <img src="docs/sunnylink_cruise.jpg" alt="sunnylink Cruise page showing ACBM sub-panel" width="280" /> | <img src="docs/sunnylink_acbm_panel.jpg" alt="sunnylink ACBM Beta settings sub-panel" width="280" /> |

| param | default | controls |
|---|---|---|
| `AcbmEnabled` | `0` | opt-in master ACBM enable (live quiet lock when `0`; reboot after first enable) |
| `AcbmLeadPrebrake` | `1` | lead pre-braking (`--lead-prebrake`) |
| `AcbmPrebrakeFeel` | `1` | pre-brake preset: `0` Gentle, `1` Balanced, `2` Early |
| `AcbmAntiSurge` | `1` | anti-surge (`--antisurge`) |
| `AcbmAntiSurgePace` | `1` | anti-surge recovery pace: `0` Gentle, `1` Normal, `2` Brisk |
| `AcbmDynamicGap` | `1` | dynamic follow gap (`--dynamic-gap`) |
| `AcbmGapProfile` | `0` | follow-gap bars preset: `0` Close (1/2/2), `1` Balanced (1/2/3), `2` Relaxed (2/3/4) |
| `AcbmVisionCurve` | `1` | vision curve slow-down (`--vtsc`) |
| `AcbmMapCurve` | `0` | map curve slow-down (`--mtsc`) |
| `AcbmAutoResume` | `1` | standstill auto-resume (`--auto-resume`) |
| `AcbmSavedRestore` | `1` | saved-speed restore after brake (`--saved-restore`) |
| `AcbmAutospeed` | `0` | Auto Speed (`--autospeed`) |
| `AcbmAutospeedOffset` | `5` | Auto Speed speed-limit offset (`-5`..`+15 mph`) |
| `AcbmDebug` | `0` | enhanced debug logging (`--debug`) |

The daemon reads `/data/params/d/Acbm*` (`--params-dir`) at startup and polls at 1 Hz using the same safety gates
(turning OFF applies immediately; turning ON applies with cruise off or at standstill, except Auto Speed ON). Feature
toggles and speed-limit offset changes sent via `--control` (companion side screen) persist back to these params so
sunnylink and companion stay in sync; `paused` and `cruise_mph` remain strictly ephemeral. Optional deep-tuning numeric
overrides can be placed in `/data/acbm_tuning.json` (`--tuning-file`), validated against safe bounds on startup. Note
that `/data/params/d` persistence requires the branch's updated `params_keys.h` C++ build (`Params::clearAll` removes
unregistered keys), and standalone manual CLI runs without `acbm_autostart.sh` start with optional features off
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
2. Curve slowdowns are capped to a 30% drop of the saved speed, so noise cannot command 15 mph.
3. A curve entry must exceed a minimum drop (2 mph), persist (0.15 s), and tolerate a short flicker gap (0.25 s);
   a debounced downward ratchet (0.5 s) keeps one speed through the bend.
4. Recovery is blocked while lateral acceleration is above `0.75 m/s²`, at standstill, and for 3 s after
   the daemon's last `Set−` (the anti-surge ramp is exempt: its own rate limit meters the climb). When `--lead-prebrake` is enabled, recovery is also held while a lead is limiting
   or closing inside 30 s TTC (pre-braking starts at 22 s, so the two never meet), for 3 s after the last
   closing-lead reading inside 30 s TTC, and capped at a closing lead's speed + 3 mph. None of this ever
   delays a `Set−`. The pre-brake target itself is rate-limited: it starts one press below the saved speed
   and falls at most `lead_prebrake_max_drop_mph_s` (2.5 mph/s) scaled by `max(1, a_req / a_req_thresh)`,
   so a gentle closure trims and a hard one (`a_req` ≥ 1.9) still falls at the 5 mph/s press pace.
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
* Not validated on any vehicle other than a 2025 Maverick XLT Hybrid. Currently transmits only via the HS2 `slcan`
  transport (required on the 2025 Maverick TRON); vehicles where stock ICBM already works over panda would only need a
  native button-transport adapter to use the same ACBM decision pipeline without extra hardware.

## Enable and run

ACBM is shipped as an **opt-in beta feature** on `bp-7.1-tron` (completely inert—no tmux session, no log files, and no
`/dev/ttyACM0` access—unless both `IntelligentCruiseButtonManagement=1` and `AcbmEnabled=1`).

1. Wire the isolated `slcan` adapter (see **Hardware**) and plug it in.
2. Pick the vehicle and enable `IntelligentCruiseButtonManagement` (and `SmartCruiseControlVision` for VTSC) in
   **sunnylink → Cruise** (see **Params required** above).
3. Open **sunnylink → Cruise → `[BluePilot] Adaptive Cruise Button Management (ACBM) (Beta)`** and turn on
   **`[BluePilot] Enable ACBM (Beta)`**, then reboot once.
4. At boot `launch_openpilot.sh` calls `bluepilot/acbm/acbm_autostart.sh`, which starts the supervisor in tmux session
   `acbm` and runs:
   ```
   --live-tx --confirm-tx --vtsc --no-mtsc --lead-prebrake --antisurge --auto-resume --saved-restore --dynamic-gap --dashcam-lock --status-interval-s 5
   ```
   It waits for `/dev/ttyACM0` and restarts the daemon if it exits. To run only the listen-only smoke test first, leave
   `AcbmEnabled` off (or `touch /data/acbm_autostart.disabled`).

```bash
# off switch (checked at boot and before every restart)
touch /data/acbm_autostart.disabled
# enable enhanced --debug logging on next daemon start (remove file to turn off)
touch /data/acbm.debug
# optional extra CLI flags appended on daemon start (e.g. --live-state / --control)
# /data/acbm.extra_flags
# stop / restart supervisor (reboot re-arms if opted in and .disabled does not exist)
tmux kill-session -t acbm
bash /data/openpilot/bluepilot/acbm/acbm_autostart.sh

# logs
#   /data/acbm_live.log  /data/acbm_live.jsonl  /data/acbm_supervisor.log
#   /data/acbm_logs/   (previous runs, last 30 kept)

# listen-only smoke test with enhanced logging, zero TX possible (stop supervisor first):
touch /data/acbm_autostart.disabled
tmux kill-session -t acbm
/usr/local/venv/bin/python /data/openpilot/bluepilot/acbm/acbm_daemon.py --dry-run --debug --seconds 30
```

`--live-state PATH` writes what the daemon is doing as JSON, 4 times a second, for a side display. One field comes
straight from the truck: `light`, its ambient light sensor (`0x3B3` `Litval`: 5 day, 4 to 1 twilight, 0 night, `null` when
not heard for 10 s). It is sent as read: it drops for 1 to 2 s under an overpass, and can say 4 for the first 12 s after a
start at night. Nothing in the daemon acts on it.

Host unit tests (no device needed):

```bash
python3 -m unittest bluepilot/acbm/tests/test_acbm_daemon.py -v
```

## License

Provided as-is, no warranty, for research use on your own vehicle. The surrounding repo is MIT;
treat this file the same way. Ford module programming, airbag wiring, and any change to the ACC
radar or IPMA are out of scope and were never attempted.
