# BluePilot Advanced ICBM (A-ICBM) (Alpha) — Ford Stock ACC

A-ICBM is `aicbm` in the code, params and logs.

Advanced ICBM for BluePilot 8 (**Alpha — use at your own risk; road-tested on a 2025 Ford Maverick with USB CAN; one
low-speed drive on a Super Duty without it**).
Stock Ford ACC ships with no curve slow-down and no automated follow-distance change. This daemon adds both plus lead
pre-braking, anti-surge, standstill auto-resume, saved-speed restore, and Auto Speed without touching Ford longitudinal
CAN or panda firmware: it presses the steering column's own cruise buttons, so stock Ford ACC and AEB stay 100% in
control of the throttle and brakes.

**Alpha safety notice — use at your own risk:** A-ICBM is strictly **opt-in** (`AicbmEnabled` defaults to `0`). The
**Hardware (USB CAN / `slcan`)** path has been road-tested on a 2025 Ford Maverick XLT Hybrid. The **Software (Panda)**
path has **one drive below 35 mph, on a TRON F-Series Super Duty**. It transmits frames on a safety-relevant bus—read this whole
page before enabling it live. Stock Ford ACC and AEB stay 100% in control of throttle and brakes, and any physical
steering-wheel button press wins immediately.

## What it does

Every driving feature has its own `--<feature>` / `--no-<feature>` CLI toggle:

| feature | CLI flag | mechanism |
|---|---|---|
| Vision curve slow-down (VTSC) | `--vtsc` / `--no-vtsc` (default: on) | reads `longitudinalPlanSP.smartCruiseControl.vision.vTarget`, converts a target below the saved set speed into `Set−` clicks |
| Map curve slow-down (MTSC) | `--mtsc` / `--no-mtsc` (default: off) | reads `longitudinalPlanSP.smartCruiseControl.map.vTarget` through the same curve pipeline |
| Lead pre-braking | `--lead-prebrake` / `--no-lead-prebrake` (default: off) | `radarState.leadOne` closing-rate + 22 s TTC gate → early `Set−` steps whose target glides down (≤ 2.5 mph/s at the threshold, faster with higher `a_req`), plus 30 s TTC recovery hold, 3 s dwell, and closing-lead recovery cap. Fades out with speed: above 35 mph only for a car going less than half our speed, and less far below our own speed the faster we go (`lead_prebrake_fade`). Off from 55 mph up (`lead_prebrake_max_v_mph`): stock ACC has the lead there |
| Anti-surge | `--antisurge` / `--no-antisurge` (default: off) | on turn-signal while moving (v ≥ 30 mph; a blinker at a crawl/stop is a turn, not a lane-change trim) and set speed is ≥ 3.5 mph above current speed, lead or no lead; or after a slower limiting lead clears: drops set speed to current speed rounded up to the next mph (a cap below v made Ford ACC brake; 69.4 mph -> 70), holds while signaling (tracking down if traffic slows), then ramps back to saved: 3 mph/s at ≤ 45 mph, +0.04 mph/s per mph above (4 mph/s at 70, cap 4); Set+ paced at 0.20 s (5 mph/s) so the ramp can run, anti-surge takes the hold latch over and skips the 3 s recovery dwell; the tx reason carries `trg=blinker\|lead_left` |
| Standstill auto-resume | `--auto-resume` / `--no-auto-resume` (default: off) | forwards `carControl.cruiseControl.resume` or lead departure at standstill onto the `Res+` button (`dual_hold`) |
| Saved-speed restore after brake | `--saved-restore` / `--no-saved-restore` (default: off) | if you brake while the daemon has lowered the set speed, a `Res` within 180 s climbs back to your pre-slowdown speed (`Set+` engage still sets current speed) |
| Dynamic follow gap | `--dynamic-gap` / `--no-dynamic-gap` (default: off) | cycles `Gap` from 3 speed bands (`--gap-band-edges` `35,55`, `--gap-band-bars` `1,2,2`) + rain wiper bars (`AicbmGapRain`, default `+1`) + highway same-speed close cut-in drop to Bar 1; no presses below 15 mph |
| Dashcam lock | `--dashcam-lock` / `--no-dashcam-lock` (default: on) | polls BluePilot's `OpenpilotEnabledToggle` switch once/s; sends nothing while off (changes apply only with cruise off or at standstill) |
| Enhanced logging | `--debug` / `--no-debug` (default: off) | logs state transitions, cluster ACK deltas, physical RX buttons, dynamic-gap state changes, and pre-brake candidate probes |

## Transports & Hardware

A-ICBM supports two interchangeable button transports, selectable in sunnylink under **Button Transport** (`AicbmTransport`):

1. **Hardware (USB CAN / `slcan` — road-tested on 2025 Maverick TRON):**
   - `AicbmTransport = 0`; recommended on the 16-byte (TRON) Fords, where BP 8 keeps stock ICBM off. On the **2025 Ford Maverick** the `0x083` steering-column button bus is not available for panda TX.
   - Tap **SCCM `C226A` pins 5/6** (`VDB25 GN-OG` / `VDB26 GY-BU`) — HS2 CAN, 500 kbps. Back-probe or Posi-Tap; the connector sits behind the lower steering-column shroud and contains no airbag wiring.
   - Any **isolated `slcan` USB-CAN adapter** (CANable 2.0 class) with the 120 Ω terminator switch OFF.
   - On AGNOS 19.9 the adapter enumerates as `/dev/ttyACM0` via `cdc_acm`; the `comma` user is in `dialout`, so no `sudo` is needed. AGNOS 20 creates it as `root` only, so the daemon sets `root:dialout` 0660 on it before each start.
   - `0x083` `Steering_Data_FD1` is received at a stable 10.0 Hz — the daemon phase-locks its transmissions to that cadence.

2. **Software (Panda) Transport (`AicbmTransport = 1`, default, zero hardware mod — one low-speed drive on one truck):**
   - For single-internal-panda Fords on stock ACC, with no hardware mod. Most likely to work where stock ICBM is available.
   - It can be tried on the TRON Fords too, where BP 8 keeps stock ICBM off because its presses are untried. It worked on a Super Duty. On a 2025 Maverick, cancel presses sent through the panda had no effect, so it may do nothing on other trucks. If the set speed doesn't change, use the adapter. Stock ICBM itself stays off there.
   - Drains non-conflated `can` `0x083` (`Steering_Data_FD1`) RX frames (`src == 0`, never panda TX echo `>= 128`) and sends short-TTL (`<= 140 ms`) button pulses through `bluepilot/aicbm/panda_bridge.py` hooked into `openpilot/selfdrive/car/card.py` on buses `0` + `2` using existing `ford.h` panda safety rules.
   - *Validation status:* **one drive on a TRON F-Series Super Duty, 9 minutes with cruise on, below 35 mph — use at your own risk.** 75 of 85 set-speed presses changed the set speed, and it resumed from a stop once. Not driven above 35 mph, on other TRON models or on Fords that are not TRON.

## Params required

The planners only publish a target speed when these are enabled. Turning on A-ICBM in sunnylink's **Cruise** page
turns on **Smart Cruise Control → Vision** too; turn on **Map** yourself if you want map curves:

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
the other is on. If both are on anyway (a restored backup), A-ICBM stays on and ICBM is turned off. With A-ICBM on, `card.py`
also drops any stock ICBM press until the next car start, so ICBM can't take over in the middle of a drive: if A-ICBM stops, the
set speed stays where it is. Speed Limit Assist's Assist mode and custom speed intervals need ICBM, so they are off with A-ICBM.
`pcmCruiseSpeed` is left alone. In Software (Panda) mode A-ICBM sends no presses for 2 s after a driver button press or brake.

### A-ICBM settings in sunnylink

On a Ford with stock ACC, sunnylink's **Cruise** page shows **`[BluePilot] Advanced ICBM (A-ICBM) (Alpha)`**. Turning it on
reveals the **`[BluePilot] A-ICBM Settings`** sub-panel, backed by `PERSISTENT | BACKUP` params in
`openpilot/common/params_keys.h`:

| sunnylink Cruise | A-ICBM Sub-Panel |
|---|---|
| <img src="docs/sunnylink_cruise.jpg" alt="sunnylink Cruise page showing A-ICBM sub-panel" width="280" /> | <img src="docs/sunnylink_aicbm_panel.jpg" alt="sunnylink A-ICBM Alpha settings sub-panel" width="280" /> |

| param | default | controls |
|---|---|---|
| `AicbmEnabled` | `0` | opt-in master A-ICBM enable (nothing is sent when `0`) |
| `AicbmTransport` | `1` | button transport: `0` Hardware (USB CAN), `1` Software (Panda — one low-speed drive) |
| `AicbmLeadPrebrake` | `1` | lead pre-braking (`--lead-prebrake`) |
| `AicbmPrebrakeFeel` | `1` | "How Early to Slow" for a car ahead: `0` Late, `1` Medium, `2` Early |
| `AicbmCurveFeel` | `0` | "Slow for Curves", how much to slow for a Vision curve: `0` A little (a bend 80% as sharp as predicted), `1` Medium (the curve speed), `2` A lot (sunnypilot's published target, up to 9 mph lower) |
| `AicbmAntiSurge` | `1` | anti-surge (`--antisurge`) |
| `AicbmDynamicGap` | `1` | dynamic follow gap (`--dynamic-gap`) |
| `AicbmGapProfile` | `0` | follow-gap bars preset: `0` Close (1/2/2), `1` Medium (1/2/3), `2` Far (2/3/4), `3` Custom |
| `AicbmGapCity` / `AicbmGapSuburban` / `AicbmGapHighway` | `1` / `2` / `2` | bars (`1`..`4`) per speed band, used only by the Custom gap profile |
| `AicbmGapRain` | `1` | bars added while the wipers run, capped at 4: `0` Off, `1` +1, `2` +2, `3` always 4 (the wet cut-in guard stays on at `0`) |
| `AicbmAutoResume` | `1` | standstill auto-resume (`--auto-resume`) |
| `AicbmSavedRestore` | `1` | saved-speed restore after brake (`--saved-restore`) |
| `AicbmAutospeed` | `0` | Auto Speed (`--autospeed`) |
| `AicbmAutospeedModel` | `0` | with Auto Speed: also slow for the model's predicted stops and slower road (`--autospeed-model`); off = posted limit + offset only |
| `AicbmAutospeedOffsetMode` | `0` | "Speed Over the Limit": `0` Same Everywhere, `1` Streets and Highways |
| `AicbmAutospeedOffset` | `0` | offset on every road, mode `0` (`-5`..`+15 mph`) |
| `AicbmAutospeedOffsetStreet` / `AicbmAutospeedOffsetHighway` | `0` / `0` | mode `1`: offset for posted limits below 55 mph / 55 mph and up (`-5`..`+15 mph`) |
| `AicbmDebug` | `0` | enhanced debug logging (`--debug`) |

Vision and Map curve slow-downs are controlled directly by sunnypilot's **Cruise → Smart Cruise Control → Vision** (`SmartCruiseControlVision`) and **Map** (`SmartCruiseControlMap`) toggles—no duplicate A-ICBM curve switches are needed.
Turning A-ICBM on turns Vision on too (`AicbmWasOn` remembers that it did). Turn Vision off after that and it stays off.

The daemon reads these through `Params` when it starts and once a second after that (turning OFF applies immediately;
turning ON applies with cruise off or at standstill, except Auto Speed ON). Optional deep-tuning numeric
overrides can be placed in `/data/aicbm_tuning.json` (`--tuning-file`), validated against safe bounds on startup.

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
   Above `lead_prebrake_moving_max_v_mph` (35) a car going more than half our speed is left to stock ACC. For a slower
   or stopped one, and below 35, `lead_prebrake_fade` limits how far below our own speed the set speed may go and how fast
   it gets there: 0 at 50 mph, 1 at 45, 2 at 40, 4 at 35, 7 at 30, 10 at 25, and no such limit below 25.
   From `lead_prebrake_max_v_mph` (55) up none of the lead rules apply: no pre-braking, no TTC hold and no cap. `a_req` is
   the braking needed to match the lead's speed by the spot where it is now, which asks for far too much at highway speed,
   and it did so with every driving model tried.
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

## Where things are

| file | what |
|---|---|
| `aicbm_daemon.py` | what manager starts: command line, main loop, waiting for the adapter |
| `runtime.py` | whether it may press at all, and following the settings |
| `scheduler.py` | the lowest speed any feature asks for, and single presses toward it |
| `curves.py`, `lead_prebrake.py`, `anti_surge.py`, `auto_speed.py`, `follow_gap.py` | one feature each, with its own state |
| `car_data.py` | cereal and CAN in, one snapshot of the car per loop out |
| `links.py`, `panda_bridge.py` | the USB CAN adapter; the panda, inside `card.py` |
| `config.py`, `availability.py`, `buttons.py`, `run_log.py` | settings and tuning, which cars, the button bits, logs |

## Safety properties

* `--dry-run` is the default: the adapter is put in hardware listen-only mode (`M1+O`), so TX is impossible.
* Live TX requires **both** `--live-tx` and `--confirm-tx`.
* Any physical steering-wheel button on the bus aborts TX immediately.
* Brake or gas pedal, disengagement, or a cluster speed below 15 mph resets state.
* openpilot has to be engaged, not only the truck's cruise. If openpilot drops out and cruise stays on, nothing is sent and
  the saved speed is forgotten, so it doesn't climb back later (a brake press still keeps it for saved-speed restore).
* Nothing is sent on car data marked invalid, or older than 0.5 s (`card` keeps repeating the last car state when CAN stops).
* It only speeds up or resumes on valid radar data newer than 0.25 s. Without it, slowing down still works.
* Pedals, cruise, openpilot and the car data are checked again right before every frame goes out on the USB CAN adapter, and
  before every request in panda mode, where `card.py` then checks the brake, cruise and openpilot itself.
* Only on a Ford that runs its own ACC, read from this car start's `CarParams`. Under openpilot longitudinal, on another
  car, or before the car is known, nothing is sent, whatever `AicbmEnabled` says.
* Standstill resume needs 0.3 s of steady reason to go, and a lead within 30 m or one that was seen that close in this stop.
* One daemon per USB CAN adapter: a second one is refused.
* Dashcam lock (`--dashcam-lock`, default on) obeys BluePilot's **enable sunnypilot** switch (`OpenpilotEnabledToggle`),
  applying changes only with cruise off or at standstill.
* The daemon never touches throttle, brakes, steering, or the panda firmware.

## Known limits

* It can only move the **ACC set speed** (and follow-gap bars). It cannot brake; a real deceleration
  still has to come from stock ACC reacting to a lead vehicle.
* 15 mph floor. Below that the set-speed buttons do nothing useful.
* Requires ACC engaged and a saved set speed; `cruiseState` must be valid.
* Follow-gap changes are visible on the cluster; each press pops the gap menu.
* Road-validated on a 2025 Maverick XLT Hybrid via the **Hardware (USB CAN / `slcan`)** transport. The
  zero-hardware-mod **Software (Panda)** transport has one drive below 35 mph on one Super Duty—use at your own risk.
* Not tried together with Ford's own speed assist features that change the set speed or slow for curves. A set speed change
  A-ICBM didn't make is treated as the driver's.

## Enable and run

A-ICBM is an **opt-in alpha feature** — **use at your own risk** (not running at all unless `AicbmEnabled=1`).

1. Software (Panda), the default, needs no hardware mod but has only been driven on one Super Duty, below 35 mph. For the Hardware transport (needed on the
   2025 Maverick), wire the isolated `slcan` adapter (see **Transports & Hardware**) and plug it in.
2. Pick the vehicle, then turn on **sunnylink → Cruise → `[BluePilot] Advanced ICBM (A-ICBM) (Alpha)`**.
3. **Smart Cruise Control → Vision**, for curve slowdowns, comes on with it. In **`[BluePilot] A-ICBM Settings`**, choose **Button Transport** (**Software (Panda)** by default; **Hardware (USB CAN)**
   if you wired the adapter).
4. BluePilot's manager starts it as `bp_aicbm` with the car and stops it with the car, and starts it again if it dies
   (`openpilot/system/manager/process_config.py`). No reboot is needed. In **Hardware (USB CAN)** mode it waits for
   `/dev/ttyACM*`, also after the adapter was unplugged. Without it openpilot drives as usual: a missing or stopped A-ICBM never
   raises an alert.

* **Off switch:** the A-ICBM toggle. It stops within a second, also while driving. Turned on (or started again after a crash)
  while cruise is on, it waits for cruise off or a standstill first; after an unplugged adapter it goes on right away.
* **Logs:** `/data/aicbm_logs/aicbm.log` and `aicbm.jsonl`, up to 30 MB each. Presses are in the drive's own log too, as
  `aicbm_press` events. The **Enhanced Debug Logging** setting adds detail.

```bash
# listen-only smoke test with enhanced logging, zero TX possible (turn A-ICBM off first):
cd /data/openpilot && /usr/local/venv/bin/python -m bluepilot.aicbm.aicbm_daemon --dry-run --debug --seconds 30
```

Host unit tests (no device needed):

```bash
python tools/test_runner.py bluepilot/aicbm
```

## License

Provided as-is, no warranty, for research use on your own vehicle. The surrounding repo is MIT;
treat this file the same way. Ford module programming, airbag wiring, and any change to the ACC
radar or IPMA are out of scope and were never attempted.
