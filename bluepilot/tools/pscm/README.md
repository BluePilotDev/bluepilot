# PSCM study tools

Offline tools for checking how the Ford PSCM responds to BluePilot's LateralMotionControl2 commands,
using recorded rlogs. Nothing here runs on the device.

```bash
# 1. extract per-segment signal arrays (cached in ~/.cache/bp_pscm_v2, one .npz per segment; ~8 min for
#    all 2,700 segments on 30 cores)
python -m bluepilot.tools.pscm.extract /mnt/j/CommaRoutes/c4/*/ /mnt/j/CommaRoutes/3x/*/

# 2. test the PSCM Walkthrough's (Lightning reference firmware) pipeline claims on this car
python -m bluepilot.tools.pscm.check_dynamics [--pattern '0000044*']

# 3. fit the PSCM emulator (writes mache_pscm_params.json, ~4 min) and check it on held-out routes
python -m bluepilot.tools.pscm.fit
python -m bluepilot.tools.pscm.validate --out /tmp/pscm_validation   # metrics JSON + PNG plots

# 4. closed loop: run the real angle-mode code (+ ford.h) against the emulator on recorded routes,
#    then compare variants route by route
python -m bluepilot.tools.pscm.harness ROUTE_DIR... --out /tmp/h_base --ref HEAD
python -m bluepilot.tools.pscm.harness ROUTE_DIR... --out /tmp/h_new            # working tree
python -m bluepilot.tools.pscm.harness ROUTE_DIR... --out /tmp/h_x \
    --patch "lateral_angle_ext._LEADLAG_TAU_S=(0.5, 1.0)" --set enable_lane_positioning_ang=1
python -m bluepilot.tools.pscm.score --paired /tmp/h_base /tmp/h_new /tmp/h_x

# 5. a new road test: grab table + per-grab sheets (plan/car/wire curvature, flags, qcamera frames)
python -m bluepilot.tools.pscm.review /mnt/j/CommaRoutes/c4/<branch>(<commit>)_<route>/ --sheets /tmp/sheets

# 6. mode-0 behaviour (release_tau), fitted on stall/hand-off pulses -- fit.py's windows exclude mode 0
python -m bluepilot.tools.pscm.fit_mode0 [--write]

# 7. the commaCarSegments Ford fleet (stock curvature mode, CAN-only rlogs)
python -m bluepilot.tools.pscm.extract_fleet /mnt/j/CommaRoutes/Ford
python -m bluepilot.tools.pscm.fleet --params-dir bluepilot/tools/pscm/fleet_params
```

`route.Route` loads an extracted route as named columns; see `extract.COLS` for the list and the
sign convention (wire values are negated back to the controller's internal sign).

## Emulator (2026-09-28)

`emulator.py` is a grey-box model of the Mach-E PSCM plus the car, driven by what we put on the wire
(LatCtl_D2_Rq, LatCtlPath_An_Actl) and returning `carState.steeringAngleDeg` / `carState.yawRate`.
The stage order comes from the PSCM Walkthrough; every number is fitted to this car
(`mache_pscm_params.json`), because the Lightning constants don't hold here:

```
wire C1 -> 60 ms delay -> held C1, slewed at 0.10 rad/s -> feedforward F(v)*N(v)*C1
        -> minus a leaky droop state (share c(v), 0.2-0.5 s below 20 m/s, ~none above 27 m/s)
        -> + offset + bank term = target -> angle servo (Lightning P/rate schedule x fitted scale)
        -> steering angle -> single-track car model (steady state pinned to the measured
           understeer, SR 15.7) -> 50 ms yaw sensor lag -> yaw rate
```

It is batch-vectorised (one instance steps thousands of windows), and `step(driver_angle=...)`
replays hands-on stretches from the log so emulation resumes from the logged state on release.

**Data:** 1,282 hands-free engaged minutes, all angle mode. Fitted on 1,673 23-s windows. Tested on
443 windows from 35 routes it never saw: 0000041b (highway), 438-450, and the other dongle's
mode-2 drives 1a7-1af. Curvature mode (C2) has ~2 min of data and is **not modelled**.

| held-out routes | emulator | FIR, best linear black box | static 0.8x gain |
|---|---|---|---|
| steering angle rms / R² | 0.60 deg / 0.960 | 0.59 deg / 0.961 | 0.87 deg / 0.924 |
| steering angle R², dynamics only (2 s trend removed) | **0.79** | 0.74 | 0.58 |
| yaw rate rms / R², fully free-running | 0.19 deg/s / 0.967 | - | - |
| yaw rate R², dynamics only | 0.62 | - | - |
| after the driver lets go, first 5 s | 2.0 deg / 0.47 deg/s | - | - |

R² by speed band is flat (0.96-0.97 from 5 to 40 m/s). Step response: ~1.0 at 0.5 s drooping to
0.77-0.85 below 25 m/s; no overshoot, 0.83 at 30 m/s. That matches the FIR measurement above.

**What was tested and rejected:**
- A yaw-feedback droop, where the PSCM integrates yaw error toward a setpoint. It would also have
  explained bank rejection and the post-release bias, but it fitted worse: R² 0.87 vs 0.96, and
  9.0 vs 2.0 deg after release.
- A "hold memory" of the driver's offset after release. Its gain fitted to 0.
- The 0.10 rad/s held-C1 slew independently reproduces the PDF's 0.1 rad/s. But on recorded
  commands it binds only 0.4% of the time (p99 C1 rate 0.08 rad/s), and a refit without it is
  just as good. So it only matters for a controller that commands C1 faster than today's.

**Limits -- read before trusting a result:**
- The servo's rate bound never binds in the data, so it stays at the Lightning values (scale 1.0).
  Anything that commands much faster or larger than recorded driving is extrapolation.
- Post-release behaviour is the weak spot. The model misses a car-specific bias that shows up in
  some releases (mean |yaw offset| 0.17 deg/s, but a few cases like 00000442 t=153 are ~1.7 deg/s).
  It isn't predictable from the pre-release state (corr 0.05). The harness should inject it as a
  disturbance, not expect the emulator to produce it.
- Mode 0 (stall blip, human-turn pause): hands-free, the wheel self-centres with release_tau 0.3 s
  (`fit_mode0.py`, 885 pulses on 138 routes; angle rms 2.84 -> 2.39 deg, held-out 2.96 -> 2.38). The mode
  bit now goes through the same 60 ms transport delay as C1. Until 2026-09-30 release_tau sat at its
  5 s bound (the wheel held its angle), so the harness hid what a pulse costs mid-curve.
- Not modelled: after a pulse fired with a large command (|C1| >~ 0.04 rad), the PSCM sometimes sits
  in LatCtlLim for ~0.5-1 s and barely moves the wheel (000001b1 t=507/910, 000001b2 t=591,
  000001b4 t=762). Too few cases to fit.
- The yaw rate is the weaker output (dynamics R² 0.62), because PSCM and vehicle errors compound.

Since then the emulator gained a small-command boost: small commands are delivered up to 21% more,
fading out by |C1/v| ~0.0013. That matches a direct regression on the logs, 0.85-0.88 vs 0.78. It
takes held-out angle R² to 0.961 (dynamics-only 0.795 vs 0.744 for a per-band FIR), and yaw to 0.966.

## Closed-loop harness (`harness.py`, `score.py`)

The harness replays each route's recorded messages at 100 Hz. carControl, modelV2, lateralDelay,
vehicleParameters, the drive's own Params (initData) and CarParams go in as recorded. It runs the real
`LateralCurvExt` + `LateralAngleExt`, with carcontroller's lateral dispatch and packers, at the car's
own 20 Hz phase. Every frame goes through the compiled `ford.h`, and a blocked 982 frame never reaches
the emulator. The emulator's yaw is written back into Yaw_Data_FD1 (checksum recomputed), so ford.h
judges the emulated car. While the log shows a press, or lateral is off, the emulator is forced onto
the logged state.

- **Parity:** open loop, with the code each route was driven on, 84% of control frames match the
  logged wire exactly and 94% within ±2 frames (p90 difference 0.0006 rad). What remains is
  message-arrival jitter.
- **Disturbance replay** (default): a shadow emulator on the *logged* wire and a shadow car on the
  *logged* angle give the part of each drive the model doesn't explain (road, wind, PSCM quirks).
  That part is added into the loop. With the recorded code the loop reproduces the drive to 0.07
  deg/s yaw and 0.28 deg angle, and its tracking/weave/clip metrics match the real car's. Without it
  (`--ideal`) the car is about 40% too clean.
- **Blind spot:** the planner is replayed, not re-run from the emulated car's position. Planner-loop
  interaction (e.g. weave from higher small-signal gain) is invisible.
- `score.py` metrics: see its docstring. `--paired` gives per-route changes with a bootstrap 90% CI
  and the share of routes improved.

## Fleet test (`fleet.py`)

commaCarSegments, 5,278 Ford segments, stock openpilot, all curvature mode (C2 only). The C2 path
holds its level on every platform, at 1.0-1.2x the nominal curvature, with **no droop**. Your
Mach-E's C1 path peaks at 1.0 and droops to 0.77-0.85. So the droop belongs to the path-angle channel,
which is why angle mode needs command shaping. Per-platform C2 fits, tested on cars they never saw,
beat a static gain: angle R² 0.84-0.92 vs 0.76-0.84. Params are in `fleet_params/`.
