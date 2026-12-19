# UI simulation: the onroad UI on a parked comma

Tools for seeing and timing an onroad UI change without driving: on the device, a logged drive is replayed into the
UI in real time; on a computer, the rendered road is drawn headless for timing and pictures. Written for people and
for coding agents. Agents: read [Pitfalls](#pitfalls) before you start.

| File | Runs on | What it does |
|---|---|---|
| `sim.sh` | device | Stops openpilot, starts the UI alone the way a drive runs it, and replays a drive into it; with `--phone-hotspot`, takes the comma off Wi-Fi as on the road |
| `replay.py` | device | Sends a route's logged messages at real time, with driving scenarios staged over them |
| `scenarios.py` | device | The driving scenarios: each edits the drive's messages for a few seconds |
| `road_video.py` | device | With `--bpview`: the drive's road video as the live road-camera encode, for BP view on the phone |
| `ui_stats.py` | device | fps and CPU ms per frame, from the `uiDebug` message the UI sends each frame |
| `bench_rendered_world.py` | computer | Draws `RenderedWorld` into a buffer: time it, or save a PNG |

**Parked only.** `sim.sh start` stops openpilot. It refuses while `IsOnroad` is set, but check yourself that the car
is off. While it runs, the big CPU cores are kept on and the screen stays lit, so it draws more power than a parked
comma normally does; stop it when you are done.

## What it can show

- **Shows:** everything the UI draws from messages: the rendered road (`BPHideCameraView`), HUD, alerts, lane lines,
  path, leads, badges, and the [driving scenarios](#driving-scenarios) staged over the drive.
- **Doesn't show:** the camera image (no frames are sent, so the camera view stays empty), and anything a process
  would compute live: the replay sends what was logged. `mapAheadBP` is replayed as logged, so map roads show only if
  that drive matched a map road.
- **Scenarios are staged, not driven:** they set the fields the UI reads, not what openpilot would compute. A lead
  that brakes doesn't slow the car; the model's path doesn't react to a cut-in.

## On the device

The tools are in the build at `/data/openpilot/bluepilot/tools/ui_sim/`. On a build without them, copy this folder
to the device (for example to `/data/ui_sim/`) and run it from there.

1. Pick a drive. Routes are in `/data/media/0/realdata`, named `<route>--<segment>`. Pick segments
   where you were engaged, with what you want to look at.
2. Start it (over ssh: `ssh comma@<device ip>`):

   ```bash
   bash /data/openpilot/bluepilot/tools/ui_sim/sim.sh start <route> 2 4 --loop
   ```

   It stages every [driving scenario](#driving-scenarios) in turn. `--scenarios follow,cut_in` picks some,
   `--scenarios none` plays the drive alone.
3. Look at the screen, or time it:

   ```bash
   bash /data/openpilot/bluepilot/tools/ui_sim/sim.sh stats 60
   ```

4. Try a change: copy the changed UI files into `/data/openpilot` (back up the originals first), then
   `sim.sh restart-ui`. The replay keeps going. To change the replay's options or scenarios without restarting the
   UI: `sim.sh restart-replay <route> <first> <last> [options]`.
5. Stop: `sim.sh stop` ends the replay and starts openpilot again.

Logs: `/tmp/uisim_ui.log` and `/tmp/uisim_replay.log`.

On a comma with BluePilot's onroad Wi-Fi policy, every replay keeps Wi-Fi power save off, even without
`--bpview` or a connected phone. The replay takes over from `hardwared` while openpilot is stopped. It repeats
the setting every two seconds in case the network changes and restores power save when the replay exits.
Check `/tmp/uisim_replay.log` for the Wi-Fi status. No separate process or network profile change is needed.

### BP view on the Companion phone

`--bpview` plays the drive to the phone as well, so the app's BP view (Device, Live view, Live source: BP view) can be
tried parked:

```bash
bash /data/openpilot/bluepilot/tools/ui_sim/sim.sh start <route> 2 4 --bpview --loop
```

- **Video:** the replay sends each segment's `qcamera.ts` as the road-camera encode (`qNarrowRoadEncodeData`, the
  526 x 330 H.264 stream the Companion streams while driving), one frame per logged `qNarrowRoadEncodeIdx` entry,
  with its flags (`road_video.py`).
- **Sync:** the frames' timestamps move onto this boot's clock, and `modelV2.timestampEof` moves with them. The data
  channel then keys each message to its own video frame, as on a drive.
- **Drive link:** the replay turns `IsOffroad` off while it runs. That param is how the Companion decides it is
  driving, so it offers the phone the driving link and the road camera. The replay puts `IsOffroad` back when it ends,
  and `sim.sh stop` puts it back too.
- **Needs:**
  - a build with BP view's data channel (`bluepilot/system/bluetooth/onroad_frame.py`);
  - Live preview and road-camera preview on in the Companion settings;
  - the phone on the comma's Wi-Fi network or its hotspot.
- **Doesn't do:** a segment without `qcamera.ts` plays with no picture. The phone shows "Video only" until data
  flows, and the data stops when the replay does.

### The phone's hotspot, as on the road

In the car the comma has no Wi-Fi of its own: the phone shares its hotspot (Device > Phone hotspot in the Companion).
The comma joins it by itself while it sees it in the drive's first 5 minutes, and whenever BP view asks. `--phone-hotspot`
reproduces that parked: 5 s after the start, the comma leaves Wi-Fi and doesn't join any saved network on
NetworkManager's own. Only those joins bring it onto the phone's hotspot. The replay's drive start opens the 5 minutes,
so a hotspot already on is joined again within seconds of the comma leaving Wi-Fi.

```bash
bash /data/openpilot/bluepilot/tools/ui_sim/sim.sh start <route> 2 4 --bpview --loop --phone-hotspot
```

- **Needs:** `--bpview`, and a phone hotspot saved on the comma (Device > Phone hotspot, parked). `sim.sh` refuses
  without them.
- **Your ssh session drops** when the comma leaves Wi-Fi. To get back in: join the Mac to the phone's hotspot too and
  ssh to the comma's address there (172.20.10.x), or wait for Wi-Fi to come back.
- **Wi-Fi comes back** after 15 minutes (`--phone-hotspot=<minutes>`, 1 to 120), on `sim.sh stop`, or on a reboot:
  NetworkManager doesn't keep the setting. Then the comma rejoins a saved network as usual.
- **The phone:** turn Personal Hotspot on and keep its settings page open. In Companion, Device > Phone hotspot > Try
  it parked makes the app act as if wireless CarPlay were connected, so it never offers the comma's own hotspot. That
  switch turns itself off after an hour.
- **What happened:** each step is in `/data/bluepilot-bluetooth/companion-link.log` on the comma (also in the app's
  Logs), with this script's lines marked `simulation:`, and in the Phone hotspot screen's attempt list on the phone.
- **Doesn't show:** whether the phone keeps its hotspot up while wireless CarPlay is using its Wi-Fi radio. Only a
  drive shows that.

### Trying local changes on the device

Copy only files whose base matches the device's build, or the UI mixes two versions. The device's build is in the
UI's log context (`"commit"` in `/data/log/swaglog.*`) and in each route's `initData.gitCommit`. Then:

```bash
git diff --stat <device commit> HEAD -- <the files you changed>   # empty: they drop in cleanly
```

Back up each original before overwriting it (`/data/bp_ui_backup/` is a good place), and keep a note of what you
copied. Restoring is copying the backups back, then `sim.sh restart-ui` or `sim.sh stop`.

## Driving scenarios

`scenarios.py` stages situations the drive may not have had, one after another, with 3 s of the drive as logged
between them, by editing the messages the replay sends. `replay.py --list` lists them:

| Scenario | What the UI gets |
|---|---|
| `lane_change_left`, `lane_change_right` | Blinker, waiting, moving over a lane (the lines and road edges move, the path bends into the new lane), finishing; openpilot's alerts for each |
| `lane_change_blocked` | Left blinker with a car in the left blind spot; the blocked alert |
| `blind_spots` | A car in the right blind spot, then the left |
| `follow` | A lead easing closer and back, radar first, then vision only |
| `hard_brake` | The lead brakes hard, the gap closes to 6 m; forward collision warning |
| `cut_in` | A car beside, ahead, moves into the lane close in front |
| `stop_and_go` | Slowing behind a lead to a stop, waiting, pulling away |
| `curves` | An S bend of 150 m radius; the steering limit alert at its tightest |
| `speeds` | The set speed steps up; the speed limit changes from 45 to 55 mph (the sign shows if its setting is on) |
| `gas_override`, `steer_override` | The driver presses the gas, or steers |
| `disengage` | The brake disengages openpilot; engaged again 5 s later |
| `distracted` | The three driver distraction alerts, in turn |
| `take_control` | Steering assist unavailable: the full-screen take control alert, then disengaged |
| `faded_lines` | The model loses confidence in the lane lines and they fade |

- The alerts come from openpilot's events table (`openpilot/selfdrive/selfdrived/events.py`), so their text and style
  match a drive.
- The drive is shown engaged throughout, as the scenarios assume; `--as-logged` shows its engagement as logged.
- While no alert is up, a small alert names the running scenario; `--no-label` turns it off. The replay's log names
  each one as it starts.
- To add one, write a function that edits an `Edit` (the service name, its message, the s into the scenario) and add a
  `Scenario` to `SCENARIOS`. Frames: in `modelV2`, y is right; in `radarState`, `yRel` is left.

## On a computer

From the repo root, in its venv:

```bash
python bluepilot/tools/ui_sim/bench_rendered_world.py time --scenery
python bluepilot/tools/ui_sim/bench_rendered_world.py png --lane-change starting --progress 1.5 --out lc.png
```

Before and after a change to `rendered_world.py`, the same scene:

```bash
git show HEAD:openpilot/selfdrive/ui/bp/onroad/rendered_world.py > /tmp/rw_head.py
RW_FILE=/tmp/rw_head.py python bluepilot/tools/ui_sim/bench_rendered_world.py time
python bluepilot/tools/ui_sim/bench_rendered_world.py time
```

A computer is several times faster than the comma: compare before against after here, and get real numbers from
the device.

## Pitfalls

Each of these cost time once; `sim.sh` handles the first five.

- **Offroad, the big cores are off.** The UI pins itself to core 5 (`openpilot/selfdrive/ui/ui.py`). Offroad,
  cores 4 to 7 are offline, the pin fails silently and the UI runs on core 0 at a third of its speed (5 to 7 fps).
  `sim.sh` does what `hardwared` does at ignition: `HARDWARE.set_power_save(False)`.
- **An ssh session is in the background CPU group,** which has only some of the cores. The UI is started through
  `/usr/comma/run_in_app_group.sh`, as `comma.service` starts openpilot.
- **Don't replay what the UI publishes.** A second publisher of `uiDebug` (or `userBookmark`, `bookmarkButton`)
  crashes the UI with `MultiplePublishersError`. `replay.py` skips them.
- **`pkill -f` matches its own shell.** Unanchored, `pkill -f "...selfdrive.ui.ui"` also matches the
  `bash -c` that ssh runs it in, and kills your ssh session (exit 255). Anchor the pattern on the binary.
- **openpilot must be stopped.** Its processes publish `deviceState`, `pandaStates` and others too, and the UI goes
  offroad whenever theirs arrive.
- **Replay rlogs, not qlogs.** qlogs have no `modelV2` at all and a tenth of `carState` and `selfdriveState`
  (`openpilot/cereal/services.py`), so the road isn't drawn.
- **A UI that was already running keeps its old code.** Python loaded the files at start: copy, then restart it.
- **`FPS dropped below 20` in the UI's log** is printed at most every 5 s and only below 18 fps: use `ui_stats.py`
  for numbers.

## Reference numbers

comma 3X, rendered view with scenery and map roads on, route replayed, 60 s each (December 2026):

| | fps | CPU ms per frame, median |
|---|---|---|
| Before the batched drawing of the rendered road | 14.9 | 50.1 |
| After it | 19.5 | 39.4 |

The UI's budget at 20 fps is 50 ms a frame.
