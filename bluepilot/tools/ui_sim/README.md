# UI simulation: the onroad UI on a parked comma

Tools for seeing and timing an onroad UI change without driving: on the device, a logged drive is replayed into the
UI in real time; on a computer, the rendered road is drawn headless for timing and pictures. Written for people and
for coding agents. Agents: read [Pitfalls](#pitfalls) before you start.

| File | Runs on | What it does |
|---|---|---|
| `sim.sh` | device | Stops openpilot, starts the UI alone the way a drive runs it, and replays a drive into it |
| `replay.py` | device | Sends a route's logged messages at real time, optionally with fake lane changes |
| `ui_stats.py` | device | fps and CPU ms per frame, from the `uiDebug` message the UI sends each frame |
| `bench_rendered_world.py` | computer | Draws `RenderedWorld` into a buffer: time it, or save a PNG |

**Parked only.** `sim.sh start` stops openpilot. It refuses while `IsOnroad` is set, but check yourself that the car
is off. While it runs, the big CPU cores are kept on and the screen stays lit, so it draws more power than a parked
comma normally does; stop it when you are done.

## What it can show

- **Shows:** everything the UI draws from messages: the rendered road (`BPHideCameraView`), HUD, alerts, lane lines,
  path, leads, badges, the lane change animation (with `--lc-period`).
- **Doesn't show:** the camera image (no frames are sent, so the camera view stays empty), and anything a process
  would compute live: the replay sends what was logged. `mapAheadBP` is replayed as logged, so map roads show only if
  that drive matched a map road.
- **Fake lane changes** edit `modelV2.meta` only: the animation plays, but the logged path does not move into the new
  lane, so the car does not move over.

## On the device

The tools are in the build at `/data/openpilot/bluepilot/tools/ui_sim/`. On a build without them, copy this folder
to the device (for example to `/data/ui_sim/`) and run it from there.

1. Pick a drive. Routes are in `/data/media/0/realdata`, named `<route>--<segment>`. Pick segments
   where you were engaged, with what you want to look at.
2. Start it (over ssh: `ssh comma@<device ip>`):

   ```bash
   bash /data/openpilot/bluepilot/tools/ui_sim/sim.sh start <route> 2 4 --loop
   ```

   `--lc-period 15` (the default) fakes a lane change every 15 s, left then right; `--lc-period 0` turns it off.
3. Look at the screen, or time it:

   ```bash
   bash /data/openpilot/bluepilot/tools/ui_sim/sim.sh stats 60
   ```

4. Try a change: copy the changed UI files into `/data/openpilot` (back up the originals first), then
   `sim.sh restart-ui`. The replay keeps going.
5. Stop: `sim.sh stop` ends it and starts openpilot again, which puts power saving back.

Logs: `/tmp/uisim_ui.log` and `/tmp/uisim_replay.log`.

### Trying local changes on the device

Copy only files whose base matches the device's build, or the UI mixes two versions. The device's build is in the
UI's log context (`"commit"` in `/data/log/swaglog.*`) and in each route's `initData.gitCommit`. Then:

```bash
git diff --stat <device commit> HEAD -- <the files you changed>   # empty: they drop in cleanly
```

Back up each original before overwriting it (`/data/bp_ui_backup/` is a good place), and keep a note of what you
copied. Restoring is copying the backups back, then `sim.sh restart-ui` or `sim.sh stop`.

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
