# How BluePilot is put together

A map of BluePilot's own code for someone opening the repo for the first time. The rules for changing it (which repo,
which branch, what CI checks) are in [Contributing](CONTRIBUTING.md); this page explains what is where and why.

## Three layers

BluePilot is openpilot with two layers on top:

```
openpilot    comma's driving software                              (github.com/commaai/openpilot)
sunnypilot   a fork that adds features (MADS, ICBM, speed limits)  (github.com/sunnypilot/sunnypilot)
BluePilot    sunnypilot plus Ford steering, Ford extras and its own UI
```

sunnypilot changes every day and BluePilot takes those changes automatically. That only works while BluePilot's code
stays out of upstream's files, so nearly all of it lives in its own folders, and upstream files carry only small,
marked edits that hand over to BluePilot code. Those edits are called **hooks**, and every upstream file that has one
is listed in `.github/bluepilot-hooks.txt` with its reason.

A hook looks like this, and runs only in a BluePilot build (`is_bluepilot()` in `openpilot/common/bluepilot.py` is
true when the `BPVERSION` file exists at the repo root):

```python
# BluePilot: after the sunnypilot imports, so BluePilot's home layout wins
if is_bluepilot():
  from bluepilot.ui.layouts.home_bp import HomeLayoutBP as HomeLayout
# End BluePilot
```

## Six repos

Not all of BluePilot is in this repo. Ford steering is a library, and Ford car code lives in a fork of opendbc; both
arrive here as git submodules under `opendbc_repo/`. The panda firmware is a fork of sunnypilot's panda, the `panda/`
submodule. JetLink comes from BluePilot's fork of zoompilot/jetlink, the `jetlink_repo/` submodule.

| What | Where |
|---|---|
| Ford steering (lateral control and its safety code) | [BluePilotDev/bluepilot-lateral](https://github.com/BluePilotDev/bluepilot-lateral) |
| Ford car code (CAN messages, speed control, cluster, hybrid data) | [BluePilotDev/opendbc](https://github.com/BluePilotDev/opendbc), branch `bp-full` |
| Panda firmware outside the safety code (the board code, such as how the panda decides ignition) | [BluePilotDev/bluepilot-panda](https://github.com/BluePilotDev/bluepilot-panda), branch `bp-panda` |
| JetLink (runs the big driving model on a computer on the USB-C port) | [BluePilotDev/jetlink](https://github.com/BluePilotDev/jetlink), branch `bp-jetlink` |
| sunnypilot plus Ford steering only, no BluePilot UI | [BluePilotDev/bp-sunnypilot](https://github.com/BluePilotDev/bp-sunnypilot) |
| Everything else: UI, the Companion's device side, settings, sounds, crash reporting | this repo, branch `bp-dev` |

[How code reaches each branch](CONTRIBUTING.md#how-code-reaches-each-branch) shows how upstream changes move through
these repos and which sync job moves each one.

## Where BluePilot's code lives in this repo

| Folder | What it holds |
|---|---|
| `openpilot/selfdrive/ui/bp/` | The driving-screen and settings UI. `onroad/`, `layouts/`, `widgets/` are the comma 3X; `mici/` is the comma four; `lib/` is shared (theme packs, sounds, icon styles). |
| `bluepilot/ui/` | The comma 3X home screen, sidebar and the onroad debug panels. |
| `bluepilot/system/bluetooth/`, `bluepilot/backend/` | The Companion's device side: its Bluetooth service and the drive, media and settings code that service uses. The phone app isn't in this repository. |
| `bluepilot/selfdrive/` | BluePilot logic that runs inside openpilot's processes: the extra log messages, the cluster set speed, blinker pause. |
| `bluepilot/system/` | Crash reporting (`sentry.py`, to glitchtip.bluepilot.dev), the updater wrapper, recording cleanup and Wi-Fi helpers. |
| `bluepilot/backend_switch.py` | Where the device sends drives: comma connect, Konik, or nowhere (offline). |
| `bluepilot/vendor/` | Third-party Python shipped with BluePilot. |
| `bluepilot/assets/` | Images and icons (boot logo, spinner). Theme packs are in `openpilot/selfdrive/assets/bp_themes/`. |
| `bluepilot/tests/`, `openpilot/selfdrive/ui/bp/tests/` | Tests. |

Everything outside these folders is upstream's.

## The UI

The comma 3X and the comma four run different UI code. Upstream's names for them are **tici** (3X) and **mici**
(four), and you will see both in paths and class names.

**Visuals → Show Radar Tracks** (`BPShowRadarTracks`, off by default) marks additional radar returns with
small rings on the 3X camera and rendered roads and the comma four's camera view. Dashboard and Rad Racer
omit the rings. The switch controls the display only. It does not enable a radar reader or change the two
leads that `radard` selects. A ring can represent a roadside object.

`bluepilot/ui/radar_tracks.py` selects up to 24 nearby returns from a valid `radarTracks` scan. Both displays
reject scans more than 250 ms from the model. The optional BP view field `frame.radarTracks` carries pairs
of metres forward and right for live and recorded frames. It stays separate from `leads` so older displays
keep their existing lead markers, path length and warnings.

BP view can request a diagnostic scan on its existing overlay channel with `radar:all`. This read-only
request expires after 1.5 seconds. It never acknowledges a displayed picture or changes the comma screen.
The optional `frame.radarScan` reports all published track positions in metres forward and right, including
selected leads. It uses the same clock and fault checks as the normal overlay. An empty scan is distinct
from missing data. Omit the entire field for malformed scans, more than 1,024 points or coordinates
beyond 1,000 m on either axis. Parked replay can include the same field from the recording. The reader
omits it when the overlay exceeds the frame's share of the 16 MiB segment budget after video.

Each piece of the screen is a class. sunnypilot extends openpilot's class, and BluePilot extends sunnypilot's (or
openpilot's, where sunnypilot has none). BluePilot's classes end in `BP`, sunnypilot's in `SP`:

```
HudRenderer (openpilot)  →  HudRendererSP (sunnypilot)  →  HudRendererBP (BluePilot)
AlertRenderer (openpilot)  →  AlertRendererSP (sunnypilot)  →  AlertRendererBP
AugmentedRoadView (openpilot)                           →  AugmentedRoadViewBP        the driving view
ModelRenderer (openpilot)                               →  ModelRendererBP            the path and lane lines
```

The swap happens in one place per device, where the screen is assembled: `openpilot/selfdrive/ui/layouts/main.py`
(3X) and `openpilot/selfdrive/ui/mici/layouts/main.py` (four). Each imports the BluePilot class under the stock
class's name, as in the hook example above, so the rest of the file doesn't change.

Two things to know before changing a `BP` class:

- **It depends on upstream's internals.** When upstream renames a method or changes a signature, the BluePilot
  override breaks, and only when that screen is drawn. `test_ui_classes.py` and `test_ui_frames.py` in
  `openpilot/selfdrive/ui/bp/tests/` catch much of this, but a real device is the only full check.
- **A change usually needs doing twice**, once for each device, and checking on each.

**Settings.** The comma 3X's BluePilot panel is one file, `openpilot/selfdrive/ui/bp/layouts/settings/bluepilot.py`.
The comma four's is split by section in `openpilot/selfdrive/ui/bp/mici/layouts/settings/` (`lateral_mici.py`,
`visuals_mici.py` and so on). A setting is stored as a **param**, declared in `openpilot/common/params_keys.h`.

## Log messages

openpilot's processes talk to each other with messages defined in `openpilot/cereal/`. BluePilot adds two, both
published by `card` (the process that talks to the car) through `bluepilot/selfdrive/car/bp_card_publisher.py`:

- `carStateBP`: Ford data the UI draws, such as hybrid power flow and battery.
- `controllerStateBP`: what the Ford steering controller did each frame, plus a copy of the BluePilot settings, so a
  drive can be analyzed afterward without the device.

They are defined in `openpilot/cereal/custom.capnp` and registered in `openpilot/cereal/services.py`.

## Processes

BluePilot adds processes at the end of `openpilot/system/manager/process_config.py` rather than replacing upstream's,
such as `bp_bluetooth` and `bp_route_places`. Two exceptions: `soundd`, where BluePilot runs a subclass
(`openpilot/selfdrive/ui/bp/soundd_bp.py`) for custom sounds, and `updated`.

**The updater.** The `updated` entry runs `bluepilot/system/updated/updated_bp.py`, which swaps a few names in
upstream's `openpilot/system/updated/updated.py` and then calls its `main()`, so upstream's update logic runs
unchanged. The wrapper writes what the updater is doing (phase, progress, the last check against origin, the last
failure) to `BPUpdaterStatus` and a short history to `BPUpdaterHistory`; it stops a leftover updater that holds the
update lock, gives back to the updater's user any file in the checkout another user (root) owns, which the stock
`git clean` can't remove, and keeps a build that is ahead of origin rather than replacing it with origin's older
commit. The manager starts it again if it dies. `test_updated_contract.py` beside it fails when upstream renames or reshapes
what the wrapper depends on. The comma 3X's Software panel (`openpilot/selfdrive/ui/bp/layouts/settings/software_bp.py`),
the comma four's (`openpilot/selfdrive/ui/bp/mici/layouts/settings/software_mici.py`) and the home's Software card all
show it through `openpilot/selfdrive/ui/bp/lib/updater_view.py`.

**Repairs.** `bluepilot/system/software_repair.py` holds the Software panel's repairs: repair file ownership, discard
the downloaded update, rebuild on the next start, and reset to origin (which fetches the new submodule pins first,
then saves everything it drops on a `bp-backup/<date>` branch, in each submodule with work in it too). Each runs as its own process as the checkout's owner, one at a time, and only while
parked; the ones that touch the staging area stop the updater and hold its overlay lock while they work. The comma
3X's Repair & Utilities page (`openpilot/selfdrive/ui/bp/layouts/settings/utilities_dialog.py`) and its Reset to
Origin page (`reset_dialog.py`) start them, as do the comma four's repair & tools page and its reset and submodules
pages (`openpilot/selfdrive/ui/bp/mici/layouts/settings/repair_mici.py`), which confirm with a slider instead of a
hold. The Companion app's **Device → Software → Repair & Utilities** starts them over Bluetooth through
`bluepilot/system/bluetooth/repairs.py`, which arms each one and runs it on the phone's confirmation, as the
Diagnostics device actions do.

**Paired software controls.** `bluepilot/system/bluetooth/software_tools.py` exposes the parked Software panel to
local paired sessions. The third capability byte reserves mask 32 for commands 126 (read), 127 (review) and 128
(confirm). Branch choices use 256 plus the index in the device’s list. The phone supplies no shell text, file
paths, branch strings or key material. A single-use confirmation expires after 30 seconds. The comma rechecks
the session, offroad state, updater activity, staged build and selected branch. A required GitHub SSH key backup
must succeed before requesting a reboot. Key operations and Comma Utility downloads run as the checkout owner.
The download never runs the script. Commands 19 and 20 still supply updater status and check/download.

## The Companion

The BluePilot Companion is a phone app for drives, video, logs, live view and settings. It pairs with the comma once,
by scanning a one-time code, and then connects over Bluetooth.

- **App:** the iOS and Android app isn't in this repository; this one holds what runs on the comma.
- **Device service:** `bluepilot/system/bluetooth/`, run by the `bp_bluetooth` process. It handles pairing, the
  authenticated Bluetooth link and the device operations. With Bluetooth enabled it runs parked and stays available
  onroad for already paired phones. At ignition the phone authenticates again using the driving profile. The comma
  requires **Live view while driving** for telemetry, screen mirroring, driving settings and phone hotspot requests.
  BP view and live cameras also require **Cameras in live view**. Both switches are changed only while parked.
  While parked, paired phones can request a scan and read recent WPA personal network names (operation 107).
  Scanning leaves saved profiles and the current association alone. A paired phone can also have the comma try its
  saved hotspot parked (operation 107, arguments 4 and 5). With Live view while driving on, the comma tries the
  saved hotspot in a drive's first 5 minutes only when Wi-Fi is idle. It leaves an active or connecting router
  alone. The phone can explicitly request a switch to the saved hotspot with live operation 11.
  During an authenticated session the
  preferred Wi-Fi manager defers automatic switches until the network hold expires.
  Video and other large files go over a separate
  listener for the paired session: on shared Wi-Fi at a random port, or on the comma's hotspot at `172.29.165.1:8089`.
  The radio is AGNOS's own: sunnypilot's AGNOS (20.8-sunnypilot.1 and later) ships the Bluetooth kernel and BlueZ, and
  `setup.py` starts its `btattach` and `bluetooth` units while the service runs. dbus-next is vendored in
  `bluepilot/vendor/`.
- **Console** defaults to a restricted shell. A paired local phone can request a full login shell while parked
  (operation 135, fourth capability byte mask `0x04`). After accepting the risk on the phone, the user has
  45 seconds to confirm on the comma itself. Screen mirror taps and remembered approvals cannot confirm it.
  The one-time session uses the device's normal `comma` account, home directory and login shell. The pairing
  directory remains hidden. Leaving park, losing the connection or reaching the 10-minute limit ends the shell.
- **Wi-Fi power** is managed by the hardware state thread in `hardwared`. It requests power save off throughout
  a drive while Companion Bluetooth is on and a phone is paired, and during parked camera or route activity. A drive
  without a paired phone leaves power save as NetworkManager set it. It repeats the request every two seconds to
  cover network changes.
- **Parked route activity** also keeps the CPU out of power save. The paired service refreshes a timestamp in RAM
  while reading drives, playing video, encoding exports or transferring recordings. The request expires after
  12 seconds without activity, including after a disconnect or worker crash. It never sets or clears the manual
  full-power switch. Keepalives, export status and pinned file list polls do not extend it.
- **Backend:** `bluepilot/backend/`, the drive, clip, export and settings code the service calls. Its
  [README](../bluepilot/backend/README.md) lists the modules.
- **Drive place names:** `bp_route_places` runs while parked once a phone is paired, and names where each drive
  started and ended through OpenStreetMap, sending coordinates rounded to about 1 km.
- **On the comma:** the comma 3X's **Companion** settings panel is
  `openpilot/selfdrive/ui/bp/layouts/settings/companion_panel.py`; the comma four's `companion` entry in the BluePilot
  menu opens `openpilot/selfdrive/ui/bp/widgets/companion_setup.py`.

## Where to start for common changes

| To change | Start in |
|---|---|
| Something on the driving screen, comma 3X | `openpilot/selfdrive/ui/bp/onroad/` (`hud_renderer_bp.py`, `alert_renderer_bp.py`, `model_renderer_bp.py`) |
| Something on the driving screen, comma four | `openpilot/selfdrive/ui/bp/mici/onroad/` |
| The hybrid gauges | `powerflow_gauge*.py`, `hybrid_battery_gauge*.py` in the two `onroad/` folders |
| A BluePilot setting | `params_keys.h`, then the settings files named under "Settings" above, for both devices |
| The comma 3X home screen or sidebar | `bluepilot/ui/layouts/home_bp.py`, `bluepilot/ui/widgets/sidebar.py` |
| Which class draws a part of the screen | the two `layouts/main.py` files |
| A Companion device operation | `bluepilot/system/bluetooth/`, then `bluepilot/backend/` |
| A new log field | `openpilot/cereal/custom.capnp`, `bluepilot/selfdrive/car/bp_card_publisher.py` |
| A new process | `openpilot/system/manager/process_config.py` (BluePilot block at the end) |
| What the updater does or shows | `bluepilot/system/updated/`, then `openpilot/selfdrive/ui/bp/lib/updater_view.py` |
| How the Ford steers | not here: [bluepilot-lateral](https://github.com/BluePilotDev/bluepilot-lateral) |
| Ford speed control, cruise buttons, cluster | not here: [BluePilotDev/opendbc](https://github.com/BluePilotDev/opendbc) `bp-full` |
| Panda board code (not safety) | not here: [bluepilot-panda](https://github.com/BluePilotDev/bluepilot-panda) `bp-panda` |
| JetLink itself (not BluePilot's adapter) | not here: [jetlink](https://github.com/BluePilotDev/jetlink) `bp-jetlink` |
