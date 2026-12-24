# JetLink: the big driving model on a computer beside the comma

JetLink runs openpilot's large driving models on a computer connected to the comma's USB-C port. The comma sends its
camera frames over the cable and drives on the big model's output. The comma's own small model drives until the big
model is ready, and takes back over whenever the link drops or falls behind.

JetLink is [zoompilot/jetlink](https://github.com/zoompilot/jetlink) by Zeph Leggett, MIT-licensed. BluePilot pins
the `jetlink_repo` submodule to `5760e709`, one commit after v0.11.0. The Jetson or app must run v0.11.0 or later
for the Behavior Conditioning Model; on an older one that model does not run and the small model drives. **It is
experimental.** If the link drops or lags while engaged, the comma chimes once, shows **Big Model Lost** and stays
engaged on the small model. Be ready to take over.

- [For owners](#for-owners): what you need, setting it up, what the comma shows, what to do.
- [For developers](#for-developers): where the code is, logs, tests, and moving the pin.

## For owners

### What you need

- A comma four or a comma 3X. **JetLink is tested upstream on the comma four only.** The 3X shares its kernel and is
  expected to work, but nobody has tested it on BluePilot yet.
- A device that runs JetLink, and the link setting that goes with it:

  | Device | Link setting | Connection |
  |---|---|---|
  | Jetson Orin Nano Super, Apple silicon Mac, Linux PC with an NVIDIA GPU | **USB** | A USB 3 data cable |
  | Android phone, Android 12 or later with USB 3 (experimental) | **USB** | A powered USB 3 hub: the phone and a charger on the hub, the hub's USB-A port to the comma |
  | USB-C iPhone or iPad on iOS 26.1 or later, a USB 3 model (experimental) | **iOS** | A USB 3 USB-C data cable; keep the JetLink app open on screen |

- USB 3 end to end: the device, the cable and the port. JetLink is built for USB 3; a USB 2 link is not supported.
- **Separate power for the comma and the computer.** With the link on, the comma draws nothing from its USB-C port.
  It must run from the car harness.

Set up the device with JetLink's own guide: `jetlink_repo/README.md`, or
[JetLink's README](https://github.com/zoompilot/jetlink#quick-start). Its "Quick start" table links one guide per
device. Set up offroad, with both devices online. Where a guide says to set the comma's **Settings > Models >
Jetlink**, use BluePilot's **Big Model Link (JetLink)** setting instead.

### Turning it on

The settings are in `Settings` ▶ `BluePilot` ▶ **JetLink** on the comma 3X, and in the **jetlink** screen of the
BluePilot menu on the comma four. Both change **offroad only**.

| Setting | Type | Description |
|---|---|---|
| Big Model Link (JetLink) | selector: Off / USB / iOS | Run the big driving model on a device on the comma's USB-C port: **USB** for a Jetson, Mac, PC or Android phone, **iOS** for an iPhone or iPad. A change applies right away while parked, no reboot; a drive uses the setting it starts with. |
| JetLink Status | read-only | What the link is doing (below). On the comma 3X, tap it for the details: progress, the USB port, the big model and the ADB note. On the comma four it shows the one line that matters. |
| JetLink: Charge Phone | toggle | Let a phone running JetLink charge from the comma's USB-C port. Charging the phone draws extra power through the comma, and a supply that can't carry it restarts the comma. Use it only on harness power. If the comma restarts twice in a row within 3 minutes of starting with it on (iOS link), BluePilot turns it off and an offroad alert says so until the next boot: the supply probably can't carry the phone, or those were only short drives, in which case turn it back on. |

### On the home screen

The **Driving Models** card shows the on-device model and, with the link on, JetLink's big model: its state, how it
is linked, the link's USB speed (USB3 green, USB2 yellow: JetLink wants USB 3), the build's progress, and which model
drives. The on-device model drives whenever the big one cannot. On the comma 3X the card is in the home screen's right
column on a paired device; on the comma four it is its own page, a swipe left from home, offroad, and
only there while a big model is in play (JetLink usable, or a chestnut connected). Tap it for the Models settings.

With the link on, the driving-model picker lists JetLink's big models in place of the comma's own big models, as long
as no chestnut is fitted. The model that runs when you have not picked one is JetLink's default, shown in the picker.

### What the status means

| Status | Meaning |
|---|---|
| Off | The link is off. |
| Not available | This build has no usable JetLink, so the link stays off. |
| Connecting | Waiting for the device on the USB-C port. A count of drops means the link keeps dropping: check the cable, and on a phone that the JetLink app is open. |
| Preparing *n*% | The computer is downloading or building the big model. The first build of a model takes minutes. |
| Ready | The big model is ready. It takes over when you next engage. |
| Ready: re-engage to switch | The big model became ready while engaged. Disengage and re-engage to switch to it. |
| Big model driving | The big model drives. |
| Reconnecting | The link dropped. The small model drives while it reconnects. |
| Failed | The link failed. The small model drives. Check that JetLink is running on the device and that the link setting matches it (USB or iOS). The comma tries again on its own. |
| Unavailable | The big model cannot run on this device or link. The details say why, and so does an offroad alert, "JetLink unavailable: …". |

### Alerts while driving

| Alert | What happened | What to do |
|---|---|---|
| Big Model Ready / Re-engage to switch | The big model became ready while engaged. The small model still drives. | Nothing, or disengage and re-engage to switch. |
| Big Model Lost / On-device model driving | The link dropped or fell behind while the big model drove. The comma chimes once and stays engaged on the small model. | Nothing; check the cable and the computer when stopped. |

### Good to know

- **Turning the link on (USB or iOS) turns ADB off.** JetLink and ADB both need the USB port. Picking USB or iOS
  with ADB on asks first; turned on another way (sunnylink, SSH, a settings restore), the comma turns ADB off by itself.
  While the link holds the port the Enable ADB toggle stays off and locked. ADB is one switch for USB and the network,
  so ADB over Wi-Fi is off too; SSH and the Companion app still work. Turning the link off leaves ADB off: turn it back
  on if you want it.
- **Big models read lanes narrower, which reduces angle-mode lane centering.** On the same road a big model places
  the lane lines closer to the car than the small model does (about 2.85 m against 3.4 m on one highway lane). The
  car's position in the lane reads the same. Angle-mode lane centering does less as the lane reads narrower: it
  fades below 2.8 m and is off at about 2.7 m, so with a big model driving it does less on narrower lanes. The
  In-Lane Offset still applies. Curvature mode is not affected, and neither is angle mode while Blendful runs.
- With the link on, a JetLink script runs as root at boot. It cuts the comma's draw from the USB-C port and sets up the
  port for the computer. With the link off it never runs.
- When the comma powers off for good, it first asks the computer to shut down, and waits for it for at most 30
  seconds.
- Switching between the small and big models is a step change in what steers the car. Re-engaging is the only way
  the big model takes over. The hand-back to the small model happens on its own and comes with the Big Model Lost
  alert.

## For developers

### Where the code is

| What | Where |
|---|---|
| JetLink, pinned to `5760e709` (API 4) | `jetlink_repo` (submodule), linked as `jetlink` by `launch_chffrplus.sh` |
| The adapter: JetLink's hooks, or every hook answering as the link off when JetLink is missing, too old or another API; the cameras for the early warp | `bluepilot/jetlink_adapter/__init__.py` |
| The big-model list in sunnypilot's model manager, and a stale pick carried over | `bluepilot/jetlink_adapter/catalog.py`, wired in `openpilot/sunnypilot/models/manager.py` |
| modelDataV2BP, what both modelds publish | `bluepilot/jetlink_adapter/telemetry.py` |
| jetlinkd, JetLink's owner process, restarted with backoff | `bluepilot/system/manager/restarting_process.py`, added with `procs +=` in `openpilot/system/manager/process_config.py` |
| The swap events and their alerts | `bluepilot/selfdrive/selfdrived/jetlink_events.py`, `events_bp.py` |
| The power-off wait and the offroad alert | `bluepilot/system/hardware/jetlink_shutdown.py`, wired in `hardwared.py` |
| The Charge Phone guard: two short boots in a row turn Charge Phone off | `bluepilot/jetlink_adapter/charge_guard.py`, run by the adapter's `main()` before JetLink's owner |
| The modeld seams | `openpilot/selfdrive/modeld/modeld.py`, `openpilot/sunnypilot/modeld_v2/modeld.py` |
| Settings and status | `openpilot/selfdrive/ui/bp/lib/jetlink_settings.py`, `jetlink_status.py`; the comma four's screen is `openpilot/selfdrive/ui/bp/mici/layouts/settings/jetlink_mici.py` |
| Licenses and credits | `bluepilot/jetlink_adapter/THIRD_PARTY_NOTICES.md` |

JetLink's porting contract is `jetlink_repo/docs/porting.md`. Every change to an openpilot or sunnypilot file is inside
`# BluePilot:` / `# End BluePilot` markers.

### The early warp

The adapter's `camera_clients()` hands JetLink VisionIPC clients of its own for the road cameras (JetLink v0.10.3+,
`jetlink_repo/docs/porting.md`, "The early warp"). JetLink then warps each frame as soon as the rows its crop reads
are in the camera buffer, before camerad publishes it, and sends the image ahead of the request. JetLink quotes about
9 ms less latency on a comma four with a Jetson on its split plan (`JETLINK_TRT_SPLIT=1`). It runs over the USB link
and a phone's cable. With the link off the adapter is never built, so nothing changes.

JetLink uses an early frame only when camerad published exactly the buffers it was read from, under the same
transforms bit for bit; any other frame goes the old way. The early warp changes when the host starts on a frame, not
what the model sees.

- `JETLINK_AHEAD=0` in modeld's environment turns it off.
- `JETLINK_AHEAD_VERIFY=1` warps every early frame again when modeld brings it and counts the ones that differ, for a
  bench. modeld logs the counts every 10 s as `jetlink: frames warped ahead of the publish: {... 'verified': N,
  'differed': M}`; `differed` must stay 0. The first three frames that differ are each logged as
  `jetlink: frame N warped early differs ...`.
- **A nonzero `CameraOffset`.** sunnypilot eases the offset toward its setting on every calibration message, four times
  a second (`openpilot/sunnypilot/modeld_v2/camera_offset_helper.py`), so the transforms keep changing until the eased
  value stops moving in float32. A simulation of the easing puts that at about 40-50 s after a drive starts, or after
  the setting changes. For those seconds one frame in five goes the old way and the few after it lose most of the gain
  while JetLink learns the new warp; the result never changes. BluePilot leaves the easing as sunnypilot has it, so
  the small model's transforms are unchanged.

### Params

| Param | Holds |
|---|---|
| `JetlinkLink` | The link: 0 off, 1 USB (a Jetson, Mac, PC or Android phone), 2 iOS. |
| `JetlinkChargePhone` | The charge-phone toggle. |
| `JetlinkProgress` | JetLink's offroad progress: stage, fraction, message, drops. |
| `JetlinkSpec` | JetLink's record of the host and its models. |
| `Offroad_JetlinkUnavailable` | The offroad alert, with JetLink's reason. |
| `JetlinkChargeBoots` | The Charge Phone guard's count of short boots in a row, and the boot it last counted. |
| `Offroad_JetlinkChargeOff` | The offroad alert after the guard turned Charge Phone off. |

### Logs

| Message | Field | Holds |
|---|---|---|
| `modelDataV2BP` (20 Hz, both modelds) | `acceleratorState` | JetLink's big model: `none`, `joining`, `ready`, `running`, `retrying` or `unavailable`. `none` with the link off. |
| | `handovers` | Swaps and hand-backs since modeld started. Each step is a change of driving model. |
| `modelV2` | `big` | The big model drove this frame. |
| `onroadEventsBP` | `events` | `bigModelAvailable`, `bigModelLinkLost`. |

`modelDataV2BP` claims the `customReserved11` slot and `onroadEventsBP` claims `customReserved12`, both in
`openpilot/cereal/custom.capnp`. The `acceleratorState` ordinals are zoompilot's, so one reader serves both forks'
logs. To find the swaps in a route, look for each change in `handovers`, then at `modelV2.big` and the lateral
commands around it.

### Tests

```bash
python tools/test_runner.py bluepilot/jetlink_adapter/tests
```

These tests include JetLink's own fork kit (adapter, seams, fallback). Without the checkout, every hook answers as the
link off and the kit's tests skip. `.github/workflows/bp-jetlink.yml` runs both cases.

Not tested yet, and needed before JetLink is offered to users:

- **Ford lateral across swaps.** Replay a route with forced swaps through BluePilot's lateral stack. The commands must
  stay inside the panda's window, with no overshoot at the step.
- **The comma 3X.** The USB gadget, the USB power role swap, the boot draw-off, and running on harness power alone.
- **Power on every Ford harness**, including the TRON F-150 with CAN-only ignition, and the 30 s power-off wait against
  its offroad timing.

### Moving the pin

JetLink bumps its API between releases, with one minor release of overlap. To move the pin:

1. Read the CHANGELOG's **Forks** group.
2. Review the diff of `jetlink/comma/jetlink-root.sh`: it runs as root at boot.
3. Move `jetlink_repo` to the new tag, and the adapter's `API` with it.
4. Run the tests above, with and without the checkout.
5. Update the pin row in `THIRD_PARTY_NOTICES.md`.
