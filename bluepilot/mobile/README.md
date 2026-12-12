# BluePilot Companion

The iOS and Android projects use the same Capacitor app and Bluetooth LE protocol.
Scan a QR code from a parked comma to pair Companion. The app and scanner run
locally. Each QR code is valid once within its two-minute window.

**Explore demo** opens the app with sample data and simulated device operations.
For a browser preview, run `npm run dev` in this directory and open the local URL
with `?demo=1`. Exit the demo to resume pairing or working with real recordings.

## Build

From `bluepilot/mobile` with Node.js 22.18 or newer:

```sh
npm ci
npm test
npm run sync
```

For iOS, run `npx cap open ios`. Select a signing team for the App target in
Xcode and run on an iPhone. Use an app-specific development provisioning profile
with the Hotspot Configuration capability. For Android, run `npx cap open android`
and deploy to a phone, or build a debug APK with `cd android && ./gradlew :app:assembleDebug`.
The Android project uses SDK 36 to build and supports Android 8.0 and later.

## TestFlight

Archive and upload the iOS app from `bluepilot/mobile`:

```sh
BP_IOS_TEAM=<team id> npm run ios:testflight -- --upload
```

The archive goes to Xcode's Archives folder, so it shows in the Organizer as BluePilot Companion. Without `--upload`,
the script exports an `.ipa` to `ios/App/output/<build>` to upload with Transporter or the Organizer.
Builds are for internal testers only (users on the App Store Connect team): App Store Connect never lets them go to
external testers or App Review. Add `--app-store` for a build that can. In Xcode's Organizer the same choice is
**TestFlight Internal Only** or **TestFlight & App Store**.
Each run uses the UTC date and time as the build number, such as `202612111530`. Set `BP_IOS_BUILD` to choose
another, or change `MARKETING_VERSION` in the Xcode project for a new version.

Before the first upload:

1. Sign in to Xcode (**Settings → Accounts**) with an account on the team. Signing is automatic, and Xcode makes
   the distribution certificate and profile the first time it exports.
2. In App Store Connect, create the app with the bundle ID `dev.bluepilot.companion`.
3. Export compliance is declared in `Info.plist` (`ITSAppUsesNonExemptEncryption` set to false), so App Store Connect
   does not ask for each build. It matches the answers given in App Store Connect on 2026-12-11: Companion uses
   standard encryption that is not part of iOS (AES-GCM and HMAC-SHA256 from `@noble/ciphers` and `@noble/hashes`,
   which secure the link to the comma), no proprietary encryption, and is not distributed in France, so no export
   documentation is needed. Change the key and answer the questions again if any of that changes.

## Native navigation

On iPhone, swipe in from the left edge to go back and from the right edge to go forward.
On Android, the system Back gesture or button returns to the previous Companion screen.

## Verify on a parked comma

1. Install a BluePilot build that includes the Companion service, on sunnypilot's AGNOS
   (20.8-sunnypilot.1 or later, which has the Bluetooth radio). Open **Companion** on the
   comma (**Settings → Companion** on the 3X, **BluePilot → companion** on the comma four)
   and turn on Bluetooth.
2. Keep Bluetooth enabled on the phone and turn off Wi-Fi and cellular data.
   Open **Pair phone** on the comma and use **Scan pairing QR** in the app.
3. Open **Settings** and change **Rainbow lane lines**, then check the value on the comma
   and restore the original setting. Save a settings backup, change a preference,
   restore the backup, and check the **Before last restore** recovery copy. Under
   **Device → Diagnostics**, check versions, storage, and Bluetooth activity.
4. Open **Routes**, choose a drive and scrub a clip. Check speed, engagement,
   GPS, and recorded event markers where available. Close and reopen the app.
   Verify that it reconnects and displays the same setting without another QR scan.
5. Join the same Wi-Fi network as the parked comma.
   Select **Download road clip over Wi-Fi** on a clip with a low-bandwidth
   recording, or open **Replay → Video** and seek to a recorded event.
   **Save video to Downloads** uses the video already loaded in the preview.
   After it saves, turn off Wi-Fi and Bluetooth. Open **Routes → Downloads**
   and play or seek through the saved video.
6. Turn Bluetooth on again and use **Forget** under **Companion** on the comma.
   Verify that reopening the app requires a new pairing. Repeat the reconnect
   check after a parked comma restart.

Pair once. Companion saves the credential in the iPhone Keychain or Android
Keystore and reconnects over Bluetooth when the parked comma is nearby. Tap the
Bluetooth button in the header to reconnect, disconnect, or forget the pairing.
The app pauses reconnect scans in the background and checks the current link
when it returns to the foreground.

With **Use Wi-Fi** on, a parked comma on the phone's Wi-Fi network carries the
whole session: settings, routes, diagnostics, software, maps and downloads. The
app looks for the comma as soon as it opens or returns to the foreground and
connects over Wi-Fi first when it hears it. Otherwise it starts Bluetooth and
tries the last Wi-Fi address that worked at the same time, and whichever opens
first serves the app. A Bluetooth session moves to Wi-Fi once the comma is heard,
unless a console shell, a transfer, a hotspot or an armed action is in use; it
moves when that ends. Screens keep what they show while the session changes
transport, and a dropped parked session has 12 seconds to reconnect before the
app shows the comma as offline. Turning Bluetooth back on wakes reconnect
while the app is open. A manual disconnect stays in effect until reconnect is
requested or the app is relaunched.

Open **Device → Software** while parked to check for updates or prepare an
available build. The comma checks and downloads using its own internet
connection. Companion reads updater progress over Bluetooth and can recover
the last request after reconnecting. A request acknowledgement means the
comma handed the request to its updater. Use the updater status and history
for the result. Install a staged build from the comma’s Software panel.

**Repair** on the same screen restarts the updater, repairs file ownership,
discards a downloaded update, rebuilds, or resets the checkout to origin. Each
asks to confirm and the comma refuses it unless it is parked and offroad. Reset
first asks origin which commit it goes to and shows what it removes; local work
goes to a `bp-backup/<date>` branch before the reset, and the comma reboots
when it's done. Rebuild and reset reboot the comma, so Bluetooth reconnects
afterwards.

Open **Device → Maps** while parked to choose the offline map region mapd uses,
download it again, or delete it. The region is saved in the same params as the
comma 3X’s OSM panel, so either one can change it. The comma four’s settings
have no OSM panel. The phone loads the list of countries
and US states from mapd’s region lists, as the comma’s panel does. The comma
downloads the map data using its own internet connection. Companion shows
mapd_manager’s progress, and the comma refuses a change while it is driving,
downloading or deleting maps. A comma running an older BluePilot shows an
update notice instead.

## Routes and settings

**Routes → On comma** includes recordings on internal storage and a mounted
external drive. Drives split across both appear once, with the storage location
shown in the list and **Manage**. Tap **Refresh drives** after attaching or
removing external storage to update the list on the existing Bluetooth
connection. Search and camera filters stay selected. Timeline, thumbnail, and
clip export requests use the segment's current location on the comma.

**Routes → comma connect** is an optional internet source for drives retained
in the owner's account. The mobile preview connects using the owner's [comma
API token](https://api.comma.ai/#authentication). Opening an upload requests
fresh signed road video and available event extracts. **Tags**, **Alerts**, and
**Disengagements** filter the timeline and seek to individual events. The phone
keeps up to 180 listed drives and event data for up to six viewed drives for
offline browsing. Disconnecting the account clears that library. Video streams
from comma connect when available.

**Routes → Downloads** groups newly saved full clips by their original drive.
The drive timeline marks unsaved sections, moves to the next saved clip on the
selected camera, and keeps the drive position when switching cameras. Analyze
clip opens the saved charts, logs, and tags for the current file. Trimmed copies
and earlier downloads open as individual clips.

Open a saved clip and choose **Share with timeline** to send a playable MP4
with its available telemetry, GPS, events, and drive clock. Then open
**Routes → Downloads → Import clips** on the other device and select one or
more shared MP4s. Import works offline and counts toward the download limit.
Clips join any copies from the same drive already in Downloads. Companion skips
exact duplicates and shows which files could not be imported. Stopping keeps
completed clips so you can select the same files again. Share the MP4 directly
to keep its timeline through the transfer. **Share MP4** shares the regular video.

For a drive with more than one saved file, open it in Downloads and choose
**Share saved drive**. Companion prepares a timeline MP4 for every saved clip
and camera, with file names in clip order, then opens one share sheet. Use a
file destination that accepts multiple MP4s. You can cancel while the files
are being prepared. The receiving device imports them together with
**Import clips**. Unsaved parts of the drive remain gaps on the timeline.

**Device → Transfers → Storage** shows phone download usage and a configurable
limit for future saves. It also shows free space, ready exports, and in-memory
camera previews on the parked comma. **Clear preview memory** releases cached
video previews when the comma is idle.

The parked comma supplies the **Settings › Preferences** catalog over authenticated
Bluetooth. The comma generates it from sunnylink's settings schema
(`openpilot/sunnypilot/sunnylink/settings_ui.json`, with BluePilot's injected
options) and the params metadata. Each panel of the schema is a category, with
its sections, sub-panels and items, plus the connected brand's vehicle settings.
Values, legal choices, ranges, units and disabled reasons come from the same
rules sunnylink applies, evaluated on the comma. BluePilot's Companion
preferences that the schema doesn't list for this comma are folded into the
matching category. **More settings** holds every other user setting: the params
flagged `BACKUP` in `params_keys.h`, and the persistent params an on-device
settings panel binds to a control, that the code still reads. Their labels come
from that panel, or from the key. Secrets, retired keys, caches and
development-only params (outside a development build) are left out
([companion_params.py](../backend/companion_params.py)). A setting read by control,
monitoring, model or car code is marked as affecting driving. The app renders
switches, segmented choices, selectors, sliders, typed fields and the path color
picker from that catalog.
Settings and backup restore work with Wi-Fi off. The phone stores multiple
snapshots, including installed themes and custom path colors. Import and export
portable JSON files from **Settings → Backups**. Companion shows old and new
values, keeps a recovery copy before restoring, and confirms each write on the
comma. Each pairing keeps its own recovery copy and interrupted restore.
Reconnect to that comma and open **Backups** to review the remaining changes
or restore its recovery copy. Recovery copies can also be exported as portable
backups. Companion checks current values again before starting a
restore. If a reviewed value changes during the restore, Companion pauses and
asks you to review the remaining changes before it continues.
Earlier display backup files still open.

Add a setting to sunnylink's schema (`settings_ui_src/pages/*.yaml`); Companion
lists it with no app change. A Companion-only preference goes in `BP_ITEMS` in
[the device settings catalog](../backend/companion_settings.py). Catalog
revision 2: command 17 returns the panel index (argument 0) or one panel (its
number), command 61 the values, and command 60 arms one write. Commands 73
(write), 74 (restore a value its parent setting holds inactive) and 75 (custom
path color) carry a 24-bit handle in the argument and a 4-byte value; command 76
carries up to 400 bytes of UTF-8 text for a typed number or text setting. JSON
params are shown read only, as are typed numbers driving code reads, which have
no range to check. A handle is the first 24 bits of the param key's SHA-256, so it stays the same across
builds; backups are keyed by param key. The comma rebuilds the catalog for each
write and checks the item exists, its rules pass, and the value fits its type,
options or range. An app that reads revision 1 asks for a newer BluePilot on
the comma; an older app that reads revision 2 asks for a newer app. Every write
needs a paired, parked comma that is offroad. Command 61 returns the values
with a write revision, and command 60 confirms that revision for the next write
(73 to 76). The comma checks the setting's current value and availability again
before it writes; a stale write returns no document and the app reads fresh
values.

**Device → Diagnostics** has five views. A badge shows whether it reads over
Wi-Fi or Bluetooth: it uses the comma's media server on the same Wi-Fi when the
comma grants it (commands 80 to 85 only), and Bluetooth pages otherwise.

- **Health** refreshes every 5 seconds: processes with exit codes and restarts,
  CPU, memory, temperatures, fan, power, panda and CAN counters, network,
  storage, versions and uptime.
- **Logs** lists the logs this comma has (manager output from its tmux pane,
  swaglog per daemon, kernel, journal and service units, crash logs, BluePilot
  log files) and follows, pauses, searches, filters swaglog levels, jumps to a
  time, wraps, copies and shares. The comma redacts locations, VINs, dongle IDs,
  network names, MAC and email addresses and tokens before a line leaves it.
- **Params** lists params read-only. Identifying and secret values stay hidden.
- **Actions** restarts openpilot, reboots, or clears crash logs after you
  confirm. The comma refuses each one unless it is parked and offroad.
- **Support** shows connection health, versions, storage, and expandable
  Bluetooth history.

**Device → Console** opens a shell on the parked comma after you approve it on
the comma's screen. It uses xterm.js with a key bar, font size, copy and paste,
and snippets saved on the phone. The comma ends a shell after 10 minutes.

In Support, repeats are grouped by component, severity, and
recognized cause. Copy or share the redacted summary under **Support report**.
Choose **Collect device details** while parked to add service status, Bluetooth
advertising, Wi-Fi adapter capabilities, and up to 12 recent warning codes.
Collected details also include active Chestnut alerts and up to five recent
error or warning groups per accelerator source. Repeated entries show their
count and most recent timestamp in the sampled logs. The preview includes
recent pairing and transfer outcomes from the app session.
Reports omit network names, credentials, device addresses, and raw log messages.
Demo Diagnostics shows sample health, streaming logs, params, actions, grouped
warnings, and a shareable sample report. Demo Console runs a sample shell.
JetLink and Chestnut errors are under **Device → Big Model → Error logs**.
**Big Model** also shows the selected model, fallback, and available accelerator
readings while the comma is parked. Companion reads existing Jetson samples
and Chestnut messages. Opening the panel leaves host wake and USB ownership alone.

On-road telemetry and camera are previews, off by default, so the companion
service stays parked-only. Turn them on while parked, in **Settings →
Companion** on the comma 3X or **BluePilot → companion** on the comma four:
**Live view while driving**, then **Road camera in live view**. They are stored as `/data/bluepilot-bluetooth/live-preview` and
`/data/bluepilot-bluetooth/camera-preview`.

With the preview enabled, **Device → Live view → Beyond Road** reads telemetry
from an already paired comma after it goes on road. The app reconnects with the saved pairing and
uses a separate authenticated profile with a ping and a read-only snapshot.
Open the view in the foreground to request samples. The screen clears speed,
assist state, lanes, path, and lead independently as the original readings
expire. Driving telemetry does not use Wi-Fi. On the **Camera** tab, select
**Start camera**. Companion tries shared Wi-Fi first. If the camera is
unreachable, it requests a temporary comma hotspot over Bluetooth and opens the
phone’s system join prompt. Bluetooth authorizes one local WebRTC session and
the app keeps telemetry visible next to the video. The comma reuses the H.264
road stream from its recording encoder. Leaving the camera view or
backgrounding the app ends the session and releases the temporary hotspot.
Settings, software, and recording access return once the comma is parked.

**Routes** uses Bluetooth to search the entire parked comma catalog by
recording name or date, such as `2026-12-08`. Camera filters, oldest-first
sorting, and saved bookmarks also query the catalog. The app downloads matching
pages and looks up a selected drive by its name after reconnecting. Older
device builds still filter the pages the phone has loaded.

Clip inventory, speed, engagement, GPS, and events from the recording also use
Bluetooth. Visible routes can request a
small road JPEG over Bluetooth from the recording’s qlogs or an existing road
thumbnail associated with the recording. Companion caches up to 96 list
thumbnails per pairing. It also keeps up to six recently opened drives, their
available thumbnails and timing indexes, and up to four loaded telemetry tracks
per drive for offline browsing. Forgetting the pairing clears both caches.
When a camera frame timestamp is
available it anchors the clip's telemetry. **Replay → Video** plays Low
bandwidth, Road, Wide road, or Driver where the recording and comma support it.
Switching cameras keeps the drive time and marks gaps in the selected track.
The comma remuxes Low bandwidth directly and uses its hardware encoder for
smaller H.264 previews of the other tracks.
While parked, the comma keeps up to 24 MiB of recent hardware-encoded previews
in memory. Reopening a camera can reuse its preview across Bluetooth sessions.
Starting a drive or restarting the Companion service clears this cache.
Replay keeps up to four recent previews within a 24 MiB temporary cache
while the drive is open. About 15 seconds before the current clip ends,
Companion starts loading the next clip with footage from the selected camera
over the existing Wi-Fi connection. Playback can reuse that transfer at the
boundary. If it fails, opening the clip uses the regular connection flow.
Scrub cached video and loaded telemetry after a
disconnect. **Save video to Downloads** keeps a clip on the phone without
another transfer. **Analyze → Details** shows distance, average and top speed,
assist activity, alerts, and lane changes from the recording log index. Speed
and assist percentages use the intervals with valid samples. The app shows
how many clips supplied statistics and keeps loaded statistics available for
recent drives offline.

The **Drive timeline** in Replay uses one clock across clips and marks unavailable
intervals. **Events → Across drive** jumps to recorded bookmarks, alerts, and
disengagements without loading any video. **Current clip** opens the detailed
event list. Companion loads timing and events over Bluetooth in the background.
The timeline labels estimates when recorded bounds are unavailable.

In **Analyze → Logs**, the activity lanes show driving assist, brake,
accelerator, steering input, and both turn signals on the selected clip’s camera
clock. Pick a signal and step between its recorded changes. Striped sections
show missing samples. Saving or trimming a video keeps these lanes aligned
with the copy in Downloads.

Open **Original logs** in the same panel to see the selected clip's compact
qlog and full rlog when they are available. Bluetooth checks availability and
authorizes each download. The app downloads and verifies the encrypted file
over the shared Wi-Fi network or comma hotspot, then opens the phone's share
sheet. The limit is 16 MiB per file. Original logs can include GPS and vehicle
telemetry. They are shared separately from saved videos.

In a recorded drive, open **Manage** to bookmark it on the phone or choose
**Keep longer on comma** over paired, parked Bluetooth. Cleanup priority
applies to every segment and follows the drive to external storage. When the
comma needs space, it clears standard-priority recordings first. Save a copy
if you need to keep the recording indefinitely.

**Manage → Check recording storage** scans the open drive over Bluetooth
while parked. It shows file bytes and physical copies on each volume, including
duplicates during a move and segments marked in use. A partial report identifies
segments that disappeared after opening the drive. The scan reads file metadata
and leaves the recording in place.

Use **Manage → Review removal** to check which copies would be permanently
removed. While parked, confirm with **Remove from comma**. The comma checks the
reviewed files and mounted volumes again before removing them. It asks for a new
review if the files changed, storage is busy, or any clip is in use. If removal
stops partway, Companion reports how many copies were removed and refreshes the
drive’s inventory.

In **Routes → Make clip**, choose **Camera only** or **Driving overlay** when the
low-bandwidth road video and a full route log are available. The overlay places
the recorded path, available lane and radar lead markers, speed, assist state,
and alerts on the exported MP4. It uses camera frame IDs and timestamps to match
the recorded signals. Ranges without matching calibration or model data can
still be saved as camera-only clips. Overlay renders take longer than plain
video and run while the comma is parked.

Choose **Across clips** to export up to one minute from as many as four adjacent
segments. Choose **Export camera** for Road, Wide road, Driver, or Low bandwidth
when the track was recorded. The comma uses its hardware encoder to export original
camera resolution as H.264 MP4. The editor stops at gaps, and Companion rebases
the selected camera's log samples and event tags to the joined video's clock.
Driving overlay uses Low bandwidth and requires a full log for each part.

With recorded camera timing available, **Create export** queues the job over
Bluetooth. Open **Routes → Downloads → Clip exports** to check its status, cancel
an in-progress job, or select **Download MP4** when it is ready. The comma keeps
pending and ready exports for up to 24 hours. Its parked Companion service
resumes interrupted jobs after restarting. Downloading uses Wi-Fi. When
Downloads is open and the phone has a complete local copy, Companion confirms
that exact export over Bluetooth and releases the device copy. If Bluetooth
drops after saving, open Downloads after reconnecting to finish the cleanup.

For a road clip download, Companion receives the media address and a one-time
authorization over Bluetooth. Companion uses a temporary media listener on the
comma over shared Wi-Fi. The app verifies the endpoint before downloading the
encrypted clip. On iPhone, iPad, and Android 10 or newer, **Device → Transfers →
Comma hotspot** can start a temporary network with a paired, parked comma.
Video previews and downloads can fall back to the hotspot if shared Wi-Fi is
unavailable. Replay shows when it is checking Wi-Fi, joining the hotspot, or
loading video. **Cancel Wi-Fi join** returns to log replay and releases
playback's request. If the phone declines a hotspot join started by another
action that replay was waiting for, Companion checks shared Wi-Fi before
showing an error. You can
retry video from Replay or continue with the recorded logs over Bluetooth.
If an established hotspot drops, Companion releases it and tries shared Wi-Fi
before requesting one fresh join. Recent comma builds start the hotspot in the
background, so Bluetooth stays available while Wi-Fi switches. Cancelling
or ending the session releases the temporary network and restores the prior
Wi-Fi profile when one was active. Android uses the joined network for both the endpoint
proof and the download. The app stores each clip and its
timeline in a private offline library. The comma packages the video using the
FFmpeg binary from its project dependencies.
