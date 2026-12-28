# BluePilot Companion backend

Device-side code for the BluePilot Companion phone app: recorded drives, clip downloads and
exports, settings, and drive place names. Most of it runs inside the Bluetooth service (`bp_bluetooth`,
[`bluepilot/system/bluetooth/`](../system/bluetooth/)), which handles pairing, the authenticated Bluetooth link and
the Wi-Fi media session. This package has no server of its own.

## Modules

| Module | What it does |
|---|---|
| `companion.py` | Recorded routes on internal and external storage, and the app's display preferences. |
| `companion_catalog.py` | A stable, searchable route list for the lifetime of one Bluetooth link. |
| `companion_download.py` | One-time, encrypted low-bandwidth clip downloads while parked. |
| `companion_exports.py` | Durable clip exports, each owned by the paired phone that made it. |
| `companion_overlay.py` | Draws recorded BluePilot driving data on low-bandwidth road video. |
| `companion_preview_cache.py` | Recent camera previews held by the parked Companion process. |
| `companion_settings.py` | The app's device settings, generated from sunnylink's settings schema and the params metadata. |
| `setting_help.py` | Descriptions for controls without help in the source schema. The parked catalog keeps existing descriptions and details. |
| `companion_params.py` | Titles, types and flags for params that sunnylink's schema does not describe, read from `params_keys.h` and the on-device settings panels. |
| `recording_storage.py` | Measures the physical copies of one parked recording. |
| `recording_removal.py` | Reviews and removes the exact copies of one parked recording. |
| `route_clock.py` | Parses dated route names. |
| `route_places.py` | The `bp_route_places` process, below. |
| `config.py` | Shared paths (`ROUTES_DIR`, the per-route caches under `/data/bluepilot/routes/`) and the FFmpeg tools. |
| `network/utils.py` | `get_wifi_ip`: the comma's Wi-Fi address, for shared-Wi-Fi transfers and status. |

## Panda status

Device Health (operation 84) includes `pandaStatus.lastSeen`, the last valid Panda telemetry timestamp in Unix seconds,
and `pandaStatus.firmwareMatchesBuild`, the result of pandad's existing comparison against the firmware bundled with
the running build. A match requires fresh telemetry from the verified connection. Unavailable values are `null`.
The Logs catalog supplies `swaglog:pandad` when the device has Panda logs.

## Steering database

Command 134 (`STEERING_DATABASE`), with argument zero, returns what the comma 3X's Steering Database card shows as a
JSON document, so the phone can show the same page. Value 2 in the fourth capability byte advertises it. A comma with
this command sends that byte on every parked session (Bluetooth, local Wi-Fi and remote access), and the map tile bit
in it stays for local Wi-Fi only.

`bluepilot/system/bluetooth/steering_database.py` builds the document from the `FordLateralSupport` record that car
start wrote, the saved **Database Tuning** and unit settings and the card's own view
(`openpilot/selfdrive/ui/bp/lib/steering_database.py`), so the phone and the comma's screen agree:

| Field | Holds |
|---|---|
| `revision` | 1 |
| `recorded`, `tuning` | Whether a start has been recorded with this software, and **Database Tuning** as saved now |
| `level`, `levelTone` | The module's place in the database |
| `steers`, `steersTone` | Who steered at the last start |
| `vehicle`, `module` | The card's line under its title: the database's vehicle name and the module's strategy part number |
| `note` | That line when it says something else (`text`, `tone`), otherwise `null` |
| `steps` | The three checks, each a `label` and a `state` (`done`, `fail`, `wait`, `todo`) |
| `tiles` | The four numbers, each a `label`, a `value` and a `tone` |
| `moduleLimit`, `noRowLimit` | The turning limit by speed for this module (`null` without one) and for a module without a row: `speedsKph` and `latAccel` in m/s² |
| `chartMaxKph`, `metric` | The speed the card's chart runs to, and whether the comma shows km/h |
| `detected`, `detectedCar` | For software the database has no row for: each `read`, its `value`, what the `database` knows of it and a `tone`, with the car's fingerprint |

The command requires a paired phone. It reads three params and writes nothing, and it asks nothing of the car. The
record's VIN is not in the document. A remote access session may read it, as it reads Device health. Like every parked
command it is refused once the comma drives, and the live profile does not offer it.

## Drive place names

`bp_route_places` runs only after someone enables **Drive place names** in Companion on the comma. This is off by
default, including after an upgrade. The car must be off with Companion Bluetooth enabled and a phone paired.
Turning it off stops new requests and preserves the cached names. For each finished drive, including older
recordings, the comma reads the first and last GPS fix from the qlogs and asks
OpenStreetMap Nominatim for a place name. Coordinates are rounded to 0.01° (about 1 km) before they leave the comma,
requests are spaced at least a second apart, and names are cached by the rounded key. The result is written to
`/data/bluepilot/routes/metrics_cache/<route>.json`, which `companion.py` reads for the drive list.

## Media

A foreground low-bandwidth request can include `X-BluePilot-Prepare-Road: 1`. After redeeming the grant the
parked service can prepare that minute's Road preview while the phone plays Low bandwidth. Only one speculative
encode runs, with a 12-second encoder timeout. A seek replaces any pending minute, and changing cameras
gives the foreground encode priority. Serving Road still requires its own valid grant
and a matching recording digest. An older service ignores the hint.

The 3X and comma four run the parked encoder in a separate 96 MiB scope. Preview cache entries are read-only
mappings of unlinked temporary MP4 files, evicted at 24 MiB or on ignition. Video delivery encrypts 128 KiB at
a time using the existing authenticated format. The phone verifies the whole response before playback.
The radio service serializes local qlog reads and retains up to eight parsed minutes.

The Bluetooth service serves previews, downloads and exports from its own listener, opened for an authenticated
Companion session: on shared Wi-Fi at a random port, on the comma's hotspot at `172.29.165.1:8089`, or for a remote
access session on loopback at a random port, which the phone reaches at the comma's tailnet address.

The parked drive overview advertises `routeArchive: 2` to paired phones. Operation 129 lists up to 12 segments
from a zero-based position in the open drive. Operation 130 grants one original file part. Its 24-bit argument
contains the segment position (12 bits), slot in `companion_download.ORIGINAL_NAMES` (4 bits) and 4 MiB part
number (8 bits). Segment positions are independent of gaps in the recording. The phone checks the returned
route, segment number, filename, file version, byte count and part before using the one-time download.
Only the four camera filenames and the qlog and rlog variants are eligible. The file is checked again at
redemption. An active download hotspot renews on each original-file grant while the comma stays parked and paired.
The phone saves the originals and timeline metadata. It remuxes the selected camera locally on demand and
can export a ZIP without a connection. Saving a route requires no MP4 export or encoder on the comma.

Companion runs the screens included in the installed phone app. Command 106 and bit 32 of the second
capability byte are reserved for compatibility with older phones.

## Driving models

The parked model list (22) adds optional build, generation, runner, file count and 20 Hz metadata.
Model status (24) can include a current per-file transfer from `modelManagerSP` or JetLink's fetch
record. It reports speed in bytes per second and ETA in seconds. A busy model manager alone can
also mean cache maintenance. JetLink preparation remains a separate reading in command 52.

Bit 64 in the third capability byte advertises command 131. A nearby, paired phone can request
sizes for the small (0) or big (1) catalog it has opened while parked. Replies use the same session
handles as command 22. The comma checks the local JetLink index or reads directory metadata from
the existing sunnypilot model dataset on Hugging Face and matches each file by its catalog hash.
It sends no vehicle identifiers or chosen model to the index. A pending reply can be read again.
Offline, sizes may be unknown. Files on disk are still verified by the model manager. Partial
downloads have no missing-byte estimate because the downloader preallocates the target.

## Pinned recordings

Companion calls a recording kept longer (`bluepilot/system/recording_retention.py`) pinned. With the owner's iCloud
switch for pinned drives on, the phone copies every raw file of every pinned recording to their iCloud Drive: the three
camera files, `qcamera.ts`, the rlog and the qlog of each segment. A paired parked session advertises bit 4 (value 16)
of the third capability byte. Command 124 (`PINNED_FILES`) reads a page of that listing from an offset, as
`[segment, file, bytes]` rows with `first`, `nextOffset`, `total` and `chunkBytes`; offset 0 lists the files again.
Command 125 (`PINNED_FILE`) grants one file by its position in the listing the phone read, or replies `address: null`
when the phone can't reach the comma's media listener.

The listener sends a granted file one 4 MiB chunk per request, `GET /api/companion/file?chunk=N`, so a camera file
never sits in the service's memory ([`companion_route_files.py`](companion_route_files.py)). Each chunk is a 12-byte
nonce and AES-GCM ciphertext under the grant's key, with the segment, the file's name, the chunk number and the number
of chunks as additional data. A grant lasts while chunks keep coming (two minutes idle, an hour at most), and ends when
the comma leaves park, the phone's pairing is forgotten, the file changes or the recording is unpinned. Both commands
need the phone beside the car: they aren't in `REMOTE_COMMANDS`, so a copy never runs over a phone's cellular data.

## Parked mounting level

A paired parked session advertises bit 1 of the third capability byte. Command
118 with argument 0 requests one fresh accelerometer reading. The reply is
two big-endian signed 16-bit angles in hundredths of a degree (pitch, roll)
or a single byte (0 waiting, 1 moving or near vertical, 2 session limit).
Argument 1 releases the level. This requires both the Companion service
and the manager hook on the comma. The manager runs the existing sensord
process while the level has its own active lease, independent of camera
requests, with an eight-second expiry and a twenty-minute limit. Driving
keeps its original sensord condition. No calibration values are written.

## Remote access

A paired parked session advertises bit 2 (value 4) of the third capability byte. Command 119 (`TAILNET`) reads the
status of the comma's node on its owner's tailnet (argument 0), turns it on (1) or off (2), or turns it off and signs
the comma out (3). The reply is a document: `enabled`, `signOutPending`, `state` (`preparing`, `starting`, `sign_in`,
`approval`, `connected`, `signed_out`, `stopped` or `error`), `port`, `remoteSettings`, `signedIn` (a sign-in to sign out
of), `remoteRefused` (the handles of settings never changed from afar), and when known `hostname`, `address`, `tailnet`,
`error`, `progress`. While the state is `sign_in` it carries `signInUrl`, which adds the comma to whichever tailnet
opens it first, so the app opens it for the owner and never shows or stores it. The comma's own Companion page shows
it as a QR code, on request.

`bp_companion_tailnet` ([`bluepilot/system/companion_tailnet/`](../system/companion_tailnet/)) runs the node while
parked: tailscaled in userspace mode, as the openpilot user, with its state under `/data` so the comma stays signed in.
Userspace mode hands a peer's connection to the comma's tailnet address to `127.0.0.1` on the same port, where the
Bluetooth service listens on port 19736 with the same sealed session as Wi-Fi.

A remote access session may send only the commands in `session.REMOTE_COMMANDS` and `session.REMOTE_ARGUMENTS`:
reading the comma, its drives, clips, exports, logs and settings, keeping or removing drives, and a look-only screen.
Anything else is refused and ends the session, so the app grays it out first. That covers settings writes, models,
maps, software updates and submodules, repairs, device actions, the terminal, Wi-Fi changes, the comma's hotspot,
cameras and replay, the mounting level, touching the screen, and forgetting the pairing. A command added later is
refused remotely until it is listed. Live video is out: WebRTC would need the comma to send UDP to the phone's tailnet
address, which only a kernel-mode node routes.

Settings from afar (`BPCompanionRemoteSettings`) is set only on the comma's own Companion page. On, a remote session may
also send the display settings and the settings catalog's writes (`session.REMOTE_SETTINGS_COMMANDS`), except the
settings that let someone else onto the comma (`companion_settings.REMOTE_REFUSED_KEYS`: SSH, GitHub keys, the file
server, the GitHub runner), since SSH answers on the tailnet.

Each session the Bluetooth service answers for a paired phone is noted in `/dev/shm/bp_companion_links.json`
([`links.py`](../system/bluetooth/links.py)) until it closes, so the comma's Companion page shows which phone is
connected and over what: Bluetooth, Wi-Fi or Tailscale.

The node is apart from [remote support](../../docs/how-to/remote-support.md)'s: no interface, routing table, ip rule,
socket, state, systemd unit or param in common, so the two run at once. It runs remote support's downloaded binaries
when they are complete and otherwise downloads its own copy into its own folder.

## Guided CAN discovery

The authenticated live Bluetooth ping advertises `canDiscovery: 1` with **Live view while driving** enabled.
Ignition keeps the live profile active. [The worker](../system/bluetooth/can_discovery.py) separately requires
fresh, valid `carState`, `selfdriveState`, `selfdriveStateSP` and `carControl` messages, Park, standstill, valid CAN,
and disengaged assistance and cruise. Losing those conditions, the credential or the live permission ends the run.

| Live operation | Argument | Action |
| --- | --- | --- |
| 13 | Nonzero 23-bit run ID | Check vehicle readiness. No CAN subscription. |
| 14 | Run ID | Renew the lease and read the current cue, result or refusal. |
| 15 | Run ID | Stop only the matching run on this live connection. |
| 16 | Run ID shifted left one bit, low bit set for a toggle | Begin after readiness. A clear low bit selects press and hold. |
| 17 | Run ID and a four-byte page offset | Read installed DBC definitions for completed candidates with `canDefinitions: 1`. |
| 18 | Run ID | Retrieve measured transitions for unique results with `canTrace: 1`. |
| 19 | Run ID shifted left one bit, low bit set for pulse or clear for state | Recheck vehicle identity and current reception of the matching message with `canReplay: 1`. |
| 20 | Run ID plus a six-byte header | With `canPassive: 1`, check current vehicle state and observe reception of the selected header in Park. |
| 21 | Run ID | Confirm a live passive match before phone playback or resume. |
| 22 | Run ID | Check readiness and allow the next guided run to recognize event-driven signals with `canEvents: 1`. |
| 23 | Run ID plus 21 bytes | Passively check the saved event and three reference headers on one bus with `canEvents: 1`. |

One worker owns the subscriptions. Its lease expires after 1.5 seconds without a request. The phone has 60 seconds
to begin and a two-minute limit from preparation through measurement. A usable trace starts a separate
90-second window to request replay. Each successful verification leaves at least 45 seconds for playback,
with an absolute limit of 135 seconds after measurement. The [matcher](../system/bluetooth/can_signals.py) uses the
comma's monotonic timestamps. It ignores returned and rejected traffic, aborts on invalid batches or gaps over
100 ms, and excludes periodic streams with gaps over 250 ms. Limits are 1,024 bus/ID/length combinations
and 65,536 bits. No DBC, raw payload transfer, additional recording or CAN transmission is involved.

The JSON reply fits the 496-byte live limit. It carries `v`, `id` and a phase or error. Four rounds require eight
changes within two seconds of their cues and no extra changes during quiet intervals. For toggles, tap pulses
return within 600 ms. Results count every match and include up to five state rows and three pulse rows.
Each row holds bus, arbitration ID, payload length, zero-based bit index (LSB first within each byte) and
initial bit value. A match alone cannot identify the originating control.

With `canTrace: 1`, live operation 18 accepts only a completed discovery ID. It rechecks authorization,
the worker lease and the current vehicle. A unique row in each class can include a sixth field containing
relative transition times in milliseconds. No frames, user-selected addresses or persistent recordings
are involved. The response includes a SHA-256 digest of the versioned domain, brand, platform, flags and
VIN from current CarParams. A missing, invalid or ambiguous identity prevents trace export. The worker
ends the session if an established vehicle identity changes. This digest is a comparison aid, never a
credential or authority for a vehicle action.

Operation 19 only selects a unique state or pulse from the completed run. The worker tracks the last
valid receive time for those headers on the original subscription. A matching bus, ID and length must
have been seen in the last 250 ms after measurement. Success returns the vehicle digest, class and
five-field result row. Loss of the selected stream ends the session. The phone checks this reply before
playing or resuming. Only the phone plays the recorded transitions.

Passive replay uses a separate run. Operation 20 adds the bus byte, a four-byte big-endian arbitration
ID and the payload length byte to the authenticated command. It accepts received buses 0–127, IDs up
to 29 bits and lengths 1–64. The same vehicle, authorization, owner and lease checks apply as in guided
discovery. The worker opens the subscription only after confirming a specific vehicle and safe state.
It compares the header only. Repeated matching batches must span at least 500 ms within three seconds
of opening the subscription. Invalid batches, a conflicting length or a gap of 250 ms end the run.
Operation 14 reports progress and keeps the session alive. The phone checks the live vehicle digest,
header and run ID again in the operation 21 reply. The 90-second review window begins at the first
continuous match. Playback uses the same 45-second allowance. No bit value or payload is returned.

Operation 22 adds event detection without changing normal preparation on operation 13. A candidate ID
must first appear in the first response window and remain silent outside the action and return windows.
The matcher takes the first observed bit value as active and requires alternating measured changes
through the final return. It counts all matches, including ties with periodic signals. Three distinct
fixed-length received IDs on the same bus must cover the entire guide with gaps at most 125 ms.
Only unique event traces include these three ID and length pairs as a seventh field on operation 18.

Operation 23 carries one bus byte and four big-endian ID and length pairs of five bytes each, event first.
The worker requires all three periodic references to overlap for 500 ms and stay fresh throughout playback.
Operation 14 and operation 21 include the three references and `eventSeen` for this session only. A
conflicting length on any of the four IDs revokes the match. The phone separately compares vehicle
identity and requires the event itself unless the user enabled idle playback for this capture locally.

### Offline road tiles

On a local parked Wi-Fi connection, bit 1 of the fourth capability byte advertises read-only command 133.
It requires an existing paired phone and offroad state throughout. Argument zero returns a JSON manifest
with revision 1, country and state codes, downloadedAt, mapd version, tile count (`tiles`) and total `bytes`.
Consecutive arguments starting at one return a single tile block in each encrypted reply. Three big-endian
32-bit integers give the quarter-degree grid index (south + 90, west + 180, scaled by four, 1440 columns),
tile byte count and byte offset, followed by up to 256 KiB of packed mapd data. Tiles arrive in grid order.
One last request returns byte 1 after the server rechecks the download and inventory. An empty reply means
discard the incomplete copy. The phone supplies no paths. Bluetooth, remote and live sessions cannot copy tiles.

### Manufacturer DBC lookup

The paired live profile advertises `canDefinitions: 1` only with Live view enabled. Operation 17 uses the
existing completed run, its live vehicle checks and its current CarParams brand. The phone cannot supply live
addresses. Parked command 132 (third capability byte, bit 128) takes a page offset and a fragment containing
a four-byte address, one-byte payload length and the recorded manufacturer's ASCII brand. It requires a local
paired session and offroad state. Remote sessions cannot use it.

The lookup worker reads only matching manufacturer DBCs in the installed openDBC directory. It filters by
address and payload length and returns signal layout, comments, value labels and source names. An unknown
manufacturer never opens a wider search. Treat the files as possible definitions because models and buses
can share IDs. The read-only scan is independent of CAN capture and never sends frames.

Each reply starts with three unsigned big-endian words (run ID or parked address, offset, compressed size)
and up to 484 bytes of zlib-compressed JSON. Size zero means preparing, and 0xffffffff means unavailable.
Revision 1 carries brand, file and skip counts, a truncation flag and pairs of source name and DBC excerpt.
The limits are 128 KiB compressed and 512 KiB expanded. One session retains one result in memory.

## Tests

```bash
python tools/test_runner.py bluepilot/backend/tests
python tools/test_runner.py bluepilot/system/bluetooth/tests
python tools/test_runner.py bluepilot/system/companion_tailnet/tests
```
