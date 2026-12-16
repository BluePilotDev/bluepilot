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
| `companion_web.py` | The app's web bundle as this comma ships it, below. |
| `companion_settings.py` | The app's device settings, generated from sunnylink's settings schema and the params metadata. |
| `companion_params.py` | Titles, types and flags for params that sunnylink's schema does not describe, read from `params_keys.h` and the on-device settings panels. |
| `recording_storage.py` | Measures the physical copies of one parked recording. |
| `recording_removal.py` | Reviews and removes the exact copies of one parked recording. |
| `route_clock.py` | Parses dated route names. |
| `route_places.py` | The `bp_route_places` process, below. |
| `config.py` | Shared paths (`ROUTES_DIR`, the per-route caches under `/data/bluepilot/routes/`) and the FFmpeg tools. |
| `network/utils.py` | `get_wifi_ip`: the comma's Wi-Fi address, for shared-Wi-Fi transfers and status. |

## Drive place names

`bp_route_places` (in the BluePilot block of `openpilot/system/manager/process_config.py`) runs while parked, and only
once a phone is paired. For each finished drive it reads the first and last GPS fix from the qlogs and asks
OpenStreetMap Nominatim for a place name. Coordinates are rounded to 0.01° (about 1 km) before they leave the comma,
requests are spaced at least a second apart, and names are cached by the rounded key. The result is written to
`/data/bluepilot/routes/metrics_cache/<route>.json`, which `companion.py` reads for the drive list.

## Media

The Bluetooth service serves previews, downloads and exports from its own listener, opened for an authenticated
Companion session: on shared Wi-Fi at a random port, or on the comma's hotspot at `172.29.165.1:8089`.

## Web bundle

The app ships a copy of its screens (a web bundle) and falls back to it. When `companion_web/` holds `bundle.zip`,
`manifest.json` and `manifest.sig`, the comma offers that build too, so the app's screens match the backend they talk
to. Bluetooth command 106 (`WEB_BUNDLE`) returns the manifest and signature as shipped; with argument 1 it also
returns the media listener's address, which serves the zip at `/api/companion/web/bundle.zip` while parked. The app
checks the signature with a public key built into it, and the zip's SHA-256 and size against the manifest, before
it loads the bundle. The comma only checks that the zip matches its manifest and never signs anything; a bundle
that doesn't match is not offered.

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

## Tests

```bash
python tools/test_runner.py bluepilot/backend/tests
python tools/test_runner.py bluepilot/system/bluetooth/tests
```
