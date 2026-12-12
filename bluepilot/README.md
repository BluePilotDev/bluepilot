# bluepilot/

BluePilot's own code outside the UI. The UI is in `openpilot/selfdrive/ui/bp/`;
[Architecture](../docs/BLUEPILOT_ARCHITECTURE.md) maps both, and [Coding standards](../docs/CODING_STANDARDS.md) say
where new code goes.

| Folder | What it holds |
|---|---|
| `mobile/` | The BluePilot Companion phone app (iOS and Android, Capacitor). [Build and test](mobile/README.md). |
| `system/bluetooth/` | The Companion service on the comma (`bp_bluetooth`): pairing, the authenticated Bluetooth link, settings, diagnostics, live view and the Wi-Fi media session. |
| `backend/` | Recorded drives, clip downloads and exports, settings and drive place names for the Companion. [Backend guide](backend/README.md). |
| `system/` | Other device-side processes and helpers: crash reporting (`sentry.py`), the updater wrapper (`updated/`), recording cleanup and retention, the car's GPS fallback, Jetson stats, Wi-Fi helpers. |
| `selfdrive/` | BluePilot logic inside openpilot's processes: the extra log messages (`car/bp_card_publisher.py`), BluePilot events and alerts, blinker pause, the map-ahead process. |
| `jetlink_adapter/` | JetLink: the big driving model on a computer on the comma's USB-C port. See [docs/jetlink](../docs/jetlink/README.md). |
| `ui/` | The comma 3X home screen, sidebar and onroad debug panels, with drawing helpers (`ui/lib/`). |
| `tools/` | Developer tools: the [UI simulation](tools/ui_sim/README.md) and the Companion demo settings generator. |
| `backend_switch.py` | Where the device sends drives: comma connect, Konik, or nowhere (offline). |
| `vendor/` | Third-party Python shipped with BluePilot. |
| `assets/` | Images and icons. |
| `tests/` | Repo-wide BluePilot checks (hooks, changelog, release metadata). |
