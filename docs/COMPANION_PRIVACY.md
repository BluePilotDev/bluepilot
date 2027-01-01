# BluePilot Companion privacy policy

Updated 28 December 2026.

BluePilot Companion is the phone app for a comma device running BluePilot. This policy covers the app on iOS and
Android.

## What we collect

Nothing. The BluePilot project runs no server for the app, and the app contains no analytics, advertising, crash
reporting or tracking code. No data from the app is sent to the BluePilot project or its developers.

## What stays between your phone and your comma

The app talks directly to your comma over Bluetooth, your local Wi-Fi network or the comma's own Wi-Fi hotspot.
The app keeps pairing keys and downloaded clips on the phone. It saves a video to Photos only when you choose
to save it. The optional iCloud and comma connect features below let you copy recordings outside this connection.

**Offline maps** are downloaded by the comma. If you choose **Copy to BP View**, the parked comma sends its
downloaded road tiles to the paired phone over local Wi-Fi. The phone prepares and stores the roads locally.
Copying the tiles does not send your position to a map service. Removing one copy leaves the other in place.
Apple Maps and the online region list are described below.

**CAN discovery** is optional. While the vehicle is stationary in Park, the comma compares received vehicle
messages with actions you take during the guide. It sends the paired phone prompts, capture status and matching
signal details over Bluetooth. Compatible devices also send the timing of unique signal changes and a
vehicle identifier derived by hashing the current vehicle's VIN, manufacturer, platform and configuration.
This identifier can link captures of the same vehicle. The original VIN and raw messages stay off the
discovery link. The comma keeps these results in memory and its normal drive logging is unchanged.
If you choose Save capture, the phone stores the named signal and its metadata. Playback runs on the phone
and requires a current vehicle and message check. The comma continues checking reception of the required
messages during playback. Delete a capture in Saved captures.

With discovery enabled, the iPhone makes capture names and record IDs available to the Shortcuts picker.
Companion excludes its local picker index from backups. Choose a name you are comfortable showing in
Shortcuts and Siri. The picker receives no vehicle identifier, CAN fields or timing. Running the action
opens the phone app and sends the saved bus, message ID and payload length to the paired comma over
Bluetooth. The app checks the vehicle identifier and the comma checks reception in Park. For event-driven
captures, the app and comma also exchange three reference IDs and their lengths. You can allow playback
on this phone while the event ID is silent if those three messages are arriving. This choice stays on
the phone. The passive check does not read button values or send a command to the vehicle.

For automatic signal descriptions, your comma checks its installed definitions for the vehicle manufacturer.
During discovery it already has the matching message IDs. For a downloaded drive, the app sends the recorded
manufacturer, selected message ID and payload length to the paired parked comma over Bluetooth or local Wi-Fi.
The comma returns matching definitions and their file names. Search terms and manually chosen files remain on
the phone. Automatic lookup uses no outside service.

**Remote access** is off until you turn it on. When it is on, your comma, not the app, joins your own Tailscale
network, and the app reaches the parked comma over it through the Tailscale app on your phone. The app sends nothing to
Tailscale itself: the Tailscale sign-in page opens in your browser. Tailscale's own privacy policy covers your
Tailscale account.

## iCloud

Only the iPhone and iPad app uses iCloud, and only for the items you turn on. Each one is off until you turn it on, in
the setup guide or App settings › iCloud, and the choice applies to that phone or iPad only:

- **Phone settings:** the app's theme, haptics, BP view's look and launch choice, console preferences and snippets, and
  the screen mirroring choice.
- **Network settings:** Auto-connect to hotspots and Wi-Fi for parked controls.
- **Comma settings backups:** the backups of your comma's settings that you save in the app.
- **CAN captures** includes your capture names, dates, hashed vehicle identifier, signal positions, timing
  and match details, including the reference IDs and lengths for event-driven captures. You can also opt
  in when naming a capture. Deleting a synced item replaces it with a
  small file containing its random ID, format version and deletion flag to notify other devices.
- **Pinned routes:** every file of each drive you pin on your comma: the videos from its road cameras, the video from
  its driver-facing camera if your comma records one (it shows the people in the front seats), and the drive's logs,
  which include GPS positions and data from your car. The app copies them from your parked comma over its hotspot or
  your local Wi-Fi, never over remote access, into a folder named after your comma.

They go to your own iCloud account: settings to iCloud's key-value storage, files to the BluePilot Companion folder in
iCloud Drive. Apple stores them under its iCloud terms and privacy policy. The BluePilot project has no access to them.

A video you saved in the app goes to iCloud only when you choose **Export to iCloud** for that video. Pairing keys,
your comma account sign-in, comma addresses and the app's CarPlay setup never go to iCloud.

Turning an item off stops syncing it. What is already in iCloud stays there until you delete it in the Files app or in
your Apple account's iCloud settings. When you unpin a drive, or delete a pinned drive from the comma, the app asks
whether to keep its copy in iCloud or remove it. For each comma, you choose whether the phone keeps its own copy of
pinned files once they are in iCloud.

## Your location

Only the iPhone app uses your location, only for BP view, and only with your permission while you use the app. It
watches your location only while one of these is in use:

- **Apple Maps under the rendered road**, to draw the area around you.
- **The destination search or a route**, to find places near you and follow the route you choose.
- **Offline map roads**, to line up the roads saved on your phone with the live camera picture or the rendered road.
- **The compass**, to show your direction of travel.

Offline map roads and the compass are off until you turn them on. Both work on the phone and send your location to no
one, Apple included. While the app has your position for the map, a route or offline map roads, the rendered road can
also match its sky to the sun where you are. That is worked out on the phone too.

The app does not save your location and never sends it to your comma or to the BluePilot project. To draw the map and
find routes it uses Apple Maps, which receives what is listed under Apple below. Your last few destinations are kept
on the phone.

The Android app never reads your location. Android 12 and earlier require the location permission for the app to look
for your comma over Bluetooth (Android 11 and earlier) and to join the comma's Wi-Fi hotspot (Android 10 to 12), and
the app asks for it only for that.

## Notifications

Every notification is off until you turn it on in App settings › Notifications. The phone asks for your permission the
first time you turn one on. The phone posts them itself: no server sends them, and nothing leaves the phone to make
one. The app can tell you that a transfer finished or failed, that transfers are waiting (iPhone and iPad), that a
BluePilot update is ready, that your comma's storage is nearly full, and that a drive ended with alerts. The app
reads your comma only while it is running, so a notification says only what the app itself learned.

A lock screen shows a notification to anyone holding the phone. The text names no drive, place, vehicle or network.
The phone keeps your choices and which update and storage reminders it has already posted. They are not copied to
iCloud.

## Unlock before changing settings

**Unlock to change comma settings** is off until you turn it on in App settings › Privacy. With it on, the phone asks
for Face ID, Touch ID or your passcode (on Android, your fingerprint, face or screen lock) before the app changes a
setting on your parked comma: once each time you open the app, and again to turn the lock on or off. The phone does
the check itself. The app learns only whether it passed. It never receives your face, fingerprint or passcode, and it
sends nothing about the check to your comma or anywhere else. The phone keeps only whether the lock is on. That choice
is not copied to iCloud.

## Services the app contacts for you

Some features ask another company's server for data. These requests go straight from your phone to that service, and
the BluePilot project does not see them. Each service's own privacy policy applies to what it receives.

- **comma** (`api.comma.ai` and comma’s video storage): signing in enables drive browsing, playback,
  downloads and upload requests. The phone keeps the sign-in in secure storage until you sign out.
  If you request an upload, the app sends comma the device and recording file identifiers. The comma sends
  the selected originals directly to comma connect on an unmetered connection. Logs can contain location
  and vehicle data. Driver video requires separate confirmation and may show people inside the car.
  Anyone with access to the drive may be able to see the uploaded files. Signing out of the app does
  not cancel accepted requests.
- **Ford** (`build.ford.com`): to show a picture of your car, the app sends the VIN your comma reports for a Ford
  vehicle to Ford's vehicle configurator the first time the phone sees that VIN, and again after a day if Ford had no
  picture for it. The pictures are kept on the phone.
- **GitHub** (`raw.githubusercontent.com`): to list the offline map regions you can choose, the app downloads the
  public region list from the openpilot-mapd project. No personal data is sent.
- **Apple** (iCloud, iPhone and iPad): only the items you turn on, as described under iCloud above.
- **Apple** (Apple Maps, iPhone only): BP view's map and navigation and the maps of your drives use Apple's MapKit,
  which sends Apple:
  - the area around your position, for the map under the rendered road;
  - what you type or paste into the destination search, or an address you send to BP view from another app, with the
    area around you to search in;
  - your position and your destination, to find a route, to find a new one when you leave it, and about every two
    minutes for a fresh arrival time;
  - the area a drive covers, when you open one of your drives. The drive's own trace is drawn on the phone.

Like any internet request, these requests show the service your phone's IP address.

## Permissions

- **Bluetooth, local network and nearby Wi-Fi devices:** to find your comma, connect to it and join its Wi-Fi hotspot.
- **Location (iPhone, while using the app):** for BP view's map, navigation, offline map roads and compass, as described
  above.
- **Location (Android 12 and earlier):** Android requires it for the Bluetooth search and the hotspot join. The app
  does not read your location.
- **Camera:** to scan the pairing code on your comma's screen. Camera images are not stored or sent anywhere.
- **Photos (add only):** to save a video from your comma when you choose to.
- **Paste (iPhone):** BP view can tell that you copied an address without reading it, and reads it only when you tap
  it. iOS may ask you to allow the paste.
- **Notifications:** to post the notifications you turn on, as described above.
- **Face ID (iPhone and iPad):** for the unlock before the app changes a setting on your comma, if you turn that on.
  Android shows no permission question for its unlock.

You can turn any of these off in the phone's settings. Only the feature that needs it stops working.

## Children

The app is not directed at children under 13 and collects no data from anyone.

## Removing your data

Deleting the app removes everything it kept on the phone. Data on your comma stays there until you delete it on the
comma. Data in your comma account is managed by comma. Copies in your iCloud stay there until you delete them in the
Files app or in your Apple account's iCloud settings.

## Changes

Changes to this policy are made on this page with a new effective date. The page's history on GitHub shows every
change.

## Contact

Open an issue at [github.com/BluePilotDev/bluepilot/issues](https://github.com/BluePilotDev/bluepilot/issues).
