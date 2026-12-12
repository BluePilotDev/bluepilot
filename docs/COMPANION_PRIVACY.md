# BluePilot Companion privacy policy

Effective 12 December 2026.

BluePilot Companion is the phone app for a comma device running BluePilot. This policy covers the app on iOS and
Android.

## What we collect

Nothing. The BluePilot project runs no server for the app, and the app contains no analytics, advertising, crash
reporting or tracking code. No data from the app is sent to the BluePilot project or its developers.

## What stays between your phone and your comma

The app talks directly to your comma over Bluetooth or your local Wi-Fi network. Settings, diagnostics, camera views
and recordings move only between the phone and the comma. Pairing keys and downloaded clips are kept on the phone. A
video is saved to Photos only when you choose to save it.

## Services the app contacts for you

Some features ask another company's server for data. These requests go straight from your phone to that service, and
the BluePilot project does not see them. Each service's own privacy policy applies to what it receives.

- **comma** (`api.comma.ai` and comma's video storage): only if you sign in to your comma account in the app, so it
  can list and play your drives. Your comma sign-in is kept in the phone's secure storage on that device only.
  Signing out in the app removes it.
- **Ford** (`build.ford.com`): to show a picture of your car, the app sends the VIN your comma reports for a Ford
  vehicle to Ford's vehicle configurator, once per VIN. The picture is kept on the phone.
- **GitHub** (`raw.githubusercontent.com`): to list the offline map regions you can choose, the app downloads the
  public region list from the openpilot-mapd project. No personal data is sent.

Like any internet request, these requests show the service your phone's IP address.

## Permissions

- **Bluetooth and local network:** to find and connect to your comma.
- **Camera:** to scan the pairing code on your comma's screen. Camera images are not stored or sent anywhere.
- **Photos (add only):** to save a video from your comma when you choose to.

## Children

The app is not directed at children under 13 and collects no data from anyone.

## Removing your data

Deleting the app removes everything it kept on the phone. Data on your comma stays there until you delete it on the
comma. Data in your comma account is managed by comma.

## Changes

Changes to this policy are made on this page with a new effective date. The page's history on GitHub shows every
change.

## Contact

Open an issue at [github.com/BluePilotDev/bluepilot/issues](https://github.com/BluePilotDev/bluepilot/issues).
