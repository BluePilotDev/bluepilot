#!/usr/bin/env bash
# Archive the Companion iOS app for TestFlight.
#
#   BP_IOS_TEAM=<team id> scripts/ios-testflight.sh            # archive and export an .ipa
#   BP_IOS_TEAM=<team id> scripts/ios-testflight.sh --upload   # archive and upload to App Store Connect
#
# Builds are for internal TestFlight testers only: App Store Connect never lets them go
# to external testers or App Review. Add --app-store for a build that can.
#
# Each run gets a new build number (UTC date and time, such as 202612111530) unless
# BP_IOS_BUILD is set. Signing is automatic: Xcode must be signed in to an account
# on the team, and creates the distribution certificate and profile if needed.
set -euo pipefail

cd "$(dirname "$0")/.."

destination=export
internal=true
for arg in "$@"; do
  case "$arg" in
    --upload) destination=upload ;;
    --app-store) internal=false ;;
    *) echo "usage: $0 [--upload] [--app-store]" >&2; exit 2 ;;
  esac
done

team="${BP_IOS_TEAM:?Set BP_IOS_TEAM to the Apple Developer team ID that owns dev.bluepilot.companion}"
build="${BP_IOS_BUILD:-$(date -u +%Y%m%d%H%M)}"
export DEVELOPER_DIR="${DEVELOPER_DIR:-/Applications/Xcode.app/Contents/Developer}"

out="ios/App/output/$build"
options="$out/ExportOptions.plist"
mkdir -p "$out"
# The archive ends up where Xcode's own Product > Archive puts archives, so the Organizer lists each
# build once. The Organizer reads an archive's name only when the archive first appears there, so it
# is built and named in $out first, then moved into that folder.
archive="$out/BluePilot Companion $build.xcarchive"
archives="$HOME/Library/Developer/Xcode/Archives/$(date +%Y-%m-%d)"

npm run sync

xcodebuild \
  -project ios/App/App.xcodeproj \
  -scheme App \
  -configuration Release \
  -destination 'generic/platform=iOS' \
  -archivePath "$archive" \
  -allowProvisioningUpdates \
  DEVELOPMENT_TEAM="$team" \
  CURRENT_PROJECT_VERSION="$build" \
  archive

# xcodebuild names the archive after the scheme ("App"); Xcode's Organizer lists it by this name.
plutil -replace Name -string "BluePilot Companion" "$archive/Info.plist"
mkdir -p "$archives"
mv "$archive" "$archives/"
archive="$archives/$(basename "$archive")"

cat > "$options" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
	<key>method</key>
	<string>app-store-connect</string>
	<key>destination</key>
	<string>$destination</string>
	<key>teamID</key>
	<string>$team</string>
	<key>signingStyle</key>
	<string>automatic</string>
	<key>manageAppVersionAndBuildNumber</key>
	<false/>
	<key>uploadSymbols</key>
	<true/>
	<key>testFlightInternalTestingOnly</key>
	<$internal/>
</dict>
</plist>
EOF

xcodebuild \
  -exportArchive \
  -archivePath "$archive" \
  -exportPath "$out" \
  -exportOptionsPlist "$options" \
  -allowProvisioningUpdates

if [ "$destination" = upload ]; then
  echo "Uploaded build $build. It shows in App Store Connect under TestFlight once processing finishes."
else
  echo "Exported build $build to $out. Upload the .ipa with Transporter, or run again with --upload."
  echo "The archive is in Xcode's Organizer as BluePilot Companion, build $build."
fi
