## What and why

<!-- Explain the change and its purpose. Link the tracking issue with Closes #123 or Refs #123.
     Search for related PRs and link relevant matches here. Explain the relationship and identify any prerequisite PRs.
     For scheduled public work, assign the release milestone and BluePilot Development project to the issue and PR. -->

Device impact:
<!-- Fill in the line above with one value: C3X, C4, Both, or None. Use the scope of the actual device change. -->

## With the feature off

<!-- What changes for a user who leaves this off, or who doesn't have the car or device it is for.
     Write "Nothing changes." if that is true. A change to what the car does is off by default unless it fixes
     existing behavior. -->

## How it was tested

<!-- Driving changes: the car, the device, the route, and what the logs show. Say what was and wasn't driven.
     UI or device changes: report the outcome for every device listed in Device impact.
     Include the vehicle and network conditions when they affect the outcome.
     Delete what doesn't apply. -->

## Release note

<!-- For a user-facing change: one short line for owners, as it would read in the Recent Changes dialog
     (docs/RELEASING.md#bluepilot-changelog-format). Add |C3X or |C4 for a one-device note. Delete otherwise. -->

## Screenshots

<!-- For UI changes; delete otherwise. Screenshots here are public: no VIN, home location, map near your home,
     license plates, Wi-Fi names or keys. -->

## AI disclosure

<!-- Which AI tools helped, if any, and with what (docs/AI_POLICY.md). Commits carry an `Assisted-by:` line. -->

## Validation

<!-- CI updates the standard boxes below. Add and tick any device or drive checks after you run them. -->

- [ ] build release
- [ ] static analysis
- [ ] unit tests
- [ ] process replay
- [ ] install smoke
- [ ] bluepilot-hooks
- [ ] PR metadata
