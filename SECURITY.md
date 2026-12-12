# Security Policy

BluePilot runs on a device connected to a car's CAN buses and to the owner's network. A vulnerability can put a car,
an account or a network at risk, so report it privately.

## Reporting a vulnerability

Report it through [GitHub's private vulnerability reporting](https://github.com/BluePilotDev/bluepilot/security/advisories/new)
for this repository. Do not open a public issue, PR or Discussion, and do not post it on Discord.

Include:

- the BluePilot version or commit, and the device (comma 3X or comma four);
- what an attacker needs: physical access, the same Wi-Fi or hotspot, a crafted route or file, or nothing;
- the steps to reproduce it and what it lets the attacker do;
- for anything that affects driving, the car and a route if you have one.

Leave VINs, home locations and keys out of the report unless the vulnerability is about them.

## Where a report goes

| The vulnerability is in | Report it to |
|---|---|
| BluePilot's code in this repo: the UI, the Companion app and its device service, BluePilot processes, crash reporting | this repo, as above |
| Ford steering ([bluepilot-lateral](https://github.com/BluePilotDev/bluepilot-lateral)) or BluePilot's Ford car code and panda safety ([ford-op/opendbc](https://github.com/ford-op/opendbc)) | this repo, as above; the maintainers route it |
| sunnypilot's own code | [sunnypilot](https://github.com/sunnypilot/sunnypilot/security) |
| openpilot, panda, AGNOS or comma's servers | comma: `security@comma.ai` |

If you are not sure which, report it here.

## Supported versions

Fixes land on `bp-dev` and ship as a patch to the newest release (`bp-current`). Older `bp-X.Y` branches get a fix
only when a maintainer decides the risk warrants it.
