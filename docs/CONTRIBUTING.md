# Contributing to BluePilot

BluePilot is a Ford-focused fork of [sunnypilot](https://github.com/sunnypilot/sunnypilot), which is a fork of
[openpilot](https://github.com/commaai/openpilot). It steers and controls the speed of real cars, so the priorities
are safety, stability, quality and features, in that order ([SAFETY.md](SAFETY.md)).

Development is coordinated on GitHub and on the [BluePilot Discord](https://discord.gg/z8KAQ4qrkW). The project's
website is [bluepilot.dev](https://bluepilot.dev).

## Before you write code

1. **Find the right repo.** BluePilot is six repos, and Ford steering, Ford car code, the panda firmware and JetLink live outside this one. See
   [Where a change goes](#where-a-change-goes) below.
2. **Ask first for anything large.** Open an issue or ask on Discord before a new feature, a new process, new
  third-party code or a change to driving behavior. For a small, tested fix, link the issue when opening the PR.
3. **Send upstream fixes upstream.** A bug in sunnypilot's or openpilot's own code is fixed there, and reaches
   BluePilot with the next sync.

## Set up

Linux and macOS are supported; on Windows use WSL with Ubuntu 24.04. [tools/README.md](../tools/README.md) has the
detail.

```bash
git clone https://github.com/BluePilotDev/bluepilot.git
cd bluepilot
tools/op.sh setup          # submodules, Python dependencies, LFS files
source .venv/bin/activate
scons -u                   # build
```

The clone starts on `bp-dev`. Run the [required checks](CODING_STANDARDS.md#required-checks) locally before pushing.
To run a branch on a comma device, push it to your fork and install it from
`installer.comma.ai/<your GitHub user>/<branch>`.

## Requirements by type of change

- [Coding standards and tests](CODING_STANDARDS.md) cover code placement, upstream hooks, checks, and local validation.
- [Architecture](BLUEPILOT_ARCHITECTURE.md) maps the UI, the Companion's device side, and other components. For
  Companion work, also read the [backend guide](../bluepilot/backend/README.md).
- [Safety](SAFETY.md#driving-changes-in-bluepilot) covers driving changes and the evidence reviewers need.
- [Release operations](RELEASING.md) cover the changelog, version files, release branches, and tags.
- [AI policy](AI_POLICY.md) covers which tools can contribute, disclosure, and AI-assisted review. AI agents also
  follow [AGENTS.md](../AGENTS.md).
- [Security policy](../SECURITY.md) covers reporting a vulnerability privately. Do not open a public issue for one.

## Where a change goes

The public BluePilot project spans six repositories. Route changes to the repository that owns the code.

| The change touches | It belongs in | PR against |
|---|---|---|
| Ford steering: curvature and angle modes, the lateral CAN messages, lateral safety limits, lateral settings | [BluePilotDev/bluepilot-lateral](https://github.com/BluePilotDev/bluepilot-lateral) (the library) | `main` |
| Ford car code: longitudinal, cruise buttons, cluster and HUD messages, car state, fingerprints, Ford panda safety | [BluePilotDev/opendbc](https://github.com/BluePilotDev/opendbc), folder `opendbc/sunnypilot/car/ford/bluepilot/` | `bp-full` |
| Panda firmware outside the safety code: the board code in `panda/`, such as how the panda decides ignition | [BluePilotDev/bluepilot-panda](https://github.com/BluePilotDev/bluepilot-panda) | `bp-panda` |
| JetLink itself: its link code, server and installer. BluePilot's adapter and settings for it stay in this repo | [BluePilotDev/jetlink](https://github.com/BluePilotDev/jetlink) | `bp-jetlink` |
| CI workflow files shared with the sunnypilot + BluePilot-lateral build (`tests.yaml`, `bp-tests.yml`, `install-smoke.yml`) | [BluePilotDev/bp-sunnypilot](https://github.com/BluePilotDev/bp-sunnypilot) | `bp-sunnypilot` |
| Everything else: the BluePilot UI, the Companion's device side, settings, BluePilot processes, the openpilot side of a Ford feature | this repo | `bp-dev` |

How the pieces arrive here: `opendbc_repo` is a submodule pointing at one commit of BluePilotDev/opendbc `bp-full` (the
pin), which carries the library as its own nested submodule (`opendbc/bluepilot_lateral`, on the library's `release`
branch). `panda` points at one commit of BluePilotDev/bluepilot-panda `bp-panda`: sunnypilot's panda plus BluePilot's
board changes, built against the safety code in `opendbc_repo`. That fork has two branches: `master` is an untouched copy
of sunnypilot/panda that only the sync App updates, and `bp-panda` (its default branch) takes changes by pull request
only, with the `build` and `./test.sh (ubuntu-latest)` checks required. `jetlink_repo` points at one commit of
BluePilotDev/jetlink `bp-jetlink`, BluePilot's fork of zoompilot/jetlink. That fork's `zoompilot-main` is an untouched
copy of zoompilot's `main` that only the sync App updates. Sync jobs bring upstream in, as
[How code reaches each branch](#how-code-reaches-each-branch) describes; leave that to them. A fix for upstream's own
behavior goes to sunnypilot or comma (to zoompilot for JetLink), and reaches BluePilot through the sync.

Car code in opendbc never imports openpilot. A setting or value the car code needs is published to it from this repo,
so a Ford feature is often two PRs: see the next section.

### How code reaches each branch

Each layer of code has three public stages. Upstream changes enter only through these public branches.

| Layer | Upstream | Public integration | Public BluePilot |
|---|---|---|---|
| Lateral library | BluePilotDev/bluepilot-lateral `main`: BluePilot's own, no upstream | `release`, moved to each published library release | pinned by `bp-opendbc` and `bp-full` |
| Car code | BluePilotDev/opendbc `master`: an exact copy of sunnypilot's opendbc | `bp-opendbc`: sunnypilot's opendbc plus BluePilot's hooks and the library | `bp-full`: `bp-opendbc` plus BluePilot's Ford car code |
| Openpilot | BluePilotDev/bp-sunnypilot `sunnypilot-clean`: an exact copy of sunnypilot | `bp-sunnypilot`: sunnypilot plus Ford steering, pinning `bp-opendbc` | this repo's `bp-sunnypilot` (an exact copy), merged into `bp-dev`, which pins `bp-full` |

The exact-copy branches (`master`, `sunnypilot-clean`, BluePilotDev/jetlink's `zoompilot-main` and this repo's
`bp-sunnypilot`), BluePilotDev/opendbc's `sync/bp-sunnypilot-pin`, BluePilotDev/bluepilot-panda's `sync/sunnypilot-pin` and BluePilotDev/jetlink's
`sync/upstream-release` are written only by their sync jobs.
Every sync follows one flow (a sync PR, a bot review, a resolve PR when it conflicts), described once in
[Syncs](contributing/syncs.md). Six jobs move the code, in this order:

1. **Car code upstream sync** (nightly, BluePilotDev/opendbc). Fast-forwards `master` to sunnypilot's opendbc, then opens
   a sync PR into `bp-opendbc` and merges it on green, unless something holds it: the review says "Do not merge", the review is missing or could not read every diff in full while files overlap, or a required check failed or was canceled. A conflict waits for a maintainer's
   resolve PR.
2. **Openpilot upstream sync** (nightly, four hours after step 1, BluePilotDev/bp-sunnypilot). Fast-forwards
   `sunnypilot-clean` to sunnypilot, then opens a sync PR into `bp-sunnypilot`, with `opendbc_repo` at the `bp-opendbc`
   commit that carries sunnypilot's opendbc pin (the job sets it on its own resolve PR), and merges on green under the
   same rule. A conflict waits for a maintainer's resolve PR.
3. **public-sync** (checks every three hours, BluePilotDev/bp-sunnypilot). Copies `bp-sunnypilot` to this repo's
   `bp-sunnypilot`, only when every check on its tip is green and no sync is pending.
4. **Panda upstream sync** (scheduled, BluePilotDev/bluepilot-panda). Fast-forwards `master` to sunnypilot/panda,
   reads the `panda` pin from this repo's `bp-sunnypilot`, and opens a sync PR into `bp-panda` from the job's
   `sync/sunnypilot-pin` branch (at that pinned commit, never sunnypilot/panda's `master` tip). It merges on green under
   the same rule and then starts step 6. A conflict waits for a maintainer's resolve on `sync/resolve-bp-panda`.
5. **JetLink upstream sync** (scheduled, BluePilotDev/jetlink). Fast-forwards `zoompilot-main` to zoompilot/jetlink, and
   opens a sync PR into `bp-jetlink` from the job's `sync/upstream-release` branch (at zoompilot's latest release, never its
   `main` tip). It merges on green under the same rule and then starts step 6. A conflict waits for a maintainer's
   resolve on `sync/resolve-bp-jetlink`.
6. **bpx sync** (triggered by step 3, 4 or 5, this repo). Step 1: a sync PR in BluePilotDev/opendbc from the job's
   `sync/bp-sunnypilot-pin` branch (bp-sunnypilot's opendbc pin) into `bp-full`. Step 2, once `bp-full` has the pin: the
   sync PR from this repo's `bp-sunnypilot` into `bp-dev`, with `opendbc_repo` at the `bp-full` commit that has the pin and
   `panda` at the BluePilotDev/bluepilot-panda `bp-panda` commit that has bp-sunnypilot's panda pin (until `bp-panda` has
   it, step 2 pushes nothing and prints a notice on the run that links the panda sync PR), and `jetlink_repo` at the tip
   of BluePilotDev/jetlink `bp-jetlink`. The job sets those
   pins on `sync/resolve-bp-dev` with its own resolve PR and merges it on green, unless something holds it: the review says "Do not merge", the review is missing or could not read every diff in full while files overlap, or a required check failed or was canceled. A real
   conflict waits on the sync PR (`sync-conflict`) for a maintainer's resolve on `sync/resolve-bp-dev`. The job runs
   when bp-sunnypilot is published, after it merges step 1 itself, after step 4 or 5 merges, or by hand (Actions → bpx sync → Run workflow). After a maintainer merges
   `sync/resolve-bp-panda`, the panda fork's job starts it on its next run (scheduled or by hand). The JetLink fork's job
   starts it on every run (daily or by hand) while `bp-jetlink` has the latest release and `bp-dev`'s pin doesn't. After a
   maintainer merges a step 1 resolve or a fresh review clears a hold, nothing runs it until then.

A library release reaches the build separately: publishing it moves `release` and opens the pin-bump PRs in
BluePilotDev/opendbc and BluePilotDev/bp-sunnypilot.

Resolve an upstream conflict on its sync's resolve branch (`sync/resolve-<integration branch>`) with a resolve PR,
nowhere else: [a hand resolve](contributing/syncs.md#a-hand-resolve).

### Private safety work

Use private `ford-op` repositories for risky or experimental Ford control work (lateral or longitudinal safety)
that needs restricted review. UI and openpilot work goes straight to public `bp-dev`, even when it supports a private
control feature. Keep related branches, dependency pins, test artifacts, and validation evidence private.

Private work never takes upstream changes directly. It takes them from its public source after the public sync has
resolved them, so nobody resolves the same upstream change a second time in private.

To publish an approved change, cut a branch from the exact public branch you are publishing to, bring the feature's
commits over, and open public PRs in order: the library to `main`, the car code to `bp-full`, then the `opendbc_repo`
pin in `bp-dev`. Each PR carries public dependency pins and meets the [driving requirements](SAFETY.md#driving-changes-in-bluepilot).
Restate the drive evidence in public terms (route, car, device and logs a public reviewer can open) and leave out
links and references to private repositories, branches, issues and routes.

See [Private Ford control work](proposals/private-twin-sync.md).

## Submodule pins

A pin is the exact commit a submodule points at. Four pins are BluePilot's to move, and each must point at a commit
that is **already merged** into the branch below it:

| Pin | Set in | Must be a commit on |
|---|---|---|
| `opendbc_repo` | this repo: `bp-dev` and the `bp-X.Y` version branches | BluePilotDev/opendbc `bp-full` |
| `opendbc/bluepilot_lateral` (the library, inside opendbc) | BluePilotDev/opendbc: `bp-full` and `bp-opendbc` | BluePilotDev/bluepilot-lateral `main` |
| `panda` | this repo: `bp-dev` and the `bp-X.Y` version branches | BluePilotDev/bluepilot-panda `bp-panda` |
| `jetlink_repo` | this repo: `bp-dev` and the `bp-X.Y` version branches | BluePilotDev/jetlink `bp-jetlink` |

"On" means the branch tip or an earlier commit of that branch. The `opendbc_repo` rule covers both levels: the opendbc
commit you pin must be on `bp-full`, and the library commit inside it must be on the library's `main`.

**The rules:**

- **Merge from the bottom up:** the library PR, then the car-code PR, then the PR here. A pin moves only after the
  PR below it has merged.
- **Pin the merged commit, not the PR's head.** A squash merge makes a new commit, so the commit your branch was
  tested on is not the one on `bp-full`. After the merge, move the pin to the merge commit and push again.
- **Never merge a pin to a PR branch, a fork or a local commit.** That code has not passed its own repo's review and
  checks, the commit can disappear when the branch is rebased or deleted (installs and updates then fail), and a
  later sync can move the pin to the `bp-full` tip and silently remove the feature.
- **A test pin is fine in a draft PR.** That is how both halves are tested together. The PR leaves draft only after
  the pin is on a merged commit.
- **Don't move a pin your change doesn't need,** and never move one backward. A stale pin in your branch means your
  branch is behind: merge `bp-dev` in.
- **`panda` follows sunnypilot's panda through `bp-panda`.** When bp-sunnypilot moves its panda pin, the bpx sync
  job pins the `bp-panda` commit that contains the new upstream commit (keeping the current pin if it already has
  it). If `bp-panda` doesn't have it yet, the job pushes nothing and prints a notice on the run that links the open panda sync PR:
  BluePilotDev/bluepilot-panda's own `upstream sync` job brings exactly the sunnypilot panda commit bp-sunnypilot pins
  (not sunnypilot/panda's `master` tip) into `bp-panda` and starts the bpx sync once it merges. The sync PR that then
  moves `panda` says so (every device flashes new panda firmware); the move doesn't hold it. bp-sunnypilot itself keeps
  sunnypilot's own panda.
- **`jetlink_repo` follows the tip of `bp-jetlink`.** The bpx sync job moves it, in its own PR when nothing else changed,
  and never backward.
- **Every other submodule** (`msgq_repo`, `rednose_repo`, `teleoprtc_repo`, `tinygrad_repo`) is set by upstream and
  arrives through the sync.

**Check before you ask for review:**

```bash
git -C opendbc_repo fetch origin bp-full
git -C opendbc_repo merge-base --is-ancestor HEAD FETCH_HEAD && echo "pin is on bp-full"
git -C panda fetch https://github.com/BluePilotDev/bluepilot-panda.git bp-panda
git -C panda merge-base --is-ancestor HEAD FETCH_HEAD && echo "pin is on bp-panda"
git -C jetlink_repo fetch https://github.com/BluePilotDev/jetlink.git bp-jetlink
git -C jetlink_repo merge-base --is-ancestor HEAD FETCH_HEAD && echo "pin is on bp-jetlink"
```

CI runs the same check on every PR as the `submodule pins` job, for all four pins. Red means a pin is not on its
branch yet; the message names the pin and the branch.

## A Ford feature in two repos

Most Ford features have two halves: car code (reading or sending CAN) in BluePilotDev/opendbc, and an openpilot half here
(a setting, the UI, something that uses the data). They are two pull requests.

**Not sure how to split it, or don't have the second repo set up?** Open one pull request here with everything and
say so. A maintainer will split it. That is better than not sending it.

**The pin controls what runs.** Merging car code into `bp-full` leaves `bp-dev` on the previous pin until a
pull request or the [bpx sync](#how-code-reaches-each-branch) moves it
([details](CODING_STANDARDS.md#car-code-and-openpilot-integration)).

**The steps:**

1. **Car code first, to `bp-full`.** Write it so it does nothing new until the feature's setting is turned on: if
   the setting is missing, treat it as off, and don't publish any new data until it is on. This matters because the
   car code can reach `bp-dev` before your second pull request does.
2. **Then one pull request here** with the setting, the UI, the code that uses the data, **and the pin moved** to
   your merged `bp-full` commit. The feature switches on when this merges.

**Moving the pin** (step 2), from your branch in this repo:

```bash
cd opendbc_repo
git fetch origin bp-full && git checkout <your merged commit>
cd ..
git add opendbc_repo && git commit -m "opendbc_repo: <what it brings in>"
```

**Testing both halves together before anything merges:** push your car-code branch to BluePilotDev/opendbc, point
`opendbc_repo` at it the same way (`git fetch origin <your branch> && git checkout FETCH_HEAD`), and open the result
here as a draft pull request. CI runs the pair, and the branch can be installed on a device. Before it leaves draft,
the car code merges to `bp-full` and you move the pin to the merged commit.

Follow the [car code and openpilot integration rules](CODING_STANDARDS.md#car-code-and-openpilot-integration) for params and published data.

## Branches

- `bp-dev` is the default public integration branch and the source for new major and minor releases.
  Start routine work from `bp-dev` and open a PR back into it.
- `bp-X.Y` branches, such as `bp-7.1`, are created by the release job. A merge into one reaches its devices
  right away, so they take only complete patch PRs (the change, the version and its changes entry): fixes and small
  features, normally cherry-picked from `bp-dev`. Follow the [patch release guide](RELEASING.md#releasing-a-patch-721).
- `bp-current` tracks the newest stable release and is moved by the release job.
- `bp-sunnypilot` is an exact copy of BluePilotDev/bp-sunnypilot's `bp-sunnypilot`, written only by the
  [public-sync job](#how-code-reaches-each-branch). The bpx sync job merges it into `bp-dev`. It is also the upstream
  reference for the hook check.
- `bp-7.0` and older are frozen releases.

Use a topic branch or fork and a PR to update protected branches. Name topic branches
`<prefix>/<short-hyphenated-topic>`.

| Prefix | Use |
|---|---|
| `feat/` | New features or capabilities |
| `fix/` | Bug fixes and regressions |
| `docs/` | Documentation |
| `test/` | Test changes |
| `ci/` | CI and workflow changes |
| `refactor/` | Internal restructuring |
| `perf/` | Performance work |
| `chore/` | Maintenance and tooling |
| `backport/<version>/` | A patch for a supported version branch, such as `backport/7.1/fix-startup` |

Use the existing branch names for automated sync and release rehearsals.

## Release milestones

Use a GitHub milestone for each planned major or minor build, named for the release version, such as
`BluePilot 7.2.0` or `BluePilot 8.0.0`. Assign issues and PRs to a milestone once they are planned for
that release. Link related component PRs and the pins that bring them into BluePilot. Keep future-build
changes on topic branches until they belong in the next release scope.

Add scheduled public issues and their PRs to the [BluePilot Development project](https://github.com/orgs/BluePilotDev/projects/2).
Use the saved view for the target milestone. The milestone records the intended release scope and the
Project shows ownership, status, and blockers. An unscheduled issue can stay in the backlog until triage.

Follow the [release guide](RELEASING.md#release-scope) to verify the candidate and prepare the changelog.

## Pull requests

Open the PR against the branch in [Where a change goes](#where-a-change-goes) and fill in the
[PR template](../.github/pull_request_template.md). When using `gh pr create --body`, copy the template
sections into the description.

Link a BluePilot tracking issue in every PR. Use the GitHub **Development** sidebar, `Closes #123` if the
PR completes the issue, or `Refs #123` on its own line when the issue tracks several PRs. For release
work, assign both to the same [release milestone](#release-milestones) and Project. A release title tag
such as `[BP 8.0]` must match the milestone's major and minor version.

The **PR metadata** status verifies the issue link, release milestone, and [device impact](#device-impact).
Reviewers check Project assignment and confirm the declared devices against the change. The workflow
rechecks PR and issue edits and reconciles open PRs on a schedule. A maintainer can run **BluePilot PR
metadata** from the Actions tab and enter a PR number to recheck it.

To update a PR, merge its target branch into your branch. Preserve published branch history so review
comments and other contributors' checkouts still apply. Maintainers squash-merge routine PRs. Upstream
sync PRs use merge commits to preserve ancestry.

Keep VINs, home or work locations (addresses, coordinates, maps or video near them), license plates,
Wi-Fi names, keys, and tokens out of public PRs, issues, comments, and screenshots.

A pull request that gets merged has:

- **One purpose.** Split unrelated work. For changes past a few hundred lines, look for independent parts.
- **A description that says why**, what changes for users who leave the feature off, and how it was tested.
- **A `## Validation` checklist** at the end. Include the [required CI checks](CODING_STANDARDS.md#required-checks)
  on every PR. Add manual checks for the device, vehicle, and conditions affected by the change.
- **Physical validation where applicable.** Follow the [device and vehicle validation guide](CODING_STANDARDS.md#device-and-vehicle-validation)
  and the [driving requirements](SAFETY.md#driving-changes-in-bluepilot). Mark manual checks after completing them.
- **An author who can explain the change.** Follow the [AI policy](AI_POLICY.md) for testing and disclosure.

Keep formatting changes with the code they affect; no repo-wide reformatting. Keep BluePilot additions in BluePilot
files where possible. Do not weaken, skip or delete a test or lint rule to make a check pass. Review the validation
cost of risky changes before expanding scope.

### Device impact

Put one `Device impact: <value>` line in the PR description before marking it ready.
The metadata check applies to all ready PRs into `bp-dev`, including PRs opened before the template
changed. Drafts can leave the field blank.

| Value | When to use it |
|---|---|
| `C3X` | The change affects comma 3X only. |
| `C4` | The change affects comma four only. |
| `Both` | The change affects both devices, including changes to shared device behavior. |
| `None` | The change has no device impact, such as contributor documentation or CI maintenance with identical device outputs. |

The scope includes runtime behavior, UI, startup, install, and release packaging. Use it to select
[device validation](CODING_STANDARDS.md#device-and-vehicle-validation). Add a manual validation row for
each affected device when the change needs hardware verification, and record any result still pending.
All required CI checks apply to every scope.

GitHub device labels can support filtering or routing. For a user-facing release note specific to one
device, use the existing [release-note suffix](RELEASING.md#changelog-and-version-draft).

### Related pull requests

Search for related PRs before starting a change and check again before opening or reviewing a PR. Look at open
PRs, including drafts, and recently merged or closed PRs. Search by issue, behavior, and changed paths in the
owning repository and any component or upstream repository involved. Read the diffs to confirm the overlap.
If an open PR already addresses the same problem, coordinate there before opening another.

Link each materially related PR in the description and explain how it relates, such as `Related to #123`
for overlapping work, `Follow-up to #123` for an extension, or `Supersedes #123` for a replacement. Use
`Depends on #123` for a prerequisite and say what it supplies and what must land first. Use
`owner/repo#123` for public cross-repository references. Keep private references in private repositories.
Include the tracking issue link as well.

### Issue and PR titles

- For release integration issues and PRs, use `[BP <major>.<minor>] [<area>] <description>`, for example
  `[BP 8.0] [UI] Keep the parked camera preview in view on comma four`. Use one area tag and keep it
  consistent across an issue and its related PRs.
- Choose the area that best describes the change.

  | Tag | Area |
  |---|---|
  | `[Boot]` | Device startup, boot screens and spinner |
  | `[CI]` | Build and test workflows |
  | `[Companion]` | The BluePilot Companion phone app and its device service |
  | `[Docs]` | Documentation and contributor instructions |
  | `[Ford]` | Ford-specific behavior and vehicle data |
  | `[JetLink]` | JetLink, external models and host telemetry |
  | `[Maps]` | Map data, map processes and map overlays |
  | `[Release]` | Release metadata and packaging |
  | `[UI]` | Screens, controls and visual behavior |

- Describe the issue in plain language and classify it with labels such as `bug`, `enhancement`, `ui`, or
  `upstream`. Keep PR titles short enough to serve as squash commit subjects.
- Use the full release version for the milestone, for example `BluePilot 8.0.0`. Titles outside release
  integration can use an optional area prefix, for example `UI: fix startup progress on comma four`.

### Workflow review

Before marking a PR ready, verify the linked issue, owning repository, target branch, topic branch prefix,
device impact, and validation notes. For release integration, check that the issue and PR titles use matching
release and area tags, and that both have the target milestone and appear in the Project. Confirm any
release deferral with the maintainer before marking the PR ready.

Reviewers check these conventions before approval. Maintainers can correct titles, milestones, and Project
tracking, or ask the author to fix the branch, scope, or validation evidence.

### Proposed docs-only auto-merge

See the [docs-only auto-merge proposal](proposals/docs-only-auto-merge.md).

## Contributing without code

* Report bugs with the [bug report form](https://github.com/BluePilotDev/bluepilot/issues/new/choose). It asks for
  your car, model year, device, BluePilot version and, for a driving problem, the route. Check for an existing issue
  first and add to it.
* Ask questions and suggest ideas in [Discussions](https://github.com/BluePilotDev/bluepilot/discussions) or on
  Discord before opening a feature request.
* Report a vulnerability privately, as the [security policy](../SECURITY.md) describes.
* Test a new build before it is released and report what you find. Owners of Fords the maintainers don't drive are
  the only way those cars get checked.

## Thanks

BluePilot exists because comma and sunnypilot publish their work. Improvements that help every car belong upstream
with them.
