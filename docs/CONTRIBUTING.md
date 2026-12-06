# Contributing to BluePilot

BluePilot is a Ford-focused fork of [sunnypilot](https://github.com/sunnypilot/sunnypilot), which is a fork of
[openpilot](https://github.com/commaai/openpilot). It steers and controls the speed of real cars, so the priorities
are safety, stability, quality and features, in that order ([SAFETY.md](SAFETY.md)).

Development is coordinated on GitHub and on the [BluePilot Discord](https://discord.gg/z8KAQ4qrkW). The project's
website is [bluepilot.dev](https://bluepilot.dev).

## Before you write code

1. **Find the right repo.** BluePilot is four repos, and Ford steering and Ford car code live outside this one. See
   [Where a change goes](#where-a-change-goes) below.
2. **Ask first for anything large.** Open an issue or ask on Discord before a new feature, a new process, new
  third-party code or a change to driving behavior. For a small, tested fix, link the issue when opening the PR.
3. **Send upstream fixes upstream.** A bug in sunnypilot's or openpilot's own code is fixed there, and reaches
   BluePilot with the next sync.

## Requirements by type of change

- [Coding standards and tests](CODING_STANDARDS.md) cover code placement, upstream hooks, checks, and local validation.
- [Architecture](BLUEPILOT_ARCHITECTURE.md) maps the UI, portal, and other components. For portal work, also read the
  [backend guide](../bluepilot/backend/README.md) and [web guide](../bluepilot/web/README.md).
- [Safety](SAFETY.md#driving-changes-in-bluepilot) covers driving changes and the evidence reviewers need.
- [Release operations](RELEASING.md) cover the changelog, version files, release branches, and tags.
- [AI policy](AI_POLICY.md) covers which tools can contribute, disclosure, and AI-assisted review.

## Where a change goes

The public BluePilot project spans four repositories. Route changes to the repository that owns the code.

| The change touches | It belongs in | PR against |
|---|---|---|
| Ford steering: curvature and angle modes, the lateral CAN messages, lateral safety limits, lateral settings | [BluePilotDev/bluepilot-lateral](https://github.com/BluePilotDev/bluepilot-lateral) (the library) | `main` |
| Ford car code: longitudinal, cruise buttons, cluster and HUD messages, car state, fingerprints, Ford panda safety | [ford-op/opendbc](https://github.com/ford-op/opendbc), folder `opendbc/sunnypilot/car/ford/bluepilot/` | `bp-full` |
| CI workflow files shared with the sunnypilot + BluePilot-lateral build (`tests.yaml`, `bp-tests.yml`, `install-smoke.yml`) | [ford-op/bp-sunnypilot](https://github.com/ford-op/bp-sunnypilot) | `bp-sunnypilot` |
| Everything else: the BluePilot UI, the portal, settings, BluePilot processes, the openpilot side of a Ford feature | this repo | `bp-dev` |

How the pieces arrive here: `opendbc_repo` is a submodule pointing at one commit of ford-op/opendbc `bp-full` (the
pin), which carries the library as its own nested submodule (`opendbc/bluepilot_lateral`). A sync job merges upstream
sunnypilot; leave that to it. A fix for upstream's own behavior goes to sunnypilot or comma, and reaches BluePilot
through the sync.

Car code in opendbc never imports openpilot. A setting or value the car code needs is published to it from this repo,
so a Ford feature is often two PRs: see the next section.

### Private safety work

Use private `ford-op` repositories for risky or experimental lateral or longitudinal safety work that needs
restricted review. Keep related branches, dependency pins, test artifacts, and validation evidence private.
Use the public repositories in the routing table for routine development. To publish an approved change from
private work, start from a clean public base and open a normal PR in the owning repository with the approved
changes, public dependency pins, and the applicable safety validation.

## A Ford feature in two repos

Most Ford features have two halves: car code (reading or sending CAN) in ford-op/opendbc, and an openpilot half here
(a setting, the UI, something that uses the data). They are two pull requests.

**Not sure how to split it, or don't have the second repo set up?** Open one pull request here with everything and
say so. A maintainer will split it. That is better than not sending it.

**The pin controls what runs.** Merging car code into `bp-full` leaves `bp-dev` on the previous pin until a
pull request or the [upstream sync](CODING_STANDARDS.md#car-code-and-openpilot-integration) moves it.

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

**Testing both halves together before anything merges:** push your car-code branch to ford-op/opendbc, point
`opendbc_repo` at it the same way (`git fetch origin <your branch> && git checkout FETCH_HEAD`), and open the result
here as a draft pull request. CI runs the pair, and the branch can be installed on a device. Before it leaves draft,
the car code merges to `bp-full` and you move the pin to the merged commit.

Follow the [car code and openpilot integration rules](CODING_STANDARDS.md#car-code-and-openpilot-integration) for params and published data.

## Branches

- `bp-dev` is the default public integration branch and the source for new major and minor releases.
  Start routine work from `bp-dev` and open a PR back into it.
- `bp-X.Y` branches, such as `bp-7.1`, are created by the release job. They take patch PRs that cherry-pick
  fixes already on `bp-dev`. Follow the [patch release guide](RELEASING.md#releasing-a-patch-721).
- `bp-current` tracks the newest stable release and is moved by the release job.
- `bp-sunnypilot` is an automated mirror of ford-op/bp-sunnypilot and the upstream reference for the hook check.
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
| `backport/<version>/` | A fix for a supported version branch, such as `backport/7.1/fix-startup` |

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
sections into the description. For environment setup, see [tools/](../tools/).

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

Keep formatting changes with the code they affect. Keep BluePilot additions in BluePilot files where possible.
Keep existing tests and lint rules in place. Review the validation cost of risky changes before expanding scope.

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
  | `[Docs]` | Documentation and contributor instructions |
  | `[Ford]` | Ford-specific behavior and vehicle data |
  | `[JetLink]` | JetLink, external models and host telemetry |
  | `[Maps]` | Map data, map processes and map overlays |
  | `[Portal]` | BluePilot web portal and its backend |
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

This is a proposal. Activation requires a separate maintainer decision. Start with a dry run that reports
which PRs qualify and why.

- Limit eligibility to ready PRs from this repository into `bp-dev`, submitted by an explicitly approved
  GitHub account or App. A maintainer or trusted App can nominate a PR with `automerge:docs`. Verify the
  author and changed paths independently of titles, branch names, and labels.
- Allow only explicitly listed, low-risk documentation paths. Keep the contributor requirements, agent instructions, safety and release policy, CI, dependency pins, and
  driving code on the manual review path.
- Require all branch protection checks to pass for the current candidate and honor branch protection and
  required reviews. A scoped App would recheck eligibility against the latest base and head immediately
  before squash-merging with a matching head SHA.

## Contributing without code

* Report bugs in [GitHub issues](https://github.com/BluePilotDev/bluepilot/issues) with your car, model year, device,
  BluePilot version and, for a driving problem, the route.
* Test a new build before it is released and report what you find. Owners of Fords the maintainers don't drive are
  the only way those cars get checked.

## Thanks

BluePilot exists because comma and sunnypilot publish their work. Improvements that help every car belong upstream
with them.
