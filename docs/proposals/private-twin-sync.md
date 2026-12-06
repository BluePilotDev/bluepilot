# Proposal: private twin sync

Status: proposed, not active. The private repositories below do not exist yet. Nothing here applies until a maintainer
sets them up and the [contributor requirements](../CONTRIBUTING.md#private-safety-work) say so. Until then, follow
[Private safety work](../CONTRIBUTING.md#private-safety-work).

This adds a fifth step to the four in [How code reaches each branch](../CONTRIBUTING.md#how-code-reaches-each-branch):
a private twin for each public BluePilot repository, kept current by a nightly job. Steps 1 to 4 run today; the twins
and step 5 are the proposal.

## Why

Private Ford control work today lives in ford-op/bluepilot-clean, which holds its three parts as branches cut once
from fixed public commits: BluePilot `bp-7.1-dev` `fc0b77e5e`, ford-op/opendbc `e80aa6cb` and bluepilot-lateral
`f267286` ([design decision 2.12](../ford-lateral/agent/DEVELOPER_GUIDE.md#2-12)). No job moves those branches
forward, so they drift from public: the build runs AGNOS 19.9 while `bp-dev` runs 18.5, and bringing it current means
resolving every upstream change since 7.1 by hand, a second time, in private. Publishing from it means rebuilding each
change on a public base it no longer shares.

The twins avoid that. Each one tracks its public source nightly, so private work sits at most one night behind public,
upstream changes arrive already resolved, and a private feature applies to public unchanged.

## The twins

| Public source | Private twin | Copy branch | Working branch |
|---|---|---|---|
| BluePilotDev/bluepilot-lateral `main` | ford-op/bluepilot-lateral-private | `bp-lateral` | `bp-lat-private` |
| ford-op/opendbc `bp-full` | ford-op/opendbc-private | `bp-full` | `bp-full-private` |
| BluePilotDev/bluepilot `bp-dev` | ford-op/bluepilot-private | `bp-dev` | `bp-dev-private` |

Each twin has two branches. The copy branch is an untouched copy of its public source, written only by the sync job.
The working branch is that copy plus the private features; people merge into it by PR from feature branches.

## Step 5: private sync

Nightly, library first. The job copies library `main`, `bp-full` and `bp-dev` onto the copy branch in each twin, then
opens a sync PR from the copy branch into the twin's working branch. It sets each twin's pin to the twin below it:
bluepilot-private pins opendbc-private, which pins bluepilot-lateral-private. A conflict opens one issue for the owner
of the private feature.

Upstream changes enter only through the public branches. The twins receive them already resolved, one night later, so
nobody resolves an upstream change a second time in private.

## Rules the design depends on

- UI and openpilot work goes straight to public `bp-dev`. A check in bluepilot-private rejects changes outside the Ford
  control files.
- The twins keep the public layout, hook list and checks, so a private feature applies to public unchanged.
- To publish, cut a branch from the twin's copy branch, bring the feature's commits over, and open public PRs in
  order: the library to `main`, then `bp-full`, then the `bp-dev` pin. The next night's sync brings the published
  change back into the twin.

## Setup considerations

- **Moving off bluepilot-clean.** Its features move to the twins' working branches as PRs on top of the current
  public code, not as a merge of the old branches. The tester install guides ([INSTALL.md](../ford-lateral/INSTALL.md),
  [MOVING_TO_MAIN.md](../ford-lateral/MOVING_TO_MAIN.md)) and the comma deploy key then point at the twins.

- **PR metadata check.** `bp-dev` requires a tracking issue, a release milestone and a device impact line on every
  PR. bluepilot-private receives that workflow with the nightly copy, but the public milestones and project board
  don't exist there. Switch the check off in the private repo, or point it at private equivalents.
- **Drive evidence when publishing.** The public [driving requirements](../SAFETY.md#driving-changes-in-bluepilot)
  ask for route, car, device and log evidence on a driving change, while private evidence stays private. Each publish
  PR restates the drive in public terms, with no links back to the private repos.
