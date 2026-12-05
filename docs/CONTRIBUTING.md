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
   third-party code or a change to driving behavior. A small, tested fix needs no discussion.
3. **Send upstream fixes upstream.** A bug in sunnypilot's or openpilot's own code is fixed there, and reaches
   BluePilot with the next sync.

Two pages to read once:

* [How BluePilot is put together](BLUEPILOT_ARCHITECTURE.md): the layers, the UI, the portal, and where to start
  for common changes.
* [AGENTS.md](../AGENTS.md): the working rules for people and AI agents: where code goes, how to change an upstream
  file, the tests, and the mistakes that have already cost someone a PR.

## Where a change goes

| The change touches | Repo | Open the pull request against |
|---|---|---|
| Ford steering: curvature and angle modes, steering messages, steering safety limits, steering settings | [BluePilotDev/bluepilot-lateral](https://github.com/BluePilotDev/bluepilot-lateral) | `main` |
| Ford car code: speed control, cruise buttons, cluster and HUD messages, car state, fingerprints, Ford panda safety | [ford-op/opendbc](https://github.com/ford-op/opendbc), folder `opendbc/sunnypilot/car/ford/bluepilot/` | `bp-full` |
| Everything else: the UI, the portal, settings, BluePilot's own processes, the openpilot side of a Ford feature | this repo | `bp-dev` |

In this repo the car code appears as the folder `opendbc_repo`. It is a git submodule: a pointer (the **pin**) to one
commit of ford-op/opendbc `bp-full`. Editing files inside it here does nothing lasting; the change has to be made in
ford-op/opendbc.

## A Ford feature in two repos

Most Ford features have two halves: car code (reading or sending CAN) in ford-op/opendbc, and an openpilot half here
(a setting, the UI, something that uses the data). They are two pull requests.

**Not sure how to split it, or don't have the second repo set up?** Open one pull request here with everything and
say so. A maintainer will split it. That is better than not sending it.

**The thing that surprises people:** merging car code into `bp-full` does not change what `bp-dev` runs. `bp-dev`
keeps running the pinned commit until a pull request here moves the pin.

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

**Settings (params) without a boot loop:**

* Every setting is declared in `openpilot/common/params_keys.h`. Reading or writing a name that isn't declared
  raises an error that stops the process, and at start-up that leaves the device on the boot logo.
* Car code never reads settings itself. It lists the names it wants, and openpilot passes the values in. A name that
  isn't declared yet is skipped, so car code merged ahead of its setting is safe as long as it treats "missing" as
  off.
* Data going the other way is stricter: a new value the car code publishes needs a matching field in
  `openpilot/cereal/custom.capnp` on `bp-dev`, or the `card` process stops. Add the field in the same pull request
  that moves the pin, and keep the car code quiet until its setting is on.

The exact files and the reasons are in [AGENTS.md](../AGENTS.md#a-feature-in-two-repos-car-code--openpilot).

## Pull requests

Open pull requests against `bp-dev` and fill in the [template](../.github/pull_request_template.md). The setup guide
is in [tools/](../tools/).

Link a BluePilot tracking issue in every PR. Use the GitHub **Development** sidebar, `Closes #123` if the PR
completes the issue, or `Refs #123` on its own line when the issue tracks several PRs. For release work, assign
the PR and its issue to the same `BluePilot MAJOR.MINOR.PATCH` milestone and add both to the
[BluePilot Development Project](https://github.com/orgs/BluePilotDev/projects/2). A release title tag such as
`[BP 8.0]` must match the milestone's major and minor version.

The **PR metadata** status verifies the issue link and release milestone. Project assignment is checked in review.
The workflow rechecks PR and issue edits and reconciles open PRs on a schedule. A maintainer can also run
**BluePilot PR metadata** from the Actions tab and enter a PR number to recheck it.

To update a pull request, merge `bp-dev` into your branch. Don't rebase or force-push: pull requests are squashed on
merge, and a force-push breaks the review comments.

Everything on GitHub is public. Keep VINs, home or work locations (addresses, coordinates, maps or video near them),
license plates, Wi-Fi names and any key or token out of pull requests, issues and screenshots.

A pull request that gets merged has:

* **One purpose.** Every changed line serves it. A feature and an unrelated fix are two pull requests.
* **A description that says why**, what changes for users who leave the feature off, and how it was tested.
* **Required checks passing**: `build release`, `static analysis`, `unit tests`, `process replay`,
  `install smoke`, `bluepilot-hooks`, and `PR metadata`. A fork's build and test checks start after a
  maintainer approves the run.
* **A `## Validation` checklist** at the end of the description, listing the required checks and any device or drive
  check, with only the passed ones ticked.
* **Evidence for driving changes**: the route, the car, the device, and what the logs show. Say plainly what was and
  wasn't driven. A change to what the car does is off by default unless it fixes existing behavior.
* **A device check for UI changes**, naming the device. The comma 3X and the comma four run different UI code.

What doesn't get merged:

* **Style-only changes** and reformatting of code that isn't otherwise being changed.
* **Large pull requests.** Past a few hundred lines, split it.
* **Pull requests without one clear goal.**
* **Changes to upstream's files that could live in BluePilot's own folders**, or that belong upstream.
* **Risk that outweighs the gain**: an improvement that would cost more to validate than it is worth. A failing
  test merged first lowers that cost.
* **Code the author can't explain**, however it was written.

## Using AI tools

AI tools are welcome under the [AI policy](AI_POLICY.md): understand and test everything you submit, and disclose
AI help with an `Assisted-by:` line in the commit message.

One exception: BluePilot does not accept code written by Gemini models other than Gemini 4 Neon, because of their
hallucination rate. Those models can still write text for people, such as a pull request description or
documentation.

## Contributing without code

* Report bugs in [GitHub issues](https://github.com/BluePilotDev/bluepilot/issues) with your car, model year, device,
  BluePilot version and, for a driving problem, the route.
* Test a new build before it is released and report what you find. Owners of Fords the maintainers don't drive are
  the only way those cars get checked.

## Thanks

BluePilot exists because comma and sunnypilot publish their work. Improvements that help every car belong upstream
with them.
