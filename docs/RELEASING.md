# Releasing BluePilot

How a BluePilot release is made, for the maintainer who makes it. A release is a tag: pushing `v7.2.0` is the act of
releasing, and a job does the rest. Only repo admins can push `v*` tags.

An agent cutting a release follows the [release runbook](RELEASE_RUNBOOK.md): the same steps in order, with the
checks between them and where to stop. This page stays the description of the process and the manual fallback.

## Release scope

Before tagging, the release maintainer reviews the exact `bp-dev` candidate against the previous release.
Check that the required milestone PRs are present and account for upstream syncs, dependency pin changes,
and release preparation. Reschedule deferred PRs. The milestone tracks scope. The tag releases the exact
candidate tree. If an out-of-scope change is already in that tree, resolve it before tagging. Run the
required push checks on the candidate SHA and follow the release sequence below.

### BluePilot changelog format

For a user-facing PR, include a short release note in the description. When preparing a new version or
patch, collect the notes for the changes that actually shipped and update [`BP_CHANGES.json`](../BP_CHANGES.json)
in the release preparation PR. The [Recent Changes dialog](../bluepilot/ui/widgets/recent_changes.py) reads
that file on the device.

Use the existing `versions` object and a key that exactly matches `BPVERSION`. Set `agnos_version` to
the AGNOS version for that release. The optional `changes`, `fixes`, `removals`, and `known_issues`
categories are arrays of short, user-facing strings. Omit empty categories and keep prior releases
intact. For device-specific notes, use the existing pipe suffixes `|C3X` and `|C4`.

```json
{
  "versions": {
    "7.1.0": {
      "agnos_version": "19.9",
      "changes": ["Add a shortcut to Driving Models"],
      "fixes": ["Restore the Hide Onroad Fade setting|C4"]
    }
  }
}
```

Before tagging, parse the full file as JSON and verify that the entry for `BPVERSION` contains at least
one user-facing note.

## The branches

| Branch | What it is | Who moves it |
|---|---|---|
| `bp-dev` | Where all work lands. Every new version is released from here. | Pull requests |
| `bp-7.1`, `bp-7.2`, ... | One per version: what that version's users install. Takes only patches. | The release job creates it; patches arrive by pull request |
| `bp-current` | Always the highest version released. | The release job only; it never moves backward |

A version number is `MAJOR.MINOR.PATCH`. `7.2.0` is a **new version**; `7.2.1` is a **patch** to it.

## Changelog and version draft

Open a milestone named `BluePilot X.Y.0` and put a tracking issue titled
`[BP X.Y] [Release] Prepare BluePilot X.Y.0 version and release notes` in that milestone and the
[BluePilot Development project](https://github.com/orgs/BluePilotDev/projects/2). The first tracker is
[#385 for BluePilot 8.0.0](https://github.com/BluePilotDev/bluepilot/issues/385).

Link a tracking issue from each PR. Use `Closes #123` when the PR completes the issue or `Refs #123` if
more PRs are needed. Assign both the issue and PR to the target milestone and the Project for release work.
Include a short note that tells owners what changed. Use the on-device categories and append a device tag
(`|C3X` or `|C4`) when the change applies to one device.

```markdown
## Release note

- fixes: Restore onroad fade controls|C4
```

Write `none` under the heading for internal changes. The workflow reads merged PRs in the milestone whose
changes are on `bp-dev` since its current release tag. It reports missing notes and issue links. Once there
is an owner-facing note, it opens or refreshes a draft on `chore/changelog-X.Y.0` with the milestone
version in `BPVERSION` and the notes grouped in `BP_CHANGES.json`. Review the wording and scope, add the
draft itself to the Project, then mark it ready to take over the branch. If the milestone changes after
that handoff, update the notes during release review.

The workflow can be dispatched with `dry_run` enabled to report what it would prepare. A maintainer
merges the release preparation PR and tags the release. Patch versions use the patch process below.

## Releasing a new version (7.2.0)

Before starting: if a large upstream sync is waiting that should not be in this version, disable the `upstream sync`
workflow in BluePilotDev/bp-sunnypilot, and turn it back on after the tag.

1. **Take over the changelog draft or open a release preparation PR into `bp-dev`** that:
   - sets `BPVERSION` to `7.2.0`. The device's home screen shows this file, so until it merges every build still
     shows the old version;
   - adds a `7.2.0` entry to `BP_CHANGES.json`. This is the "recent changes" dialog every device shows after the
     update, so write it for owners. An empty entry shows an empty dialog. The release job puts the same text at
     the top of the published release notes. When JetLink's link protocol version changed since the previous release
     (`VERSION` in `jetlink_repo/jetlink/protocol.py`), say so in the entry: a JetLink host still on the old version
     doesn't link until it is updated, and the comma drives on its own model meanwhile;
   - updates `README.md` where it names the newest version branch (the install table's `bp-X.Y` row and its short
     link, and the lines that say `bp-7.1`).
2. **Merge it and wait for the push checks on that commit to go green**: `build release`, `static analysis`,
   `unit tests` and `install smoke`. Merge it after anything else meant for this version: the tag goes on a commit
   that has both the new `BPVERSION` and everything being released.
3. **Push the tag on that commit:**
   ```bash
   git tag v7.2.0 <commit> && git push origin v7.2.0
   ```
4. **Watch the `bpx release` run** in the Actions tab. It creates `bp-7.2` at the tagged commit, moves
   `bp-current` to it, then publishes the GitHub release for the tag, marked latest as the highest release. If the
   run goes red at the publish step, the branches have already moved: run it again. It leaves them alone and
   publishes the release. It doesn't wait for the new version branch's own checks while they run, but it is refused
   if one of them has failed: rerun that check first.

   The notes are a Highlights section built from the tagged commit's `BP_CHANGES.json` entry, followed by GitHub's
   list of the pull requests merged since the nearest earlier tag in the tag's history (for a new version, the
   previous version's first release: `v7.1.0` for `v7.2.0`). Fixes that also went out in a patch (`v7.1.1`) are
   listed again. To change anything, such as adding a warning or removing those lines, edit the release on the
   Releases page afterward.
5. **Check what users will get:**
   - `bp-7.2` and `bp-current` are at the tagged commit (`git ls-remote origin bp-7.2 bp-current`);
   - a device installed from `installer.comma.ai/BluePilotDev/bp-current` shows 7.2.0 on the home screen and the
     new entry in the recent changes dialog. The installer answers for any branch name, so a working URL alone
     proves nothing.
6. **Update the flasher** (see below).
7. **Create the version's short link** (`bit.ly/bp-72` to `installer.comma.ai/BluePilotDev/bp-7.2`).
   `bit.ly/bp-current`, `bit.ly/bp-sp` and `bit.ly/bp-dev` never change. Check each redirects where the README says.
8. **Announce** on Discord and the website, after the branches exist: a post that names `bp-current` or the new
   version before the job has run sends people to a branch that isn't there.

## Releasing a patch (7.2.1)

**Merging into a version branch ships the change.** Every device installed from `bp-7.2` follows that branch and
takes the merge at its next update, before any tag exists. The tag only moves `bp-current`. So every pull request
into a version branch is a complete patch: the change, the new `BPVERSION` and its `BP_CHANGES.json` entry together.
A pull request without the version and the entry is not ready to merge. To put several changes in one patch, collect
them on one branch and open one pull request.

The exception is a pull request that changes only CI, tests or docs. Nothing a device runs changes, so it merges
without a new `BPVERSION` or `BP_CHANGES.json` entry and gets no tag. Its description says so.

A patch carries fixes and small features. A change normally lands on `bp-dev` first, so the next version has it too.
A change that is not on `bp-dev` (it only applies to the older version, or `bp-dev` no longer has it) may still go
into a patch: open an issue that says so and what, if anything, the next version needs, and link it from the pull
request, so the difference between the versions stays tracked.

1. Merge the change into `bp-dev`, or open the tracking issue when it does not go there.
2. Open a pull request into `bp-7.2` that cherry-picks the change, sets `BPVERSION` to `7.2.1` and adds a `7.2.1`
   entry to `BP_CHANGES.json`. The version branch requires six checks: `bp-dev`'s seven without `submodule pins`, because `bp-7.1`'s
   workflow doesn't have that job. Add `submodule pins` to the version-branch ruleset when `bp-8.0` is created.
   `process replay` compares the pull request against results the version branch published itself, on the branch
   `process-replay-bp-7.2`. Each push to the version branch publishes them, starting with the push that creates it.
3. A fix to steering or safety is driven before it is tagged.
4. Merge it, wait for the push checks, and tag the **tip** of `bp-7.2`:
   ```bash
   git tag v7.2.1 <tip of bp-7.2> && git push origin v7.2.1
   ```
   `bp-current` follows only if 7.2 is still the highest version. A patch to an older version leaves it alone.
5. The job publishes the release, as for a new version. It is marked latest only when `bp-current` is on it.
   Its list covers what was merged into `bp-7.2` since `v7.2.0`.

## What the job refuses

The job checks everything before it writes anything; a refusal changes nothing and says what to do. Fix the cause,
then delete and re-push the tag, or run the job again from the Actions tab.

| It refuses when | Do this |
|---|---|
| The tag doesn't equal `v` + `BPVERSION` on the tagged commit | Tag the commit that has the right `BPVERSION` |
| A new version's commit isn't on `bp-dev` | Tag a `bp-dev` commit |
| The version branch already exists | A version is released once: release the change as a patch |
| A patch tag isn't on the tip of its version branch | Tag the tip |
| A patch's version branch doesn't exist | Release `.0` first |
| The commit's push checks aren't all green | Wait, or fix and tag the fixed commit |
| `bp-current` already holds that version at another commit | A release is never re-pointed: release a patch |

The rules are in `.github/bp_release.py`, with tests in `bluepilot/tests/test_bp_release.py`.

## The flasher

[BluePilotDev/flash](https://github.com/BluePilotDev/flash) is the web flasher at
<https://BluePilotDev.github.io/flash/>. It installs the AGNOS (the device's operating system) that a chosen
BluePilot version was built for, so it has to know about every version.

- **A new version** gets an entry in the flasher, whether or not AGNOS changed.
- **A patch** needs a flasher change only if it changes AGNOS, which should be rare.

To add or update an entry (the flasher's README has the detail):

1. Copy `openpilot/common/hardware/comma/all-partitions.json` and `agnos.json` from the released commit into
   `public/manifests/bp-7.2/` in the flasher repo.
2. Add the version at the top of `VERSIONS` in `src/versions.js` with its AGNOS number (`AGNOS_VERSION` in
   `launch_env.sh`) and devices, and move `default: true` to it.
3. Run `bun run validate` and `bun run test`. Read the bootloader differences `validate` prints: flashing a
   different bootloader is the risky part.
4. Push to `master`; the site deploys itself.

Do this after the release job succeeds, so the flasher never offers a version that can't be installed.

## Testing the release job

Never test with real names. Run the workflow by hand from the Actions tab (`bpx release`, "Run workflow") with
throwaway names, all under `bpx-test/`:

| Input | Test value |
|---|---|
| `current` | `bpx-test/current` |
| `branch_prefix` | `bpx-test/bp-` |
| `tag_prefix` | `bpx-test/v` |
| `source` | a `bpx-test/...` branch, or leave as `bp-dev` |
| `dry_run` | on prints what it would do; off does it |

The tag has to exist first, on a commit whose `BPVERSION` matches it and whose push checks are green. The tip of
`bp-dev` usually qualifies:

```bash
t=bpx-test/v$(git show origin/bp-dev:BPVERSION); git tag $t origin/bp-dev && git push origin refs/tags/$t
```

Run it with `dry_run` on, then off. Push CI runs on `bpx-test/**` branches, so the two branches a real run creates
start their own checks on that commit; running the job again meanwhile is fine. Delete the test branches and tags
afterward, and the draft release a real (not dry) test run leaves. A run with any name changed never publishes,
whatever the tag looks like: its release is a draft titled "TEST ...", which notifies nobody. It carries the real
notes, since test tags are never a starting point.

Test the job this way after any change to `.github/bp_release.py` or `bp-release.yml`, before the next real tag: the
workflow only runs from the default branch's copy, so a pull request's checks never exercise it.

## Why it works this way

- **Only the default branch's copy of the workflow holds the key** that can move `bp-current` and publish the
  release. A tag push runs the
  tagged commit's copy, which can only ask the default branch's copy to run.
- **Branch rules back the job up:** `v*` tags are admin-only, `bp-current` accepts only the release job, and version
  branches can't be deleted or force-pushed.

The design and its history are in [#227](https://github.com/BluePilotDev/bluepilot/issues/227).
