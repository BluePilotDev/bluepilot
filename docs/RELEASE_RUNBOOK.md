# Release runbook

The order of operations for an agent asked to "cut release X.Y" or "cut patch X.Y.Z". It lists the commands, the check
between each step and where to stop. [Releasing](RELEASING.md) explains the process and is the manual fallback; read it
first. The design is in [#334](https://github.com/BluePilotDev/bluepilot/issues/334).

The examples use `8.0` and `8.0.1`. Set `R=BluePilotDev/bluepilot` first; the commands use it.

## What the phrase authorizes

- **"Cut release X.Y"** authorizes merging that version's release pull request and pushing the tag `vX.Y.0`. Nothing
  else.
- **"Cut patch X.Y.Z"** authorizes pushing the tag `vX.Y.Z`. Nothing else.

Every other merge, close, deletion, label or setting change still needs the maintainer's go. The run assigns its own
release pull request to the version's milestone and changes nothing else in it. It does not create short links, update
the flasher, write the blog post or announce.

## Stops

- **The one planned stop** is the release notes of a new version. Nothing is pushed before the maintainer approves them.
- **Every failure is a stop.** A FAIL line in preflight, a red check, a refused or red job, a moved `bp-dev` tip or a
  failed verification: stop and report what happened, which step it was, and what state things are in (what is merged,
  which tag and branches exist).
- **Never retry by deleting a tag, re-pointing a branch or force-pushing.** Don't rerun the release job, re-tag, or add
  `replay-accepted`. Those are the maintainer's calls.

No step uses a device. Device checks happen well before a release is cut.

## A new version: "cut release 8.0"

The maintainer may name the version's short link, as in "cut release 8.0, short link bp-8-0", when `bit.ly/bp-80` is
taken (it is: someone else owns it). Set `S` to that name, or to `bp-80` when none is given, and use it wherever the
steps say `$S`.

### 1. Preflight

```bash
git remote get-url origin   # must be BluePilotDev/bluepilot: https://github.com/BluePilotDev/bluepilot(.git)
                            # or git@github.com:BluePilotDev/bluepilot.git. Anything else: stop.
git fetch --tags origin bp-dev
python3 .github/bp_release_preflight.py 8.0.0 --short-link $S
```

It prints one line per check and exits 1 if any line is `FAIL`. It writes nothing. On a FAIL, stop and show the lines;
a `read` line means something could not be read, not that the check failed. The `info` lines list the open items in
milestone `BluePilot 8.0.0`: they never fail. Keep them for the report.

Find the release tracking issue, which the release pull request must close:

```bash
gh issue list -R $R --milestone "BluePilot 8.0.0" --state open --json number,title \
  -q '.[] | select(.title == "[BP 8.0] [Release] Prepare BluePilot 8.0.0 version and release notes")'
```

No such issue in the milestone: stop and say so. `PR metadata` fails a release pull request without one.

### 2. Release notes: the one stop

1. Record the `bp-dev` commit the notes are drafted from: `B=$(git rev-parse origin/bp-dev)`.
2. Find the last release tag on `bp-dev`: `git describe --tags --abbrev=0 --match 'v*.*.0' $B` (say `v7.1.0`).
3. Start from the `8.0.0` entry in `BP_CHANGES.json` at `B` if there is one: `git show $B:BP_CHANGES.json`.
4. List the pull requests merged since the tag. Squash merges end their subject with `(#N)`:
   `git log --first-parent --format=%s v7.1.0..$B`. For each, read the `## Release note` section:
   `gh pr view N -R $R --json body -q .body`.
5. Add the notes the entry is missing. Write them for owners, in the format in
   [Releasing](RELEASING.md#bluepilot-changelog-format): `changes`, `fixes`, `removals`, `known_issues`, with `|C3X` or
   `|C4` where a note applies to one device. Leave out sync and CI items, notes marked `none`, and fixes for regressions
   that never shipped in a release. `agnos_version` is `AGNOS_VERSION` in `launch_env.sh` at `B`.
6. Show the maintainer the whole entry, the pull requests it came from, and the pull requests with no or a malformed
   release note. **Stop and wait for approval.** Apply their edits exactly as given, and show the result again if they
   changed it.
7. After approval, the stop may have lasted hours. Check that nothing landed meanwhile:
   ```bash
   git fetch --tags origin bp-dev && test "$(git rev-parse origin/bp-dev)" = "$B"
   python3 .github/bp_release_preflight.py 8.0.0 --short-link $S
   ```
   If `bp-dev` moved, stop: show the maintainer what landed (`git log --oneline $B..origin/bp-dev`). The notes are
   drafted again from the new tip, and approved again. On a FAIL in preflight, stop.

### 3. The release pull request

Everything from here runs without asking, and stops at the first failure.

1. Branch from `B`: `git checkout -b release/8.0.0 $B`.
2. Change only what `bp-dev` still lacks:
   - `BP_CHANGES.json`: the approved `8.0.0` entry;
   - `README.md`: the lines that name the newest version branch and its short link (the install table's `bp-X.Y` row
     with `bit.ly/$S`, and the other lines that name the old version branch, found with `grep -n 'bp-7\.1' README.md`).
     The README names the new version nowhere else: this pull request merges right before the tag;
   - `BPVERSION`: `8.0.0`, only if it isn't already.
3. Commit (subject `[BP 8.0] [Release] BluePilot 8.0.0`), push the branch, and open the pull request into `bp-dev`
   in the version's milestone:
   ```bash
   gh pr create -R $R --base bp-dev --head release/8.0.0 --milestone "BluePilot 8.0.0" \
     --title "[BP 8.0] [Release] BluePilot 8.0.0" --body-file <body>
   ```
   The body fills in the [template](../.github/pull_request_template.md), with `Closes #N` for the tracking issue
   found in step 1 and the line `Device impact: Both`. `PR metadata` checks all three: the milestone, a linked issue in
   it, and exactly one `Device impact:` value.
4. Wait for its six required checks (`build release`, `static analysis`, `unit tests`, `process replay`,
   `install smoke`, `bluepilot-hooks`) and `PR metadata`: `gh pr checks N -R $R --watch`, then read each of the seven by
   name. Don't use `--required`: it reports no required checks in this repo. `bp-dev` has no server-side required checks
   this runbook can rely on, so reading the checks by name is the gate. Any of the seven red: stop.
5. Right before the merge, check that the base is still `B`, both as the pull request sees it and on the branch:
   ```bash
   test "$(gh pr view N -R $R --json baseRefOid -q .baseRefOid)" = "$B" \
     && test "$(git ls-remote origin refs/heads/bp-dev | cut -f1)" = "$B"
   ```
   If not, stop: something landed after the notes were approved.
6. Squash-merge it, pinned to the head that was checked:
   ```bash
   gh pr merge N -R $R --squash --delete-branch --match-head-commit <full 40-character head SHA>
   ```

### 4. The tag

1. Get the merged commit: `M=$(gh pr view N -R $R --json mergeCommit -q .mergeCommit.oid)`.
2. Wait for the push runs on `M` to finish. Don't judge them by the run's result: `bp tests` can end `failure` because
   the optional `tests / build macOS` job was cancelled while the four required checks are green.
   ```bash
   gh run list -R $R --commit $M --event push --json databaseId,name,status,conclusion
   gh run watch <id> -R $R   # for each run, until all are completed
   ```
   Runs can take a minute to appear.
3. The verdict is preflight's: `python3 .github/bp_release_preflight.py 8.0.0 --short-link $S`. Every line must be
   `ok` or `info`, and the `push checks` line must name `M` (its first 8 characters). It reads the four required push
   checks by name, as the release job does. If `bp-dev` has moved past `M`, stop: the tag goes on the commit that was
   checked or not at all.
4. Push the tag on `M`:
   ```bash
   git fetch origin bp-dev && test "$(git rev-parse origin/bp-dev)" = "$M" \
     && git tag v8.0.0 "$M" && git push origin refs/tags/v8.0.0
   ```

### 5. The release job

Watch `bpx release`. The tag push starts a run (event `push`, titled with the tag) that only checks the tag and starts
the real one: a `workflow_dispatch` run on the default branch. Watch both. The real one is the `workflow_dispatch` run
created after the tag push's own run:

```bash
gh run list -R $R --workflow bp-release.yml --limit 6 --json databaseId,event,displayTitle,status,conclusion,createdAt
gh run watch <id> -R $R --exit-status
```

It creates `bp-8.0`, moves `bp-current` and publishes the GitHub release with the notes. If it is refused or goes red,
stop and report its log lines (`gh run view <id> -R $R --log-failed`). The agent does not rerun it. The maintainer may,
as [Releasing](RELEASING.md#releasing-a-new-version-720) describes for a red publish step.

### 6. Verify

- Both branches are at `M`: `git ls-remote origin refs/heads/bp-8.0 refs/heads/bp-current`.
- The four short links redirect where the README says (scheme and a trailing slash don't matter):
  ```bash
  for l in $S bp-current bp-sp bp-dev; do echo "$l $(curl -sI https://bit.ly/$l | grep -i '^location')"; done
  ```
- The release is published, not a draft, on the right tag, and the latest:
  `gh release view v8.0.0 -R $R --json tagName,isDraft,url` and
  `gh api repos/$R/releases/latest -q .tag_name` prints `v8.0.0`.

Any difference: stop and report it.

### 7. Report

One message to the maintainer:

- what was released: the version, the tag and its commit, the release pull request;
- the links for the blog post and the announcement: the GitHub release, `bit.ly/$S`, `bit.ly/bp-current`, and the
  installer URLs from the README;
- **update the flasher**: left for the maintainer ([Releasing](RELEASING.md#the-flasher)) until
  [#289](https://github.com/BluePilotDev/bluepilot/issues/289) automates it;
- the open milestone items from preflight;
- anything skipped or not verified.

## A patch: "cut patch 8.0.1"

The patch was released to `bp-8.0` users when its pull request merged ([Releasing](RELEASING.md#releasing-a-patch-721)),
and its notes were approved there. So there is no notes stop.

1. **Check the clone:** `git remote get-url origin` must be BluePilotDev/bluepilot (https or ssh form). Anything else:
   stop.
2. **Preflight the tip:**
   ```bash
   T=$(git ls-remote origin refs/heads/bp-8.0 | cut -f1)
   python3 .github/bp_release_preflight.py 8.0.1
   ```
   It checks that `bp-8.0` exists, its tip has `BPVERSION` 8.0.1, a `BP_CHANGES.json` entry with a note and green push
   checks, and that `v8.0.1` doesn't exist yet. On a FAIL, stop. Stop also unless the 8-character commit in its
   `push checks` line is the start of `T`: the branch moved between the two reads.
3. **Tag `T`:**
   ```bash
   git fetch origin bp-8.0 && git tag v8.0.1 "$T" && git push origin refs/tags/v8.0.1
   ```
4. **Watch `bpx release`** as in step 5 above.
5. **Verify:** the release `v8.0.1` is published and not a draft. If 8.0 is the highest version, `bp-current` is at `T`
   and the release is the latest; otherwise `bp-current` and the latest release are unchanged.
6. **Report:** the version, tag and commit, the release link, and anything skipped. The flasher needs a change only if
   the patch changed AGNOS.

## Rehearsing

Rehearse only under `bpx-test/` names, never real ones, as [Testing the release job](RELEASING.md#testing-the-release-job)
describes, and clean up the test branches, tags and the draft release afterward.
