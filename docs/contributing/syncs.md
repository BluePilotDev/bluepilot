# Syncs

Six syncs bring upstream changes into BluePilot, run by five jobs (`bpx sync` runs two steps). All six follow the same
flow, so a maintainer only learns it once. (public-sync, which copies BluePilotDev/bp-sunnypilot's `bp-sunnypilot` to
BluePilotDev/bluepilot and starts `bpx sync`, is a copy, not a sync.)

| Sync | Repo | Mirror → integration branch | Job |
|---|---|---|---|
| sunnypilot's opendbc | BluePilotDev/opendbc | `master` → `bp-opendbc` | `upstream sync` |
| sunnypilot | BluePilotDev/bp-sunnypilot | `sunnypilot-clean` → `bp-sunnypilot` | `upstream sync` |
| `bpx sync` step 1 | BluePilotDev/opendbc | `sync/bp-sunnypilot-pin` (bp-sunnypilot's opendbc pin) → `bp-full` | `bpx sync` in BluePilotDev/bluepilot |
| sunnypilot's panda | BluePilotDev/bluepilot-panda | `sync/sunnypilot-pin` (bp-sunnypilot's panda pin) → `bp-panda` | `upstream sync` |
| JetLink's releases | BluePilotDev/jetlink | `sync/upstream-release` (zoompilot/jetlink's latest release) → `bp-jetlink` | `upstream sync` |
| `bpx sync` step 2 | BluePilotDev/bluepilot | `bp-sunnypilot` → `bp-dev` | `bpx sync` |

The mirror is an exact copy of upstream, written only by its job. `sync/bp-sunnypilot-pin` is the same idea for step 1:
the `bpx sync` job points it at the BluePilotDev/opendbc commit that bp-sunnypilot pins, and nobody else pushes to it. Step 2
starts once `bp-full` has that commit; after the job merges step 1, it starts a new `bpx sync` run for step 2 by itself.

The panda sync works the same way. BluePilotDev/bluepilot-panda's `upstream sync` job keeps `master` level with
sunnypilot/panda, reads the `panda` pin from this repo's `bp-sunnypilot`, and points the job-owned `sync/sunnypilot-pin`
branch at that commit. Its sync PR from that branch into `bp-panda` merges on green unless held. So `bp-panda` takes
exactly the commit bp-sunnypilot pins, never the tip of sunnypilot/panda's `master`; when `bp-panda` already has it, the
job opens nothing. There are no pins to set: a conflict is resolved by hand on `sync/resolve-bp-panda` ("Real conflicts" under [The flow](#the-flow)), and
the job never merges that resolve. After it merges a panda sync, it starts `bpx sync`, so `bp-dev` picks up the new
`bp-panda` commit without waiting for the next publish. bp-sunnypilot itself keeps sunnypilot's own panda: only `bp-dev`
and its version branches pin `bp-panda`.

The JetLink sync takes releases, not the tip. BluePilotDev/jetlink's `upstream sync` job keeps `zoompilot-main`
level with zoompilot/jetlink's `main`, finds its latest release tag, and points the job-owned `sync/upstream-release`
branch at that tag's commit. The copy isn't named `main` because zoompilot's release workflow, which comes with it, starts
on a push to a branch of that name or of a `v*` tag; the job never pushes upstream's tags either. Its sync PR from that branch into `bp-jetlink` merges on green unless held; when `bp-jetlink` already has the
release, the job opens nothing. A conflict is resolved by hand on `sync/resolve-bp-jetlink`, and the job never merges that
resolve. A release that changes the link protocol version says so at the top of the PR body (**PROTOCOL CHANGED**): a host
app and a comma on different versions don't link. That is information and doesn't hold the merge. After it merges, the job
starts `bpx sync`, which sets `jetlink_repo` on `bp-dev` to the tip of `bp-jetlink`. bp-sunnypilot has no JetLink, so there
is no upstream pin to match. The pin never moves backward: when `bp-jetlink` doesn't contain the current pin, `bpx sync`
leaves it, says so in a notice on the run, and goes on with the rest of the sync.

An ordinary pull request merged into `bp-jetlink` starts nothing: the pin takes it on the next `bpx sync` run.

The opendbc and bp-sunnypilot `upstream sync` jobs run nightly; the panda and JetLink ones run on a schedule and by hand.
`bpx sync` runs when public-sync publishes `bp-sunnypilot`, after it merges step 1 itself, after the panda or the JetLink
sync merges, and by hand (Actions → bpx sync → Run workflow). After a maintainer merges `sync/resolve-bp-panda`, the panda
fork's job starts `bpx sync` on its next run (scheduled or by hand). The JetLink fork's job starts it on every run, daily
or by hand, while `bp-jetlink` has the latest release and `bp-dev`'s pin doesn't, whoever merged it. Nothing else starts
it: after a maintainer merges a step 1 resolve by hand, or a fresh review clears a hold, the next step waits for the next
publish or a run by hand.

## The flow

1. **Sync PR.** The job opens one PR from the mirror into the integration branch, conflicts or not. Its body lists the
   conflicts, the files both sides changed (for `bp-dev`: the files on `.github/bluepilot-hooks.txt` that upstream changed),
   and the pins to use.
2. **Review.** The bot reads the conflicting and overlapping files and posts one review comment on the PR. Its first line
   is the verdict: "Good to merge", "Needs a look" or "Do not merge".
3. **No conflicts.** The job merges the sync PR with a merge commit once the required checks pass, unless something
   holds it (see [Holds](#holds)).
4. **Only a pin needs setting.** In step 2 the pins are `opendbc_repo` (set to the `bp-full` commit that has
   bp-sunnypilot's opendbc pin), `panda` (set to the `bp-panda` commit that has its panda pin) and `jetlink_repo` (set to the
   tip of `bp-jetlink`); in BluePilotDev/bp-sunnypilot it is `opendbc_repo` (the `bp-opendbc` commit). When the pins are
   all that conflicts, or the merge is clean but leaves a pin anywhere else, the job builds the merge with the pins set on `sync/resolve-<integration branch>`, opens a resolve PR,
   and merges it on green under the same hold rule. In `bp-dev` this is the common case: `opendbc_repo` conflicts on
   almost every sync. When the integration branch already has the mirror and only a pin moved, the resolve PR is the only
   PR (a sync PR would have no commits).
5. **Real conflicts.** A maintainer resolves them on `sync/resolve-<integration branch>` in the same repo (a fork's branch
   never counts) and opens a resolve PR. The bot reviews it once when it is opened. The job never merges a resolve that
   carries someone's commits: a maintainer merges it with a merge commit.
6. **The sync PR closes as merged** when the resolve lands, because the resolve contains its head. While a resolve PR is
   open, the sync PR's body says "Resolved in #N".
7. **A new upstream commit before the resolve merges** updates the same sync PR (its head is the mirror) and the job
   rewrites the body and the review. The job rebuilds its own resolve in place, as a fast-forward. A hand resolve that
   falls behind is left alone: both PRs say how many commits it is behind, it stays mergeable, and what it lacks comes in
   the next sync.
8. **The job deletes `sync/resolve-<integration branch>`** after its PR merges (a merge commit or a squash). The mirrors
   and the pointer branches (`sync/bp-sunnypilot-pin`, `sync/sunnypilot-pin`, `sync/upstream-release`) are never deleted.

## Holds

Only these hold a PR the job would merge:

- the review says "Do not merge" (its first line: any red mark or "do not merge" counts);
- the review is missing or could not read every diff in full while files overlap;
- a required check failed or was canceled.

In step 2, files overlap when bp-sunnypilot changed a file on the hook list, except the pins and `uv.lock`, which is on
the list for one BluePilot line and changes with every dependency bump (a real conflict in it still stops the sync).

Nothing else holds: not "Needs a look", not a move of the `panda` pin (the PR body says when every device flashes new
panda firmware) or the `jetlink_repo` pin, not a sync that moves Ford safety or lateral code (the checks are the gate;
the review says what moved).
A hold follows the current state on every run: once the cause is gone (a fresh review, a rerun of the failed check), the
next run removes `sync-hold` and merges on green; see [above](#syncs) for when the next run comes. To take a held PR now,
merge it by hand with a merge commit.

The job merges only on checks that ran against the integration branch as it is. When that branch moves under a PR whose
head didn't change, the job closes and reopens the PR so its checks run again, and counts only those runs.

## Labels and notices

A PR that waits for a person gets a label and is assigned to the logins in the repo variable `SYNC_ASSIGNEES`
(comma-separated):

- `sync-conflict`: the sync PR has real conflicts, or someone's commits sit on the resolve branch without an open PR.
- `sync-hold`: the job would merge it, but something above holds it. The job says why in one comment.

The PR is the notice: no issue is opened for a conflict or a hold. While bp-sunnypilot pins a panda commit that
`bp-panda` doesn't have yet, `bpx sync` pushes nothing for `bp-dev`, as it does while it waits on `bp-full`, and prints a
notice on the run that links the open panda sync PR (or says none is open yet and that the panda fork's `upstream sync`
job opens it on its next run). An issue is opened only where no PR can show the problem: BluePilotDev/bp-sunnypilot's `sunnypilot-clean` is
not a fast-forward of upstream.

## A hand resolve

The sync PR's body has these commands with the exact commit and pins filled in. For `bp-dev`:

```sh
export GIT_LFS_SKIP_SMUDGE=1
git clone --filter=blob:none https://github.com/BluePilotDev/bluepilot.git && cd bluepilot
git checkout -B sync/resolve-bp-dev origin/bp-dev       # or origin/sync/resolve-bp-dev if it exists
git merge --no-ff <the bp-sunnypilot commit the sync PR names>
git update-index --cacheinfo 160000,<Q>,opendbc_repo    # the pins the sync PR names
git update-index --cacheinfo 160000,<R>,panda           # only when the sync PR names a panda pin
git update-index --cacheinfo 160000,<J>,jetlink_repo    # only when the sync PR names a JetLink pin
# fix the conflicted files and git add them, then:
git commit
git push origin sync/resolve-bp-dev
gh pr create -R BluePilotDev/bluepilot --base bp-dev --head sync/resolve-bp-dev \
  --title "sync: resolve <commit> into bp-dev" --body "$(printf 'Refs #225\nDevice impact: Both\n')"
```

For step 1 the same in BluePilotDev/opendbc: branch `sync/resolve-bp-full` from `origin/bp-full`, merge the opendbc commit the
sync PR names, no pins. Keep each upstream change and put BluePilot's tagged edit on top. Merge the resolve PR with a merge
commit once its checks pass; never squash or rebase a sync.

## Review on request

Comment exactly `@bluepilot-sync review` on a sync PR or a resolve PR to get a fresh review of the PR as it stands: its
head merged with the current base. On a resolve PR that is the resolved result, so the review says for each conflicting
or overlapping file whether BluePilot's change survived. Use it after a new upstream commit, after the base moved, or
after a push to the resolve.

- Only people with write access can ask. A comment from anyone else, or on any other PR, does nothing.
- The bot reacts to the comment when it starts, and the new review is a new comment: the earlier ones stay.
- It only reviews: it never merges anything.
- It works on step 1's `bp-full` PRs in BluePilotDev/opendbc too: that repo's sync job forwards the comment (or a newly opened
  hand resolve on `sync/resolve-bp-full`) to `bpx sync`, which checks the commenter and the PR itself before it reviews.
  Each comment is answered once: for another review, comment again.
- It works on BluePilotDev/bluepilot-panda's and BluePilotDev/jetlink's sync and resolve PRs too: that repo's own
  `upstream sync` job answers the comment there.

## What the jobs never do

- Push to an integration branch, force-push a mirror, or delete a mirror or a pointer branch (`sync/bp-sunnypilot-pin`,
  `sync/sunnypilot-pin`, `sync/upstream-release`).
- Rebuild or merge a resolve branch that carries someone's commits, or treat a fork's branch as a resolve.
- Merge a resolve whose content is not exactly the merge the job computed in that run.
- Squash or rebase a sync.
- Give the review model tools or a write token: it reads only the diffs the job hands it, in a job without the App's token.
- Check out or run a PR's code for a review request or a newly opened resolve PR. A comment runs the default branch's
  copy of the workflow; an opened PR runs its base branch's copy, and the job's gate accepts only PRs from the repo's own
  `sync/resolve-<default branch>` into the default branch.
