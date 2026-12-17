# Software History: checking out an earlier commit

Software > History lists the branch's recent commits and runs any of them on the comma, with its submodules, until
you return to the branch's newest commit. The comma's own Software panel (comma 3X and comma four) and the Companion
app (Device > History) start the same jobs.

This page is the design and the Companion protocol. "Not verified" at the end lists what hasn't been seen on a comma.

## What runs

| Piece | Where | What it does |
|---|---|---|
| Listing and plan | `bluepilot/system/software_history.py` (`snapshot`, `plan`) | Reads git only (`--no-optional-locks`, nothing written to `.git`) |
| Jobs | `bluepilot/system/software_history.py` (`python -m bluepilot.system.software_history ACTION [COMMIT]`) | `refresh`, `checkout`, `return`; one at a time, as the checkout's owner, in its own session so leaving the page doesn't stop one |
| Boot guard | `bluepilot/system/history_guard.py`, copied to `/data/bp_history/guard.py` and run from `/data/continue.sh` | Counts starts of an earlier commit, takes the comma back after failed starts, or when updates are turned back on |
| Companion | `bluepilot/system/bluetooth/history.py`, commands 120 to 123 | The listing as a document, refresh, arm and confirm |
| UI | `openpilot/selfdrive/ui/bp/layouts/settings/history_dialog.py` (comma 3X), `openpilot/selfdrive/ui/bp/mici/layouts/settings/history_mici.py` (comma four), both reading through `openpilot/selfdrive/ui/bp/lib/history_reader.py` | Software > History. On the comma 3X the updater's own history row is now Update log |

## The checkout

1. **Checks, before anything changes.** The comma is offroad (`IsOffroad`), no repair, submodule sync or other
   History job runs, the checkout isn't prebuilt, `/data/continue.sh` can take the boot guard, the checkout has no
   changes to tracked files, every submodule is on the commit the checkout pins and has no changes, and the target is
   in the branch's history (an ancestor of `origin/<branch>` or of the local branch). A target whose `launch_env.sh`
   names another `AGNOS_VERSION` than the running one is refused: its first start would flash that AGNOS.
2. **Fetching.** The target commit, if it isn't here: `git fetch --no-tags --no-recurse-submodules origin
   +refs/heads/<branch>:refs/remotes/origin/<branch>`.
3. **Submodules.** Every submodule pin of the target, nested ones too, is fetched into that submodule's repository from
   the URL the target's `.gitmodules` gives, and checked with `git cat-file -e <pin>^{commit}`. A pin that can't be
   fetched stops the job here: nothing has changed. A submodule the target adds that this checkout has never cloned is
   refused.
4. **Recording.** `/data/bp_history/rollback.json`: the branch, the commit before History (`previous`), the target,
   whether updates were off before (`DisableUpdates`), the start count and whether the target has started.
   `guard.py` is copied next to it and `/data/continue.sh` gets one line before its `exec` (below).
5. **The updater.** `DisableUpdates` is set, the updater is stopped (it holds the overlay lock) and the staged update
   in `/data/safe_staging` is removed.
6. **Checkout.** `git checkout --detach <target>` (LFS filter off, as the updater does), `git submodule sync
   --recursive`, `git submodule update --init --recursive`, and `tools/lfs.sh pull` when the target's large files
   differ. If any of these fails the checkout goes back to the commit it was on, with its submodules, and the record,
   the guard line and `DisableUpdates` are undone.
7. **Rebooting.** `DoReboot`. At the start the dev build compiles the target, and pandad reflashes the panda if the
   firmware it builds (panda, and opendbc's `opendbc/safety`) differs from the panda's.

Return to latest is the same job in the other direction: it fetches origin's branch, goes to origin's newest commit
(or stays on the local branch's commit when that is ahead of origin, as after a deploy by `git push`), attaches the
branch (`git checkout -B <branch>`, upstream `origin/<branch>`), syncs submodules, puts `DisableUpdates` back as it was,
removes the record and the guard line, and reboots. When origin can't be reached it goes back to `previous`, which is
always here, and says so.

Choosing a commit History marks as the one before History (`previous`) is a return to it on the branch, without the
fetch.

## The updater

History does the checkout in place and keeps openpilot's updater (`openpilot/system/updated/updated.py`, wrapped by
`bluepilot/system/updated/updated_bp.py`) from undoing it. It doesn't go through the updater's staging. Why:

- The updater stages only a branch's newest commit (`git fetch origin <branch>`, `checkout -B <branch> FETCH_HEAD`).
  Staging another commit would take a change to the updater, and the commit being checked out runs its own updater,
  which, for any commit older than this feature, doesn't have that change.
- After a staged install the earlier commit's own updater would find origin's newest commit, stage it and install it
  at the next start. `UpdaterTargetBranch` is cleared at every manager start, and with a detached `HEAD` the updater's
  target becomes `HEAD`, which isn't a branch on origin.
- `DisableUpdates` is read by every version: the stock updater exits on it and BluePilot's manager entry
  (`bluepilot/system/updated/process.py`, since 2026-12-05) doesn't start the updater. Setting it is what stops an
  earlier commit's updater, whatever that commit's code.
- The launcher installs a staged update only when nothing in `.git` is newer than `.overlay_init`. The checkout
  writes `.git`, so an update staged before it is skipped; History also removes `/data/safe_staging` so none is left.

Updates stay off while the comma runs an earlier commit. Turning them back on (Software > Disable Updates, on any
version) is a way back: the boot guard sees it at the next start and returns to `previous`.

## The boot guard

An earlier commit is older than this feature, so its launch scripts and UI don't know History. What has to work on any
commit runs outside the checkout: `/data/continue.sh`, which AGNOS runs at every start before `launch_openpilot.sh`.
The checkout adds one line before its `exec`:

```bash
[ -f /data/bp_history/guard.py ] && timeout 300 python3 /data/bp_history/guard.py >> /data/bp_history/guard.log 2>&1 || true  # bp-history
```

The guard uses only Python's standard library and reads params as files. At each start, with a record present:

| Found | Does |
|---|---|
| `HEAD` isn't the target | The rollback is over (someone changed the checkout): puts `DisableUpdates` back, removes the record and its line |
| `DisableUpdates` is off | A return was asked for: checks out the branch at `previous` with its submodules, removes the record and its line |
| `/data/bp_history/return` exists | The same, for a shell |
| `GitCommit` is the target | The target's manager has started at least once: marked started, nothing more |
| none of these | Counts the start. At the third start without the target's manager (two failed builds), returns to `previous` and puts `DisableUpdates` back |

`GitCommit` is written by the manager after the build (`openpilot/system/manager/manager.py`, every version). A build
that fails stays on its error screen until the comma restarts; the restart after the second is the one the guard
turns back. A failure inside the guard is logged and the start goes on: `|| true` keeps a `set -e` in `continue.sh` from stopping
there, and `timeout` ends a stuck guard.

## Companion protocol

Commands on the parked session (`bluepilot/system/bluetooth/session.py`). The comma advertises them with bit 8 of the
third capability byte (`HISTORY_CAPABILITY`). A remote access session may read the listing (120) and nothing else.

| Command | Argument | Data | Reply |
|---|---|---|---|
| 120 `HISTORY` | offset into the commits, 0 for the newest | none | the listing (a document) |
| 121 `HISTORY_REFRESH` | 0 | none | empty; starts `refresh` (fetches origin's branch) |
| 122 `HISTORY_ARM` | 0: check out a commit; 1: return to latest | for 0, the target's 40 hex characters in ASCII | the plan with a token, or `{action, error}` (a document) |
| 123 `HISTORY_CONFIRM` | the armed token | none | `{action, done: true, detail}` or `{action, error}` (a document) |

A token lives 20 seconds and runs what its plan names. Confirm checks again that the comma is parked and nothing is
running.

### The listing (120)

```json
{
  "revision": 1,
  "branch": "bp-8.0-tony-dev",
  "running": {"commit": "<40 hex>", "detached": true},
  "tip": "<40 hex, origin's commit for the branch as last fetched, or the local branch's; '' when unknown>",
  "offset": 0, "limit": 25, "total": 312,
  "commits": [
    {"commit": "<40 hex>", "date": 1734400000, "subject": "[BP 8.0] [UI] ...", "merge": false,
     "running": true, "previous": false, "submodules": ["opendbc_repo"]}
  ],
  "rollback": null,
  "job": null,
  "updatesDisabled": true,
  "actions": {"refresh": null, "checkout": "Park the comma and wait for it to go offroad.", "return": null}
}
```

- `commits` are the branch's own commits, newest first (`git log --first-parent`), from `tip`: a merge is one row.
  `date` is the commit time in Unix seconds, `subject` at most 160 characters, `submodules` the paths whose pins the
  commit moves against its first parent, in `.gitmodules` order.
- `running` marks the commit the comma runs; `previous` the commit History returns to (only while `rollback` is set).
- `rollback`, while the comma runs an earlier commit: `{"target", "previous", "started", "confirmed", "boots",
  "updatesWereOff"}`. `confirmed` is true once the target has started; `boots` counts starts without it.
- `job`, the last or running job: `{"action": "refresh"|"checkout"|"return", "state": "running"|"done"|"failed",
  "phase": "fetching"|"submodules"|"checkout"|"rebooting"|"building"|"done"|"failed", "step": "<text>",
  "target": "<40 hex or ''>", "started": <unix or null>, "finished": <unix or null>, "error": "<text>"}`.
  After `rebooting` the session ends. The boot guard sets `building`; the first listing after the start, with the
  comma on the target, says `done`; a guard that turned back says `failed` with the reason.
- `actions`: why each is unavailable now, or `null` when it can run. `checkout` is about the comma's state; a commit
  that can't be checked out says why in its arm reply.

### The plan (122)

```json
{
  "action": "checkout", "token": 4711, "expiresIn": 20,
  "plan": {
    "from": {"commit": "<40>", "subject": "...", "date": 1734400000},
    "to": {"commit": "<40>", "subject": "...", "date": 1734100000},
    "direction": "older",
    "commits": 94,
    "submodules": [{"path": "opendbc_repo", "from": "<40>", "to": "<40>"}],
    "panda": "reflash",
    "pandaReason": "opendbc's safety code differs",
    "fetch": false,
    "notes": ["Updates stay off until you return to the latest commit."]
  }
}
```

- `direction`: `older`, `newer` or `same`, by the branch's history. `commits`: first-parent commits between the two.
- `panda`: `reflash` when the panda pin or `opendbc/safety` in the opendbc pin differ, `unchanged` when neither does,
  `unknown` when a commit needed to tell isn't here yet. `pandaReason` says which.
- `fetch`: the job downloads the commit or a submodule commit first.
- For a return, `to` is origin's newest commit as last fetched; the job fetches again and goes to the newest.
- A refusal is `{"action": "checkout", "error": "That commit needs AGNOS 12.8; this comma runs 13.1."}`.

## Not verified

Nothing here has run on a comma. Checked on a Mac: unit tests against temporary repositories with submodules (the
checkout, its rollback on failure, return with and without origin, every guard case, the guard's line in a `set -e`
script), the Companion handler and session suites, ruff and ty, and the app's parsers fed the documents this code
produces. The Companion screen was checked in the app's browser demo.

Not seen:

- **The comma's pages.** Neither the comma 3X nor the comma four page has been drawn: raylib's `init_window` segfaults
  on the Mac used, the stock `ui_frames` harness included, so there are no frames, and the comma four test that
  imports its widgets didn't run. Layout, text fit and touch targets are unchecked.
- **AGNOS and `/data/continue.sh`.** The guard's line assumes `continue.sh` ends in an `exec` line, runs as the
  checkout's owner and has `timeout` on its path; the interpreter is the job's own `sys.executable`. Not looked at on a
  device: the comma was away while this was written.
- **The updater around a real checkout.** That `DisableUpdates` keeps an earlier commit's manager from starting the
  updater, that `sudo -n` removes `/data/safe_staging`, and that the launcher skips a staged update after the checkout
  writes `.git`, are read from the code, not observed.
- **The build and the panda.** The restart's build of an earlier commit, pandad's reflash, and `GitCommit` being written
  after the build on that commit's manager are read from the code.
- **Large files.** The LFS pre-download (`lfs.py pull` on a temporary index) never ran: no LFS file differs between the
  commits tested, nor between Dec 13 and the branch tip.
- **The Companion service as root** reading git through `_as_owner`, and a phone against a comma.
