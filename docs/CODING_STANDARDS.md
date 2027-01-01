# Coding standards and validation

Start with the [contributor requirements](CONTRIBUTING.md) to choose the repository and branch. [EditorConfig](../.editorconfig) sets editor formatting. [The Python tool configuration](../pyproject.toml) defines lint and type-check settings.

## Where code goes in this repo

BluePilot's own code lives in two places:

- `bluepilot/`: the Companion (`mobile/`, `system/bluetooth/`, `backend/`), processes and openpilot-side logic
  (`selfdrive/`, `system/`), vendored third-party Python (`vendor/`), images (`assets/`), and `ui/`: the comma 3X
  home screen, sidebar and onroad debug panels, with drawing helpers (`ui/lib/`) the rest of the UI imports.
- `openpilot/selfdrive/ui/bp/`: the UI. `onroad/`, `layouts/` and `widgets/` are the comma 3X (upstream calls it
  tici); `mici/` is the comma four.

Root files that exist only in BluePilot (`BPVERSION`, `BP_CHANGES.json`, `AGENTS.md`) and docs that upstream does not
have are BluePilot files too. `git ls-tree origin/bp-sunnypilot -- <path>` prints nothing for a BluePilot file.

Everything else is an **upstream file**. Paths start with `openpilot/` (`openpilot/selfdrive/...`,
`openpilot/common/...`); older notes and branches that say `selfdrive/...` predate that move.

### Changing an upstream file: the hook rule

First try to put the code in a BluePilot file. When an upstream file must change, make the change a **hook**: a few
lines that call into BluePilot code, written like this:

```python
# BluePilot: with ICBM on a Ford the target follows the cluster set speed
from openpilot.common.bluepilot import is_bluepilot
if is_bluepilot():
  from openpilot.bluepilot.selfdrive.car.bp_cluster_set_speed import ClusterSetSpeedBP
# End BluePilot
```

- Open with `# BluePilot: <why>` and close with `# End BluePilot`.
- Gate behavior with `is_bluepilot()` so the upstream path runs unchanged when it is false.
- Add the file to `.github/bluepilot-hooks.txt` with a one-line reason. The `bluepilot-hooks` check fails any file
  that exists on `bp-sunnypilot`, differs from it, and is missing from that list.
- Keep upstream's own lines in place. A hook that rewrites or deletes them conflicts at the next sync.
- New processes are added with `procs +=` in `process_config.py`; upstream's stay.

UI classes subclass upstream's and carry the `BP` suffix (`HudRendererBP`); files carry `_bp`. Where upstream uses a
sunnypilot subclass (`...SP`), build on that one.

## Required checks

Run the applicable local checks before pushing.

| Check | Locally |
|---|---|
| `build release` | `scons` covers most of it |
| `static analysis` | `scripts/lint/lint.sh` (ruff, ty, codespell, shell and file checks) |
| `unit tests` | `tools/op.sh test`, or `python tools/test_runner.py <file or folder>` |
| `process replay` | `openpilot/selfdrive/test/process_replay/test_processes.py` |
| `install smoke` | CI only: installs the way a device does |
| `bluepilot-hooks` | `git fetch origin bp-sunnypilot && python3 .github/bluepilot_hooks.py origin/bp-sunnypilot` |
| `submodule pins` | see [Submodule pins](CONTRIBUTING.md#submodule-pins) |
| `PR metadata` | GitHub checks the issue link, release milestone, and [device impact](CONTRIBUTING.md#device-impact) on PRs into `bp-dev`. |

- A fork PR's build and test checks start after a maintainer approves the run.
- `process replay` compares a Ford route against stored references. A difference means driving output changed: explain
  the cause in the PR, and a maintainer adds the `replay-accepted` label once it is understood.

Other checks run on a PR and are not required:

| Check | Runs when | What it checks |
|---|---|---|
| `jetlink (absent)` | the PR touches a JetLink file or a file the JetLink tests import or read | BluePilot's JetLink tests on a checkout without `jetlink_repo`. `unit tests` runs them with it. |
| `Create UI Report` | every PR that is not docs-only | Draws the UI replay for both screen sizes and uploads it as a report. |
| `Classify BluePilot PR files` | every PR | Decides whether the PR is docs-only, for `Create UI Report`. |
| `Validate cereal with Upstream` | the PR touches `openpilot/cereal/` | BluePilot's message definitions against upstream openpilot's. |
| `big-warp` | the PR touches `openpilot/selfdrive/modeld/` or `tinygrad_repo` | The large image warp with stock modeld. |
| `build macOS`, `simulator driving` | never in this repo | Upstream's jobs; they show as skipped. |

Workflows that run after a PR's checks, or not on a PR at all:

| Workflow | Runs when | What it does |
|---|---|---|
| `BluePilot validation checklist` | a check workflow starts or finishes | Ticks the standard boxes in each open PR's `## Validation` list. |
| `diff report` | `tests` finishes | Posts the `process replay` result as a comment on the PR. |
| `bp tests` | a push to `bp-dev` or a version branch | Runs the `tests` jobs on the merged commit. |
| `BluePilot changelog` | a push to `bp-dev` | Updates the draft changelog PR. |
| `bpx sync` | the `bp-sunnypilot` mirror moves | Brings sunnypilot's changes in ([syncs](contributing/syncs.md)). |
| `bpx release` | a `v*` tag is pushed | Creates the version branch and publishes the release ([releasing](RELEASING.md)). |
| `BluePilot device build` | started by hand | Builds the `bp-dev-build` channel. |

For a baseline: over the 99 PRs merged from 2026-12-14 to 2026-12-28, the checks on a PR finished in a median of
4.9 minutes (90th percentile 7.1). `unit tests` was the longest check on three of four PRs, at about 4.5 minutes.

## Tests

Tests are `unittest.TestCase` classes. The runner collects with `unittest.TestLoader`, so a pytest-style test (a bare
`test_*` function, or a class that is not a `TestCase`) is never collected, and `bluepilot/tests/test_test_files.py`
fails the check for a test file that contributes no tests. Put tests in a `tests/` folder beside the code.

The Linux `unit tests` job runs two headless UI checks:

- `openpilot/selfdrive/ui/bp/tests/test_ui_classes.py` checks every BluePilot UI class against its upstream base.
- `openpilot/selfdrive/ui/bp/tests/test_ui_frames.py` draws the comma 3X (`tici`) and comma four (`mici`) layouts
  in separate processes within the same job. Cover the relevant states on each affected layout when adding or
  changing a widget or page.

### Device and vehicle validation

Use the PR's [device impact](CONTRIBUTING.md#device-impact) to choose the affected paths. Add manual
device checks when a PR changes UI or behavior that needs verification on hardware.

| Device impact | Automated coverage | Manual evidence |
|---|---|---|
| `C3X` | Exercise the `tici` path. | Verify the changed behavior on a comma 3X. |
| `C4` | Exercise the `mici` path. | Verify the changed behavior on a comma four. |
| `Both` | Exercise both paths. | Verify the changed behavior on both devices. |
| `None` | Run checks for the changed component. | No device evidence required. |

Add vehicle and network conditions when they affect the outcome. For a Ford-only settings dialog, use a
parked Ford with the affected device. For an upload, verify the result with working internet and fully offline.
Turning Wi-Fi off can leave cellular or tethered internet available, so record the actual connection.

Record the tested build, device, conditions, and observed outcome in the PR. Check off hardware rows after
validation on the target device. Follow the [driving requirements](SAFETY.md#driving-changes-in-bluepilot)
when a change affects driving behavior.

## Things that have already gone wrong

- **Params.** A new param is declared in `openpilot/common/params_keys.h` (the BluePilot block). `Params().get`,
  `get_bool` and `put` on an undeclared key raise `UnknownKeyName`, which stops the process that asked: at start-up
  that is a device stuck on the boot logo. Read a key that another repo or a later PR declares inside
  `try`/`except UnknownKeyName` with a default (as `controlsd_ext.read_lateral_params` and `bp_card_publisher` do). A
  declared key that was never set is not an error. On a device the manager writes each key's `params_keys.h` default
  at start-up, so it reads as its default. Before that, or in a test, `get` returns `None` and `get_bool` returns
  `False` even for a key whose default is on: use `get(key, return_default=True)` where that matters. That header is
  the only param list (BP7's `bluepilot/params/params.json` is gone). The Ford lateral lines in `params_keys.h` are
  generated from the library's manifest: change them there.
- **Cereal.** BluePilot's messages take reserved slots in `custom.capnp` / `log.capnp` (`controllerStateBP` is
  `customReserved13`, `carStateBP` is `customReserved14`). sunnypilot claims slots from the low numbers upward, so
  take the highest free one and name it in the PR. Moving a message to another slot makes older logs unreadable for
  that message.
- **Submodules can be empty on a device.** comma's installer can leave a submodule folder empty. Code that imports
  from a submodule must run when the folder is empty. Third-party Python is carried as a stamped copy under
  `bluepilot/vendor/` for that reason.
- **Upstream moves under you.** Upstream renames cereal fields, removes params and changes base-class signatures. An
  override that copies upstream internals breaks at the next sync; call `super()` and add to it.
- **The UI must hold its frame rate.** Read params, files and USB state on a timer or on a state change, outside the
  per-frame draw.
- **`bp_draw` patches raylib for the whole process.** Importing `bluepilot/ui/lib/bp_draw.py` wraps
  `rl.begin_scissor_mode` / `rl.end_scissor_mode` (they record the rect, then call the original): keep that in mind
  when a scissor bug shows up anywhere, upstream code included.
- **Spelling.** American spellings; codespell runs in `static analysis`.

### What catches each mistake

"Judgment" means no check catches it: it is on the author and the reviewer.

| Rule | Check |
|---|---|
| An upstream file that differs is on the hook list | `bluepilot-hooks` |
| `# BluePilot:` / `# End BluePilot` markers around a hook | judgment |
| American spellings | `static analysis` (codespell) |
| Types and lint | `static analysis` (ty, ruff) |
| Tests are `unittest.TestCase` classes | `unit tests` (`test_test_files.py`) |
| A BluePilot UI class still matches its upstream base | `unit tests` (`test_ui_classes.py`, `test_ui_frames.py`), then a device |
| Code runs with a submodule folder empty | `install smoke` for the cases it covers; otherwise judgment |
| Driving output unchanged on the Ford replay route | `process replay` |
| New param declared in `params_keys.h` | judgment (it raises when read) |
| Cereal slot chosen from the high end and named in the PR | judgment |
| No per-frame params, file or USB reads in the UI | judgment |
| A driving change is off by default and driven | judgment |

When a mistake repeats, add its row here, and add a check for it if one can be written.

## Car code and openpilot integration

Follow the [two-repo workflow](CONTRIBUTING.md#a-ford-feature-in-two-repos) to stage both parts of a Ford feature.

- **Merging to `bp-full` does not change what `bp-dev` runs.** `bp-dev` runs the pinned `opendbc_repo` commit. The
  pin moves by a PR here, or by the [bpx sync job](CONTRIBUTING.md#how-code-reaches-each-branch), which moves it to
  the tip of `bp-full` only when upstream sunnypilot moves its own opendbc pin. So car code can arrive on `bp-dev`
  without its openpilot half.
- **Order:** the car half first, in `bp-full`, doing nothing new until its setting is on; then one PR here with the
  openpilot half and the pin. Car code that publishes new data with no setting to hold it back needs its log field
  on `bp-dev` first.
- **Settings, openpilot to car code:** Car code never imports openpilot. the car code lists the param names it wants (`BPX_LONG_PARAMS`, `HUD_PARAMS`
  in `opendbc/sunnypilot/car/ford/bluepilot/`); `controlsd_ext.py` reads them into `CC_SP.params`. An undeclared
  name is skipped with a log line. The car code treats a missing setting as off.
- **Data, car code to openpilot:** the car code fills the `car_state_bp` dict; `bp_card_publisher.py` copies it into
  `carStateBP`. A dict key with no matching field in `custom.capnp` raises and stops `card`.
