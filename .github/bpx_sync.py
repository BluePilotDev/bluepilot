#!/usr/bin/env python3
"""BluePilot: the BPx sync job (#225). Keeps a full BluePilot branch current with bp-sunnypilot.

T = this repo's bp-sunnypilot branch (the mirror public-sync publishes), P = the opendbc commit T pins,
Q = the ford-op/opendbc bp-full commit with P that the target's opendbc_repo points at.
U = the sunnypilot panda commit T pins, R = the BluePilotDev/bluepilot-panda bp-panda commit with U that the target's panda
points at (only on a target whose .gitmodules takes panda from bluepilot-panda; elsewhere panda merges like any file).
usage: bpx_sync.py bp-full | prepare | review-prompt <prompt file> | post <review file> | merge   (env: see bpx-sync.yml)"""
import json
import os
import re
import secrets
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from bluepilot_hooks import listed_hooks

REPO = os.environ.get("GITHUB_REPOSITORY", "BluePilotDev/bluepilot")
ODBC = "ford-op/opendbc"
PANDA, PANDA_BRANCH, PANDA_UPSTREAM = "BluePilotDev/bluepilot-panda", "bp-panda", "sunnypilot/panda"
PANDA_URL = f"https://github.com/{PANDA}.git"
PANDA_HOLD = "it moves the panda pin, so every device flashes new panda firmware"
# required checks, mirrored from branch protection (the App can't read protection; keep in sync if a list changes)
REQUIRED = ("build release", "static analysis", "unit tests", "process replay", "install smoke", "bluepilot-hooks")
PR_METADATA_CHECK = "PR metadata"
ODBC_REQUIRED = ("bluepilot-hooks", "safety", "bluepilot-safety", "./test.sh (Linux)")
BP_FULL_BRANCH = "bpx-sync/bp-full"
REPLAY = " A process replay difference gets the `replay-accepted` label once it is traced and written in the PR (the job never adds it)."
SHA = re.compile(r"[0-9a-f]{40}")
BOT_LOGIN = "bluepilot-sync[bot]"
BOT = ["-c", f"user.name={BOT_LOGIN}", "-c", "user.email=348581487+bluepilot-sync[bot]@users.noreply.github.com"]
HOLD_LABEL = "sync-hold"


class Git:
  def __init__(self, cwd):
    self.cwd = Path(cwd)

  def __call__(self, *args: str, env: dict | None = None) -> str:
    return subprocess.run(["git", *args], cwd=self.cwd, check=True, stdout=subprocess.PIPE, text=True, env=env).stdout.strip()

  def ok(self, *args: str) -> bool:
    return subprocess.run(["git", *args], cwd=self.cwd, capture_output=True).returncode == 0

  def is_ancestor(self, a: str, b: str) -> bool:
    return self.ok("merge-base", "--is-ancestor", a, b)


def job_branch(target: str) -> str:
  return f"bpx-sync/{target}"


def pick_q(odbc: Git, p: str, pin: str, bp_full: str) -> str:
  """The current pin when it already has P (a sync never moves bp-full work in that it doesn't need), else bp-full's tip."""
  return pin if odbc.is_ancestor(p, pin) else bp_full


def pick_r(panda: Git, u: str, pin: str, bp_panda: str) -> str | None:
  """Like pick_q: the current pin when it already has U, else bp-panda's tip when that has it. None when bp-panda doesn't
  have U yet: sunnypilot's panda commit has to be merged into bp-panda first, by a person (a PR in bluepilot-panda)."""
  if panda.is_ancestor(u, pin):
    return pin
  return bp_panda if panda.is_ancestor(u, bp_panda) else None


def panda_managed(git: Git, commit: str) -> bool:
  """The commit's .gitmodules takes panda from BluePilotDev/bluepilot-panda: only then does the job choose panda's pin."""
  url = subprocess.run(["git", "config", "--blob", f"{commit}:.gitmodules", "--get", "submodule.panda.url"],
                       cwd=git.cwd, capture_output=True, text=True).stdout.strip()
  return url.removesuffix("/").removesuffix(".git").lower() == PANDA_URL.removesuffix(".git").lower()


def merge_tree(git: Git, ours: str, theirs: str) -> tuple[str, list[str]]:
  """The merged tree and the conflicted paths, without touching a work tree or index."""
  out = subprocess.run(["git", "merge-tree", "--write-tree", "--name-only", "--no-messages", ours, theirs],
                       cwd=git.cwd, capture_output=True, text=True)
  lines = out.stdout.split("\n")
  # exit 1 means conflicts or an error; only a real result starts with the merged tree's ID
  if out.returncode not in (0, 1) or len(lines[0]) != 40:
    raise RuntimeError(f"merge-tree {ours} {theirs} failed: {out.stderr}")
  return lines[0], [line for line in lines[1:] if line]


def bp_full_head(git: Git, full: str, p: str, branch: str | None) -> tuple[str, list[str]]:
  """Step 1's PR head and the conflicts in building it. P, or the job branch when it carries someone's commits (with P
  merged on top if it lacks P), and then bp-full merged on top of that: ford-op/opendbc only merges a PR whose head
  contains its base. Every merge has the branch as first parent, so the branch only fast-forwards.
  ("", conflicts) when it can't be built."""
  head = p
  if branch and not git.is_ancestor(branch, full) and not git.is_ancestor(branch, p):
    if git.is_ancestor(p, branch):
      head = branch
    else:
      tree, conflicts = merge_tree(git, branch, p)
      if conflicts:
        return "", conflicts
      head = git(*BOT, "commit-tree", tree, "-p", branch, "-p", p, "-m", f"Merge {p[:8]} into {BP_FULL_BRANCH}")
  if not git.is_ancestor(full, head):
    tree, conflicts = merge_tree(git, head, full)
    if conflicts:
      return "", conflicts
    head = git(*BOT, "commit-tree", tree, "-p", head, "-p", full, "-m", f"Merge bp-full {full[:8]} into {BP_FULL_BRANCH}")
  return head, []


@dataclass
class Plan:
  action: str  # "nothing", "conflict" (nothing is pushed) or "ready" (commit is the job branch's head)
  base: str = ""  # the target or the job branch: what T is merged into
  commit: str = ""
  conflicts: list[str] = field(default_factory=list)  # merging T: other than opendbc_repo (and panda, when the job sets it)
  pin_conflicted: bool = False
  panda_conflicted: bool = False
  against_target: bool = False  # the conflicts are between the open job branch and a target that moved since


def plan(git: Git, target_name: str, target: str, t: str, q: str, branch: str | None, r: str | None = None) -> Plan:
  """Merge T into the target (or into the job branch when one is open), with opendbc_repo at Q, and panda at R when given
  (None: panda merges like any other path)."""
  if (git.is_ancestor(t, target) and git("rev-parse", f"{target}:opendbc_repo") == q
      and (r is None or git("rev-parse", f"{target}:panda") == r)):
    return Plan("nothing")
  # an open sync PR's branch only ever moves forward (a later T is merged on top); one already in the target is done
  base = branch if branch and not git.is_ancestor(branch, target) else target
  tree, conflicts = merge_tree(git, base, t)
  resolved = ("opendbc_repo",) if r is None else ("opendbc_repo", "panda")
  others = [c for c in conflicts if c not in resolved]
  if others:
    return Plan("conflict", base, conflicts=others)
  pin_conflicted = "opendbc_repo" in conflicts
  panda_conflicted = r is not None and "panda" in conflicts
  with tempfile.TemporaryDirectory() as tmp:
    env = {**os.environ, "GIT_INDEX_FILE": os.path.join(tmp, "index")}
    git("read-tree", tree, env=env)
    git("update-index", "--cacheinfo", f"160000,{q},opendbc_repo", env=env)
    if r is not None:
      git("update-index", "--cacheinfo", f"160000,{r},panda", env=env)
    tree = git("write-tree", env=env)
  if tree == git("rev-parse", f"{base}^{{tree}}") and git.is_ancestor(t, base):
    commit = base
  else:
    parents = ["-p", base] + ([] if git.is_ancestor(t, base) else ["-p", t])
    panda = "" if r is None else f" panda: {PANDA} {PANDA_BRANCH} {r[:8]}."
    commit = git(*BOT, "commit-tree", tree, *parents, "-m", f"Merge bp-sunnypilot {t[:8]} into {target_name}",
                 "-m", f"opendbc_repo: ford-op/opendbc bp-full {q[:8]}.{panda} Built by the BPx sync job (#225).")
  if base != target:
    # GitHub refuses a PR that conflicts with its base and runs no CI on it: waiting would time out forever
    _, against = merge_tree(git, target, commit)
    if against:
      return Plan("conflict", base, conflicts=against, against_target=True)
  return Plan("ready", base, commit=commit, pin_conflicted=pin_conflicted, panda_conflicted=panda_conflicted)


def overlap(git: Git, base: str, t: str, hooks_text: str) -> list[str]:
  """Files on the hook list that bp-sunnypilot changed since the merge base (opendbc_repo and panda are the job's to resolve)."""
  changed = git("diff", "--no-renames", "--name-only", base, t).splitlines()
  return sorted(set(changed) & (listed_hooks(hooks_text) - {"opendbc_repo", "panda"}))


@dataclass
class Summary:
  target: str
  t: str
  p: str
  q: str
  commits: list[str]  # "<short sha> <subject>", newest first, at most 200
  total: int
  pin_conflicted: bool
  overlap: list[str]
  firmware: list[str]  # panda safety sources (not tests) that differ between the old pin and Q
  lib_old: str  # the library at the old pin and at Q, as labels
  lib_new: str
  bp_full_pr: int | None  # the ford-op/opendbc PR step 1 merged in this run
  panda_old: str = ""  # the target's panda pin and the sync's, when the job sets panda (else both "")
  panda_new: str = ""
  panda_conflicted: bool = False


def files(paths: list[str]) -> str:
  return ", ".join(f"`{p}`" for p in paths)


def count(n: int) -> str:
  return "1 file" if n == 1 else f"{n} files"


def commit_link(repo: str, sha: str) -> str:
  return f"[`{sha[:8]}`](https://github.com/{repo}/commit/{sha})"


def fenced(lines: list[str]) -> list[str]:
  """Upstream-written text in a code block, where GitHub doesn't act on "Fixes #N"; the fence outgrows any backticks in it."""
  longest = max([len(run) for line in lines for run in re.findall(r"`+", line)] or [0])
  fence = "`" * max(3, longest + 1)
  return [f"{fence}text", *lines, fence]


def pr_body(s: Summary) -> str:
  merged = f" (merged by ford-op/opendbc#{s.bp_full_pr})" if s.bp_full_pr else ""
  pins = f"bp-sunnypilot's pin {commit_link(ODBC, s.p)}{merged}; `opendbc_repo` → {commit_link(ODBC, s.q)}"
  resolved = ([f"`opendbc_repo` (→ `{s.q[:8]}`)"] if s.pin_conflicted else []) + ([f"`panda` (→ `{s.panda_new[:8]}`)"] if s.panda_conflicted else [])
  rows = [f"| ✅ | opendbc | ford-op/opendbc `bp-full` contains {pins} |",
          f"| ✅ | Conflicts | {', '.join(resolved)}, resolved by the job |" if resolved else "| ✅ | Conflicts | none |"]
  if s.overlap:
    rows.append(f"| ⚠️ | Overlap | {count(len(s.overlap))} on the hook list that bp-sunnypilot changed, listed below: the review comment looks at each |")
  else:
    rows.append("| ✅ | Overlap | none |")
  if "opendbc/safety/modes/ford.h" in s.firmware:
    rows.append(f"| ⚠️ | Panda firmware | Ford safety changes ({files(s.firmware)}) |")
  elif s.firmware:
    rows.append(f"| ✅ | Panda firmware | upstream safety changes only ({files(s.firmware)}) |")
  else:
    rows.append("| ✅ | Panda firmware | unchanged |")
  rows.append(f"| ✅ | Library | unchanged at {s.lib_old} |" if s.lib_old == s.lib_new else f"| ⚠️ | Library | moves {s.lib_old} → {s.lib_new} |")
  if s.panda_old != s.panda_new:
    rows.append(f"| ⚠️ | Panda pin | moves {commit_link(PANDA, s.panda_old)} → {commit_link(PANDA, s.panda_new)} on `{PANDA_BRANCH}`: "
                + "every device flashes new panda firmware, so the job holds this PR for a maintainer |")
  more = [f"…and {s.total - len(s.commits)} more"] if s.total > len(s.commits) else []
  notes = ([f"- `opendbc_repo`: both sides moved it; the job set it to ford-op/opendbc `bp-full` `{s.q[:8]}`"] if s.pin_conflicted else [])
  notes += ([f"- `panda`: both sides moved it; the job set it to {PANDA} `{PANDA_BRANCH}` `{s.panda_new[:8]}`"] if s.panda_conflicted else [])
  return "\n".join([
    f"❌ **Merge commit only: never squash or rebase.** A squash or rebase leaves bp-sunnypilot's commits out of `{s.target}`.",
    "",
    "Refs #225",
    "Device impact: Both",
    "",
    f"Automated sync of bp-sunnypilot {commit_link(REPO, s.t)} into `{s.target}`, {s.total} commits, with `opendbc_repo` resolved by the job.",
    "The job merges this with a merge commit once the required checks pass, unless the review holds it: with overlap files, "
    + "a review that doesn't start with \"Good to merge\", or no review, adds the `sync-hold` label, and so does a move of the "
    + "panda pin. A held PR waits until a "
    + "maintainer merges it by hand with a merge commit (closing it is the no), even when a later upstream commit's review is "
    + "good. The other rows inform, they don't block.",
    "",
    "| | Check | Result |",
    "|---|---|---|",
    *rows,
    "",
    "### Upstream commits",
    *fenced(s.commits), *more,
    "",
    "### Conflicts",
    *(notes or ["None."]),
    "",
    "### Files upstream changed that BluePilot also changes",
    *([f"- `{f}`" for f in s.overlap] or ["None."]),
    "",
    "## Validation",
    *[f"- [ ] {c}" for c in required_checks(s.target)],
    "",
  ])


def issue_body(*, step: int, target: str, t: str, p: str, q: str, reason: str, fix: str, start: str = "", link: str = "",
               files: list[str] | tuple = (), r: str = "") -> str:
  """The one "needs a maintainer" issue: what waits and why, and how to finish it by hand.
  fix: "merge" (redo the merge from start), "merge-target" (merge the moved target into the job branch), "push" (a fix)."""
  repo, branch = (ODBC, BP_FULL_BRANCH) if step == 1 else (REPO, job_branch(target))
  base = "bp-full" if step == 1 else target
  commands = [f"git clone --filter=blob:none https://github.com/{repo}.git && cd {repo.split('/')[1]}"]
  if fix == "push":
    commands += [f"git checkout -B {branch} origin/{branch}", "# fix what the check reports and commit it, then:"]
  else:
    commands.append(f"git checkout -B {branch} origin/{start or branch}")
    if fix == "merge-target":
      commands.append(f"git merge --no-ff origin/{base}")
    elif step == 1:
      commands.append(f"git merge --no-ff {p}")
    else:
      commands += [f"git merge --no-ff --no-commit {t}", f"git update-index --cacheinfo 160000,{q},opendbc_repo"]
      if r:
        commands.append(f"git update-index --cacheinfo 160000,{r},panda")
    commands += ["# resolve the files listed above and git add them, then:", "git commit"]
  # from the target, the new merge may replace a branch a closed sync PR left behind
  lease = "--force-with-lease " if step == 2 and fix == "merge" and start != branch else ""
  commands.append(f"git push {lease}origin {branch}")
  lines = [f"The BPx sync job (#225) can't finish on its own. Step {step} ({base}) is waiting: {reason}", "",
           f"- bp-sunnypilot: {commit_link(REPO, t)}, pinning ford-op/opendbc {commit_link(ODBC, p)}"]
  if link:
    lines.append(f"- {link}")
  if files:
    lines += ["", "Conflicted files:", *[f"- `{f}`" for f in files]]
  return "\n".join([
    *lines, "",
    "To finish it by hand (LFS isn't needed: `export GIT_LFS_SKIP_SMUDGE=1`):",
    "```sh", *commands, "```",
    f"The job then merges `{branch}` into `{base}` on green. Run it again (Actions → bpx sync → Run workflow, target `{target}`),",
    "or wait for the next bp-sunnypilot publish: it picks up where this stopped and closes this issue when the sync goes through.",
    "",
  ])


def panda_issue_body(*, target: str, t: str, u: str, pin: str) -> str:
  """The "needs a maintainer" issue when bp-sunnypilot moved panda to a sunnypilot commit bp-panda doesn't have yet."""
  branch = f"sync/panda-{u[:8]}"
  commands = [
    f"git clone https://github.com/{PANDA}.git && cd {PANDA.split('/')[1]}",
    f"git fetch https://github.com/{PANDA_UPSTREAM}.git {u}",
    f"git checkout -b {branch} origin/{PANDA_BRANCH}",
    f"git merge --no-ff {u}",
    "# resolve any conflicts with BluePilot's panda changes and git add them, then git commit, and:",
    f"git push origin {branch}",
    f"gh pr create -R {PANDA} --base {PANDA_BRANCH} --head {branch}",
  ]
  return "\n".join([
    f"The BPx sync job (#225) can't finish on its own. Step 2 ({target}) is waiting: bp-sunnypilot {commit_link(REPO, t)} moves "
    + f"`panda` to {PANDA_UPSTREAM} {commit_link(PANDA_UPSTREAM, u)}, and `{PANDA_BRANCH}` doesn't contain it yet.", "",
    f"- `{target}` pins {PANDA} {commit_link(PANDA, pin)}",
    f"- Merge exactly {commit_link(PANDA_UPSTREAM, u)} (the commit bp-sunnypilot pins, not {PANDA_UPSTREAM}'s `master` tip) "
    + f"into `{PANDA_BRANCH}` with a PR, and merge that PR once its checks pass:", "",
    "```sh", *commands, "```",
    f"The next sync run then pins the `{PANDA_BRANCH}` commit that has it. Run it again (Actions → bpx sync → Run workflow, target "
    + f"`{target}`), or wait for the next bp-sunnypilot publish: it closes this issue when the sync goes through.",
    "",
  ])


def hold_body(*, target: str, pr: str, t: str, integration: str, why: str, review: tuple[str, str] | None, overlap: list[str], held: bool) -> str:
  """The "needs a maintainer" issue for a held sync PR: why, where to look, and how to release or refuse it."""
  up = f"bp-sunnypilot {commit_link(REPO, t)} on `{target}` {commit_link(REPO, integration)}"
  if review:
    seen = f"- Review of {up}: {first_line(review[0])} ([the review comment]({review[1]}))"
  else:
    seen = f"- No review was posted for bp-sunnypilot `{t[:8]}` on `{target}` `{integration[:8]}`: the review job failed or posted nothing."
  return "\n".join([
    f"The BPx sync job (#225) is holding sync PR #{pr} (bp-sunnypilot into `{target}`): {why}. It won't merge it on its own.",
    "",
    f"- Sync PR: #{pr}",
    seen,
    *([f"- #{pr} was already held on an earlier upstream commit: its earlier review comments still apply."] if held else []),
    "",
    "Files upstream changed that BluePilot also changes:",
    *([f"- `{f}`" for f in overlap] or ["None."]),
    "",
    "What to look at: the review's first line names the file and what to check, and its table has a row per file. "
    + "Without a review, compare upstream's change with BluePilot's change in each file above. The required checks still run on the PR.",
    "",
    f"To release it, merge #{pr} by hand with a merge commit (never squash or rebase). The job closes this issue once `{target}` has the sync.",
    "",
    f"To refuse it, close #{pr}. The next run starts a new sync PR from `{target}`, and it is reviewed again.",
    "",
  ])


# --- the job: everything below talks to GitHub ---

def gh(token: str, *args: str, check: bool = True) -> str:
  return subprocess.run(["gh", *args], check=check, stdout=subprocess.PIPE, text=True, env={**os.environ, "GH_TOKEN": token}).stdout.strip()


def push_url(token: str, repo: str) -> str:
  return f"https://x-access-token:{token}@github.com/{repo}.git"


def output(**values: object) -> None:
  """Step outputs, each with its own random delimiter: a value (a file name, say) can't end it and forge another output."""
  with open(os.environ.get("GITHUB_OUTPUT", "/dev/stdout"), "a") as f:
    for key, value in values.items():
      delimiter = secrets.token_hex(16)
      if delimiter in str(value):
        raise ValueError(f"output {key} holds its delimiter")
      f.write(f"{key}<<{delimiter}\n{value}\n{delimiter}\n")


def require(ok: bool, what: str) -> None:
  if not ok:
    sys.exit(f"::error::{what}")


def env_sha(name: str) -> str:
  value = os.environ[name]
  require(bool(SHA.fullmatch(value)), f"{name} isn't a commit ID")
  return value


def env_number(name: str) -> str:
  value = os.environ[name]
  require(value.isdigit(), f"{name} isn't a number")
  return value


def ensure(git: Git, sha: str) -> None:
  if not git.ok("cat-file", "-e", f"{sha}^{{commit}}"):
    git("fetch", "-q", "--no-tags", "origin", sha)


def opendbc() -> Git:
  """ford-op/opendbc's history without file contents; merge-tree fetches the few blobs it needs."""
  path = Path(os.environ.get("RUNNER_TEMP", tempfile.gettempdir())) / "bpx-opendbc"
  if not path.exists():
    subprocess.run(["git", "clone", "-q", "--filter=blob:none", "--no-checkout", f"https://github.com/{ODBC}.git", str(path)], check=True)
  odbc = Git(path)
  odbc("fetch", "-q", "--no-tags", "origin", "+refs/heads/bp-full:refs/remotes/origin/bp-full")
  return odbc


def panda_repo() -> Git:
  """BluePilotDev/bluepilot-panda's history without file contents, with bp-panda fetched."""
  path = Path(os.environ.get("RUNNER_TEMP", tempfile.gettempdir())) / "bpx-panda"
  if not path.exists():
    subprocess.run(["git", "clone", "-q", "--filter=blob:none", "--no-checkout", PANDA_URL, str(path)], check=True)
  panda = Git(path)
  panda("fetch", "-q", "--no-tags", "origin", f"+refs/heads/{PANDA_BRANCH}:refs/remotes/origin/{PANDA_BRANCH}")
  return panda


def ensure_panda(panda: Git, sha: str) -> None:
  """A commit bp-panda doesn't have yet is only in sunnypilot's panda."""
  if not panda.ok("cat-file", "-e", f"{sha}^{{commit}}") and not panda.ok("fetch", "-q", "--no-tags", "origin", sha):
    panda("fetch", "-q", "--no-tags", f"https://github.com/{PANDA_UPSTREAM}.git", sha)


def remote_branch(git: Git, branch: str) -> str | None:
  """Fetch a branch if it exists; its head."""
  ref = f"refs/heads/{branch}"
  # ls-remote matches the end of a ref name (refs/heads/x/refs/heads/bp-7.1 too): only the exact name counts
  if not any(line.split("\t")[1] == ref for line in git("ls-remote", "origin", ref).splitlines()):
    return None
  git("fetch", "-q", "--no-tags", "origin", f"+refs/heads/{branch}:refs/remotes/origin/{branch}")
  return git("rev-parse", f"origin/{branch}")


def mirror(bp: Git) -> tuple[str, str]:
  """T and P."""
  t = remote_branch(bp, "bp-sunnypilot")
  assert t
  return t, bp("rev-parse", f"{t}:opendbc_repo")


def open_pr(token: str, repo: str, head: str, base: str) -> str:
  """The job's open PR from its own branch (not a fork's branch with the same name)."""
  return gh(token, "pr", "list", "-R", repo, "--head", head, "--base", base, "--state", "open", "--json", "number,isCrossRepository",
            "-q", "map(select(.isCrossRepository | not)) | .[0].number // empty")


def refused(token: str, repo: str, head: str, base: str, sha: str) -> bool:
  """The branch is where a closed sync PR left it: closing the PR refused that branch. A hand resolve pushed since isn't."""
  return sha in gh(token, "pr", "list", "-R", repo, "--head", head, "--base", base, "--state", "closed",
                   "--json", "headRefOid,isCrossRepository", "-q", "map(select(.isCrossRepository | not)) | .[].headRefOid").split()


def upsert_pr(token: str, repo: str, head: str, base: str, title: str, body: str) -> str:
  pr = open_pr(token, repo, head, base)
  if pr:
    gh(token, "pr", "edit", pr, "-R", repo, "--title", title, "--body", body)
    return pr
  return gh(token, "pr", "create", "-R", repo, "--head", head, "--base", base, "--title", title, "--body", body).rsplit("/", 1)[-1]


def required_checks(target: str) -> tuple[str, ...]:
  return (*REQUIRED, PR_METADATA_CHECK) if target == "bp-dev" else REQUIRED


def wait_checks(token: str, repo: str, pr: str, head: str, names: tuple, minutes: int = 45) -> tuple[str, str]:
  """("pass" | "fail" | "timeout", links to the failed checks). Only the PR's own runs count: step 1's head is a bp-opendbc
  commit whose push runs are green already. Skipped counts as passed, as in branch protection; cancelled as still pending."""
  for _ in range(minutes * 3):
    # only trust checks for the new head: right after a push the PR can still show the old one's
    if gh(token, "pr", "view", pr, "-R", repo, "--json", "headRefOid", "-q", ".headRefOid", check=False) == head:
      out = gh(token, "pr", "checks", pr, "-R", repo, "--json", "name,bucket,event,link", check=False)  # exits non-zero while pending
      checks = [c for c in json.loads(out or "[]") if c["name"] in names
                and c["event"] == ("" if c["name"] == PR_METADATA_CHECK else "pull_request")]
      failed = [c for c in checks if c["bucket"] == "fail"]
      if failed:
        return "fail", ", ".join(f"[{c['name']}]({c['link']})" for c in failed)
      # a name passes only when every run with it has: a check can run twice on one commit, and GitHub refuses the
      # merge while either copy runs
      if all(any(c["name"] == n for c in checks) and all(c["bucket"] in ("pass", "skipping") for c in checks if c["name"] == n)
             for n in names):
        return "pass", ""
    time.sleep(20)
  return "timeout", ""


def merge_pr(token: str, repo: str, pr: str, head: str, branch: str, subject: str, body: str) -> None:
  text = gh(token, "pr", "view", pr, "-R", repo, "--json", "body", "-q", ".body")
  gh(token, "pr", "edit", pr, "-R", repo, "--body", text.replace("\n- [ ] ", "\n- [x] "))
  # our own message: GitHub's default would add co-authors. Only the head this job checked.
  gh(token, "pr", "merge", pr, "-R", repo, "--merge", "--match-head-commit", head, "--subject", subject, "--body", body)
  gh(token, "api", "-X", "DELETE", f"repos/{repo}/git/refs/heads/{branch}")


def issue_title(target: str) -> str:
  return f"BPx sync into {target} needs a maintainer"


def find_issue(token: str, target: str) -> str:
  title = issue_title(target)
  return gh(token, "issue", "list", "-R", REPO, "--state", "open", "--search", f'in:title "{title}"', "--json", "number,title",
            "-q", f"map(select(.title == {json.dumps(title)})) | .[0].number // empty")


def report(token: str, target: str, body: str) -> tuple[str, bool]:
  """Write the one issue; (its number, whether this is news). The same stuck state is left as it is."""
  num = find_issue(token, target)
  if not num:
    return gh(token, "issue", "create", "-R", REPO, "--title", issue_title(target), "--body", body).rsplit("/", 1)[-1], True
  if gh(token, "issue", "view", num, "-R", REPO, "--json", "body", "-q", ".body").strip() == body.strip():
    return num, False
  gh(token, "issue", "edit", num, "-R", REPO, "--body", body)
  return num, True


def stuck(token: str, target: str, body: str, what: str) -> tuple[str, int]:
  """Record a stuck state. The run fails only when the state is new or changed: public-sync starts a run every few hours."""
  num, news = report(token, target, body)
  if news:
    print(f"::error::{what}; see #{num}")
    return num, 1
  print(f"::notice::still waiting, as #{num} already says: {what}")
  return num, 0


def close_issue(token: str, target: str, why: str) -> None:
  num = find_issue(token, target)
  if num:
    gh(token, "issue", "close", num, "-R", REPO, "--comment", why)


def marker(up: str, integration: str) -> str:
  """A review belongs to an upstream commit AND the integration commit it was read against: one for an older target is
  not a review of what the PR would merge now."""
  return f"<!-- bpx-sync-review {up} {integration} -->"


GOOD, LOOK, STOP = "✅ Good to merge", "⚠️ Needs a look:", "❌ Do not merge:"  # the review's verdicts, as its first line starts


def first_line(text: str) -> str:
  """A review's first line, after the job's marker."""
  return next((line.strip() for line in text.splitlines() if line.strip() and not line.startswith("<!-- bpx-sync-review ")), "")


def verdict(text: str) -> str:
  """GOOD, LOOK or STOP; "" when the first line is none of them (which holds the PR, like LOOK and STOP)."""
  return next((v for v in (GOOD, LOOK, STOP) if first_line(text).startswith(v)), "")


def hold_reason(overlap: bool, review: str | None, held: bool, panda_moved: bool = False) -> str:
  """Why the sync PR waits for a person, or "" to merge on green. review: this upstream commit's review, None when none was
  posted; held: the PR already has the hold label; panda_moved: the sync moves the panda pin (every device reflashes).
  The review can only add a hold, and a hold stays until a hand merge."""
  reason = PANDA_HOLD if panda_moved else ""
  if overlap and not reason:
    reason = ("the review of the overlap files is missing" if review is None else
              {GOOD: "", LOOK: "the review says it needs a look", STOP: "the review says do not merge"}.get(
                verdict(review), "the review's first line isn't one of its three verdicts"))
  return reason or ("it was held on an earlier upstream commit, and a hold stays until a person merges it" if held else "")


def review_comment(token: str, on: str, up: str, integration: str) -> tuple[str, str] | None:
  """The review posted for this pair and its link. Only the App's own comments count: anyone can comment on a PR, and a
  forged one must neither stand in for the review nor stop it from being asked for."""
  out = gh(token, "api", f"repos/{REPO}/issues/{on}/comments", "--paginate", "-q", ".[] | @json")
  return next(((c["body"], c["html_url"]) for c in map(json.loads, out.splitlines())
               if c["user"]["login"] == BOT_LOGIN and c["body"].startswith(marker(up, integration))), None)


def reviewed(token: str, on: str, up: str, integration: str) -> bool:
  return review_comment(token, on, up, integration) is not None


def want_review(token: str, on: str, **inputs: object) -> None:
  """Hand the review job its inputs, once per upstream and integration commit. The review job holds no App token (bpx-sync.yml)."""
  if not reviewed(token, on, str(inputs["up"]), str(inputs["integration"])):
    output(review=json.dumps({"on": on, **inputs}))


def library_label(odbc: Git, commit: str, tags: dict[str, str]) -> str:
  lib = odbc("rev-parse", f"{commit}:opendbc/bluepilot_lateral")
  return f"`{tags[lib]}`" if lib in tags else f"`{lib[:8]}`"


def library_tags() -> dict[str, str]:
  out = subprocess.run(["git", "ls-remote", "--tags", "https://github.com/BluePilotDev/bluepilot-lateral.git"],
                       check=True, stdout=subprocess.PIPE, text=True).stdout
  tags: dict[str, str] = {}
  for line in out.splitlines():
    sha, ref = line.split("\t")
    tags[sha] = ref.removeprefix("refs/tags/").removesuffix("^{}")  # an annotated tag's commit is on its ^{} line
  return tags


def step_bp_full(target: str) -> int:
  """Step 1: bp-full has P, or a PR merging P into it is merged on green. Output ready=yes lets step 2 run."""
  bp_token, odbc_token = os.environ["BP_TOKEN"], os.environ["ODBC_TOKEN"]
  t, p = mirror(Git("."))
  odbc = opendbc()
  ensure(odbc, p)
  full = odbc("rev-parse", "origin/bp-full")
  if odbc.is_ancestor(p, full):
    print(f"bp-full already contains {p[:8]}")
    output(ready="yes")
    return 0
  branch = remote_branch(odbc, BP_FULL_BRANCH)
  head, conflicts = bp_full_head(odbc, full, p, branch)
  def issue(**kw: Any) -> str:
    return issue_body(step=1, target=target, t=t, p=p, q="", **kw)
  pr = open_pr(odbc_token, ODBC, BP_FULL_BRANCH, "bp-full")
  if conflicts:
    built_on = branch and not odbc.is_ancestor(branch, full) and not odbc.is_ancestor(branch, p)
    num, rc = stuck(bp_token, target, issue(fix="merge", start=BP_FULL_BRANCH if built_on else "bp-full", files=conflicts,
                                                 link=f"Open PR: ford-op/opendbc#{pr}" if pr else "",
                                                 reason=f"merging bp-sunnypilot's opendbc pin `{p[:8]}` into `bp-full` conflicts in {count(len(conflicts))}."),
                    f"merging {p[:8]} into bp-full conflicts")
    want_review(bp_token, num, repo=ODBC, base=odbc("merge-base", full, p), up=p, integration=full, q="", files=conflicts, conflicts=conflicts)
    return rc
  if head != branch:
    odbc("push", "-q", "--no-verify", push_url(odbc_token, ODBC), f"{head}:refs/heads/{BP_FULL_BRANCH}")
  body = "\n".join([
    f"Merges {commit_link(ODBC, p)}, the ford-op/opendbc commit that bp-sunnypilot {commit_link(REPO, t)} pins, into `bp-full`.",
    "Opened by the BPx sync job (BluePilotDev/bluepilot#225), which merges it with a merge commit once the required checks pass.", "",
    "## Validation", *[f"- [ ] {c}" for c in ODBC_REQUIRED], ""])
  pr = upsert_pr(odbc_token, ODBC, BP_FULL_BRANCH, "bp-full", f"sync: bp-sunnypilot's opendbc pin {p[:8]} into bp-full", body)
  print(f"ford-op/opendbc#{pr}")
  result, links = wait_checks(odbc_token, ODBC, pr, head, ODBC_REQUIRED)
  if result == "pass":
    merge_pr(odbc_token, ODBC, pr, head, BP_FULL_BRANCH, f"Merge bp-sunnypilot's opendbc pin {p[:8]} into bp-full (#{pr})",
             f"Merged on green by the BPx sync job (BluePilotDev/bluepilot#225), for bp-sunnypilot {t[:8]}.")
    output(ready="yes", bp_full_pr=pr)
    return 0
  if result == "fail":
    return stuck(bp_token, target, issue(fix="push", link=f"ford-op/opendbc#{pr}, failing: {links}",
                                              reason=f"ford-op/opendbc#{pr} (bp-sunnypilot's pin into `bp-full`) has a failing required check."),
                 f"ford-op/opendbc#{pr}: a required check failed")[1]
  print(f"::notice::ford-op/opendbc#{pr}: checks still running after 45 minutes; the next run picks it up")
  output(ready="no")
  return 0


def prepare(target: str) -> int:
  """Step 2: build the merge of T into the target with opendbc_repo = Q, push the job branch and open or update the PR."""
  token = os.environ["BP_TOKEN"]
  bp = Git(".")
  t, p = mirror(bp)
  branch = job_branch(target)
  target_sha = remote_branch(bp, target)
  require(target_sha is not None, f"no branch {target}")
  assert target_sha
  branch_sha = remote_branch(bp, branch)
  pr = open_pr(token, REPO, branch, target)
  odbc = opendbc()
  pin = bp("rev-parse", f"{target_sha}:opendbc_repo")
  for sha in (p, pin):
    ensure(odbc, sha)
  q = pick_q(odbc, p, pin, odbc("rev-parse", "origin/bp-full"))
  r = panda_pin = None
  if panda_managed(bp, target_sha):
    u, panda_pin = bp("rev-parse", f"{t}:panda"), bp("rev-parse", f"{target_sha}:panda")
    pd = panda_repo()
    for sha in (u, panda_pin):
      ensure_panda(pd, sha)
    r = pick_r(pd, u, panda_pin, pd("rev-parse", f"origin/{PANDA_BRANCH}"))
    if r is None:
      return stuck(token, target, panda_issue_body(target=target, t=t, u=u, pin=panda_pin),
                   f"bp-sunnypilot moved panda to {u[:8]}, which {PANDA_BRANCH} doesn't have yet")[1]
  # a branch a closed sync PR left behind was refused: start again from the target (the push below replaces it)
  built_on = None if branch_sha and not pr and refused(token, REPO, branch, target, branch_sha) else branch_sha
  pl = plan(bp, target, target_sha, t, q, built_on, r)
  if pl.action == "nothing":
    print(f"{target} already contains bp-sunnypilot {t[:8]} and pins {q[:8]}")
    close_issue(token, target, f"Nothing left to do: `{target}` contains bp-sunnypilot `{t[:8]}` and pins `bp-full` `{q[:8]}`.")
    return 0
  if pl.action == "conflict":
    def issue(**kw: Any) -> str:
      return issue_body(step=2, target=target, t=t, p=p, q=q, files=pl.conflicts, link=f"Open sync PR: #{pr}" if pr else "", r=r or "", **kw)
    if pl.against_target:
      body = issue(fix="merge-target",
                        reason=f"the open sync PR's branch `{branch}` conflicts with `{target}`, which moved since, in {count(len(pl.conflicts))}.")
      review = {"base": bp("merge-base", target_sha, pl.base), "up": t, "integration": target_sha}
    else:
      start = branch if pl.base == branch_sha else target
      body = issue(fix="merge", start=start,
                        reason=f"merging bp-sunnypilot into `{start}` conflicts in {count(len(pl.conflicts))}.")
      review = {"base": bp("merge-base", pl.base, t), "up": t, "integration": pl.base}
    num, rc = stuck(token, target, body, f"the sync into {target} conflicts")
    want_review(token, num, repo=REPO, q=q, r=r or "", files=pl.conflicts, conflicts=pl.conflicts, **review)
    return rc
  if pl.commit != branch_sha:
    # may replace a refused branch; the lease refuses if anyone pushed to it since it was read
    bp("push", "-q", "--no-verify", f"--force-with-lease=refs/heads/{branch}:{branch_sha or ''}", push_url(token, REPO),
       f"{pl.commit}:refs/heads/{branch}")
  base = bp("merge-base", target_sha, t)
  tags = library_tags()
  summary = Summary(
    target=target, t=t, p=p, q=q,
    commits=bp("log", "-n", "200", "--format=%h %s", f"{target_sha}..{t}").splitlines(),
    total=int(bp("rev-list", "--count", f"{target_sha}..{t}")),
    pin_conflicted=pl.pin_conflicted,
    overlap=overlap(bp, base, t, bp("show", f"{pl.commit}:.github/bluepilot-hooks.txt")),
    firmware=[f for f in odbc("diff", "--name-only", pin, q, "--", "opendbc/safety").splitlines() if "/tests/" not in f],
    lib_old=library_label(odbc, pin, tags), lib_new=library_label(odbc, q, tags),
    bp_full_pr=int(os.environ["BP_FULL_PR"]) if os.environ.get("BP_FULL_PR") else None,
    panda_old=panda_pin or "", panda_new=r or "", panda_conflicted=pl.panda_conflicted)
  pr = upsert_pr(token, REPO, branch, target, f"sync: bp-sunnypilot {t[:8]} into {target}", pr_body(summary))
  print(f"#{pr} at {pl.commit}")
  output(pr=pr, head=pl.commit, t=t, p=p, q=q, overlap=json.dumps(summary.overlap), integration=target_sha,
         panda_moved="yes" if r is not None and r != panda_pin else "")
  if summary.overlap:
    want_review(token, pr, repo=REPO, base=base, up=t, integration=target_sha, q=q, r=r or "", files=summary.overlap, conflicts=[])
  return 0


def review_prompt(path: str) -> str:
  """The review's prompt: the prompt file and the inputs the sync job handed over (REVIEW)."""
  r = json.loads(os.environ["REVIEW"])
  lines = [Path(path).read_text(), "", "## Inputs", f"- BASE: {r['base']}", f"- UPSTREAM: {r['up']}", f"- INTEGRATION: {r['integration']}"]
  if r["repo"] == ODBC:
    lines.append("- Step 1, in ford-op/opendbc: UPSTREAM is the bp-opendbc commit bp-sunnypilot pins, INTEGRATION is `bp-full`.")
  else:
    lines.append(f"- `opendbc_repo`: resolved by the job to ford-op/opendbc `bp-full` {r['q']}")
    if r.get("r"):
      lines.append(f"- `panda`: resolved by the job to {PANDA} `{PANDA_BRANCH}` {r['r']}")
  lines += [f"- Files that conflict: {', '.join(r['conflicts']) or 'none'}", "- Files to review:", *[f"  - {f}" for f in r["files"]], ""]
  return "\n".join(lines)


def post(path: str) -> int:
  """Post the review job's text as a comment, once per upstream and integration commit. Runs with the App token: it only
  reads the file."""
  token, r = os.environ["BP_TOKEN"], json.loads(os.environ["REVIEW"])
  on, up, integration = str(r["on"]), str(r["up"]), str(r["integration"])
  require(on.isdigit() and bool(SHA.fullmatch(up)) and bool(SHA.fullmatch(integration)), "malformed review inputs")
  text = Path(path).read_text().strip()
  require(bool(text), "the review came back empty")
  if reviewed(token, on, up, integration):
    print(f"#{on} already has a review for {up} on {integration}")
    return 0
  gh(token, "issue", "comment", on, "-R", REPO, "--body", f"{marker(up, integration)}\n{text}")  # an issue or a PR: both take issue comments
  return 0


def merge(target: str) -> int:
  """Step 2, last part: merge the sync PR on green, delete the job branch, close the issue. A PR the review holds (#317)
  isn't merged: it gets the hold label, one comment, and the issue."""
  token, pr, head, t, p, q = os.environ["BP_TOKEN"], env_number("PR"), env_sha("HEAD"), env_sha("T"), env_sha("P"), env_sha("Q")
  integration = env_sha("INTEGRATION")  # the target commit prepare built against, which the review was asked to read
  branch = job_branch(target)
  view = json.loads(gh(token, "pr", "view", pr, "-R", REPO, "--json", "headRefName,baseRefName,isCrossRepository,state,labels"))
  held = HOLD_LABEL in [label["name"] for label in view.pop("labels")]
  require(view == {"headRefName": branch, "baseRefName": target, "isCrossRepository": False, "state": "OPEN"},
          f"#{pr} isn't the job's open PR from {branch} into {target}: {view}")
  overlap = json.loads(os.environ["OVERLAP"])  # no default: without it the job can't tell whether a review was needed
  review = review_comment(token, pr, t, integration)
  why = hold_reason(bool(overlap), review and review[0], held, os.environ.get("PANDA_MOVED") == "yes")
  if why:
    num, rc = stuck(token, target, hold_body(target=target, pr=pr, t=t, integration=integration, why=why, review=review,
                                             overlap=overlap, held=held),
                    f"#{pr} is held: {why}")
    if not held:  # the comment first: the label says it was posted, so a failed comment is tried again on the next run
      gh(token, "pr", "comment", pr, "-R", REPO, "--body",
         f"Held: {why}. The job won't merge this PR on its own; the checks still run. To release it, merge it by hand with a "
         + f"merge commit (never squash or rebase). Closing it is the no. What to look at: #{num}.")
      gh(token, "label", "create", HOLD_LABEL, "-R", REPO, "--force", "--color", "D93F0B",
         "--description", "A sync PR the BPx sync job won't merge on its own: a maintainer merges it by hand")
      gh(token, "pr", "edit", pr, "-R", REPO, "--add-label", HOLD_LABEL)
    return rc
  result, links = wait_checks(token, REPO, pr, head, required_checks(target))
  if result == "pass":
    merge_pr(token, REPO, pr, head, branch, f"Merge bp-sunnypilot {t[:8]} into {target} (#{pr})",
             f"opendbc_repo: ford-op/opendbc bp-full {q[:8]}. Merged on green by the BPx sync job (#225).")
    close_issue(token, target, f"Synced: #{pr} merged bp-sunnypilot `{t[:8]}` into `{target}`.")
    print(f"merged #{pr}")
    return 0
  if result == "fail":
    return stuck(token, target, issue_body(step=2, target=target, t=t, p=p, q=q, fix="push", link=f"Sync PR: #{pr}; failing: {links}",
                                           reason=f"#{pr} has a failing required check. Fix it on the PR's branch." + REPLAY),
                 f"#{pr}: a required check failed; it stays open")[1]
  print(f"::notice::#{pr}: checks still running after 45 minutes; the next run picks it up")
  return 0


def main(argv: list[str]) -> int:
  if argv[1] == "review-prompt":
    print(review_prompt(argv[2]))
    return 0
  if argv[1] == "post":
    return post(argv[2])
  target = os.environ["TARGET"]
  require(target != "bp-sunnypilot", "the target can't be the bp-sunnypilot mirror")
  return {"bp-full": step_bp_full, "prepare": prepare, "merge": merge}[argv[1]](target)


if __name__ == "__main__":
  sys.exit(main(sys.argv))
