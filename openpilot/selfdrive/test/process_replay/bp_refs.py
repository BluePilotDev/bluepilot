"""BluePilot: where test_processes.py's references come from: a repo's process-replay branch, at which commit.

Every car compares against this repo's own references (tests.yaml publishes them on each merge into the integration
branch). The tree decides which repo that is, not the repo CI runs in: full BluePilot (BPVERSION at the repo root) reads
the references BluePilotDev/bluepilot publishes, bp-sunnypilot reads ford-op/bp-sunnypilot's. That holds for a
developer's local run and for CI in a fork too. BP_REF_REPO (owner/repo) overrides it.

A sync PR compares the other cars against its source's references at the source commit it merges, which checks that the
merge, or a conflict resolution, kept stock behavior. BP_REF_CARS, which run BluePilot lateral, stay on this repo's own.

A version branch (bp-X.Y) keeps its own references on process-replay-bp-X.Y: a PR into it, or a push to it, uses those.
"""
import json
import os
import re
import urllib.request
from fnmatch import fnmatch
from typing import NamedTuple

from openpilot.common.basedir import BASEDIR
from openpilot.tools.lib.url_file import URLFile, URLFileException

BP_REF_CARS = {"FORD"}
DEFAULT_BRANCH = "process-replay"


class Source(NamedTuple):
  repo: str
  commit: str | None  # None: the repo's live ref_commit
  branch: str = DEFAULT_BRANCH  # the repo's branch with the references


class Ref(NamedTuple):
  base_url: str
  commit: str


class Groups[T](NamedTuple):
  bluepilot: T  # BP_REF_CARS
  others: T

  def for_brand(self, car_brand: str) -> T:
    return self.bluepilot if car_brand in BP_REF_CARS else self.others


class Sync(NamedTuple):
  mirror: str  # this repo's branch that mirrors the source
  refs: str  # the repo whose process-replay branch has the source's references
  heads: tuple[str, ...]  # the sync PRs' head branches


SYNCS = {
  # upstream-sync.yml's PR from the sunnypilot master mirror, or its resolve merge; this repo under either owner
  # (BluePilotDev/bluepilot#816)
  "ford-op/bp-sunnypilot": Sync("sunnypilot-clean", "sunnypilot/ci-artifacts", ("sunnypilot-clean", "sync/resolve-*")),
  "BluePilotDev/bp-sunnypilot": Sync("sunnypilot-clean", "sunnypilot/ci-artifacts", ("sunnypilot-clean", "sync/resolve-*")),
  # a PR from the bp-sunnypilot mirror, or bpx_sync.py's resolve of it
  "BluePilotDev/bluepilot": Sync("bp-sunnypilot", "ford-op/bp-sunnypilot", ("bp-sunnypilot", "sync/resolve-*", "bpx-sync/*")),
}


def bp_ref_repo(environ=os.environ, root=BASEDIR) -> str:
  if repo := environ.get("BP_REF_REPO"):
    return repo
  return "BluePilotDev/bluepilot" if os.path.isfile(os.path.join(root, "BPVERSION")) else "ford-op/bp-sunnypilot"


def results_branch(environ) -> str:
  """The branch with this repo's own references: a version branch's own, else the default. The base branch on a PR,
  the pushed branch on a push (Actions sets GITHUB_BASE_REF empty there)."""
  name = environ.get("GITHUB_BASE_REF") or environ.get("GITHUB_REF_NAME", "")
  return f"{DEFAULT_BRANCH}-{name}" if re.fullmatch(r"bp-\d+\.\d+", name) else DEFAULT_BRANCH


def github_merge_base(repo: str, mirror: str, sha: str, environ=os.environ, opener=urllib.request.urlopen) -> str:
  """The newest mirror commit in sha's history, from GitHub's compare API (the CI checkout is shallow)."""
  url = f"https://api.github.com/repos/{repo}/compare/{mirror}...{sha}?per_page=1"
  headers = {"Accept": "application/vnd.github+json"} | ({"Authorization": f"Bearer {t}"} if (t := environ.get("GH_TOKEN")) else {})
  try:
    with opener(urllib.request.Request(url, headers=headers), timeout=30) as r:
      return json.load(r)["merge_base_commit"]["sha"]
  except Exception as e:
    raise RuntimeError(f"no merge base for {repo} {mirror}...{sha}, so no source commit to compare against: {e!r}") from e


def ref_sources(environ, root, merge_base=github_merge_base) -> Groups[Source]:
  """merge_base(repo, mirror, sha): the newest mirror commit in sha's history. CI passes GITHUB_HEAD_REF (set by
  Actions), BP_PR_HEAD_SHA, BP_PR_HEAD_REPO and BP_PR_BASE_SHA (tests.yaml)."""
  own = Source(bp_ref_repo(environ, root), None, results_branch(environ))
  repo, head = environ.get("GITHUB_REPOSITORY", ""), environ.get("BP_PR_HEAD_SHA", "")
  sync = SYNCS.get(repo)
  # only this repo's own branches are sync PRs: a fork's PR can't pick what it is compared against
  if sync is None or not head or environ.get("BP_PR_HEAD_REPO") != repo or \
     not any(fnmatch(environ.get("GITHUB_HEAD_REF", ""), h) for h in sync.heads):
    return Groups(own, own)
  # the merge base, not the head's parents: it stays right with fix commits on top or the base merged in
  source_commit = merge_base(repo, sync.mirror, head)
  if source_commit == merge_base(repo, sync.mirror, environ["BP_PR_BASE_SHA"]):
    return Groups(own, own)  # nothing new from the source (bpx_sync.py moving only the opendbc pin)
  return Groups(own, Source(sync.refs, source_commit))


def base_url(repo: str, branch: str = DEFAULT_BRANCH) -> str:
  return f"https://raw.githubusercontent.com/{repo}/refs/heads/{branch}/"


def read_url(url: str) -> str:
  return URLFile(url, cache=False).read().decode().strip()


def ref_bases(local_commit: str | None, environ=os.environ, root=BASEDIR, read=read_url, merge_base=github_merge_base) -> Groups[Ref]:
  """Ref(base_url, commit) for each car group. local_commit, the local ref_commit file's (--update-refs), stays local for
  every car, with upstream's base URL for a reference that isn't in fakedata."""
  if local_commit:
    local = Ref(base_url("sunnypilot/ci-artifacts"), local_commit)
    return Groups(local, local)
  refs = []
  for cars, (repo, commit, branch) in zip((", ".join(sorted(BP_REF_CARS)), "the other cars"), ref_sources(environ, root, merge_base), strict=True):
    if commit is None:
      try:
        commit = read(base_url(repo, branch) + "ref_commit")
      except URLFileException:
        commit = "none-published"  # their references then fail to load, so the test fails
    where = repo if branch == DEFAULT_BRANCH else f"{repo} {branch}"
    print(f"***** testing {cars} against {where} commit {commit} *****")
    refs.append(Ref(base_url(repo, branch), commit))
  return Groups(*refs)
