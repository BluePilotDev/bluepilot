import io
from contextlib import redirect_stdout
import tempfile
import unittest
import urllib.error
from email.message import Message
from pathlib import Path

from openpilot.selfdrive.test.process_replay.bp_refs import Ref, Source, bp_ref_repo, github_merge_base, ref_bases, ref_sources
from openpilot.tools.lib.url_file import URLFileException


class TestBpRefRepo(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.root = Path(tmp.name)

  def test_bp_sunnypilot_tree_reads_ford_op(self):
    self.assertEqual(bp_ref_repo({}, str(self.root)), "ford-op/bp-sunnypilot")

  def test_full_bluepilot_tree_reads_its_own_repo(self):
    (self.root / "BPVERSION").write_text("7.1\n")
    self.assertEqual(bp_ref_repo({}, str(self.root)), "BluePilotDev/bluepilot")

  def test_ci_repo_does_not_decide(self):
    # a fork's CI (or the mirror's tree) has no refs of its own: the tree picks the source
    self.assertEqual(bp_ref_repo({"GITHUB_REPOSITORY": "someone/bluepilot"}, str(self.root)), "ford-op/bp-sunnypilot")

  def test_override_wins(self):
    (self.root / "BPVERSION").write_text("7.1\n")
    self.assertEqual(bp_ref_repo({"BP_REF_REPO": "someone/bluepilot"}, str(self.root)), "someone/bluepilot")

  def test_empty_override_is_ignored(self):
    self.assertEqual(bp_ref_repo({"BP_REF_REPO": ""}, str(self.root)), "ford-op/bp-sunnypilot")


# A small history. sunnypilot-clean mirrors sunnypilot master S1-S2-S3; bp-sunnypilot merged S1 (B1) and moved on (B2);
# the resolve PR merges S2 (R); the mirror has moved on to S3 since.
FORD_OP = {"S1": [], "S2": ["S1"], "S3": ["S2"], "B0": [], "B1": ["B0", "S1"], "B2": ["B1"],
           "R": ["B1", "S2"], "R_FIX": ["R"], "R_BASE_IN": ["R", "B2"]}
# BluePilotDev/bluepilot's bp-sunnypilot mirrors ford-op's T1-T2; bp-dev merged T1 (D1); bpx_sync.py merges T2 (X), or
# only moves the opendbc pin on top of D1 (PIN)
BLUEPILOT = {"T1": [], "T2": ["T1"], "D0": [], "D1": ["D0", "T1"], "X": ["D1", "T2"], "PIN": ["D1"]}
MIRRORS = {("ford-op/bp-sunnypilot", "sunnypilot-clean"): (FORD_OP, "S3"), ("BluePilotDev/bluepilot", "bp-sunnypilot"): (BLUEPILOT, "T2")}
MIRRORS[("BluePilotDev/bp-sunnypilot", "sunnypilot-clean")] = MIRRORS[("ford-op/bp-sunnypilot", "sunnypilot-clean")]  # after the move


def ancestors(graph, sha):
  seen, todo = set(), [sha]
  while todo:
    c = todo.pop()
    if c not in seen:
      seen.add(c)
      todo += graph[c]
  return seen


def fake_merge_base(repo, mirror, sha):
  """What GitHub's compare API gives as merge_base_commit for {mirror}...{sha} in repo."""
  graph, tip = MIRRORS[(repo, mirror)]
  common = ancestors(graph, tip) & ancestors(graph, sha)
  return next(c for c in common if not any(c != o and c in ancestors(graph, o) for o in common))


class TestRefSources(unittest.TestCase):
  """Source(repo, commit) for BluePilot's cars and for the other cars; commit None = that repo's live ref_commit."""
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.root = Path(tmp.name)

  def sources(self, repo, head_ref, head, base, head_repo=None):
    if repo == "BluePilotDev/bluepilot":
      (self.root / "BPVERSION").write_text("7.1\n")
    env = {"GITHUB_REPOSITORY": repo, "GITHUB_HEAD_REF": head_ref, "BP_PR_HEAD_SHA": head, "BP_PR_BASE_SHA": base,
           "BP_PR_HEAD_REPO": head_repo or repo}
    return ref_sources(env, str(self.root), fake_merge_base)

  def assert_own(self, sources, repo):
    self.assertEqual((sources.bluepilot, sources.others), (Source(repo, None), Source(repo, None)))

  def test_local_run_uses_own_refs(self):
    self.assert_own(ref_sources({}, str(self.root), fake_merge_base), "ford-op/bp-sunnypilot")

  def test_normal_pr_ford_op(self):
    self.assert_own(self.sources("ford-op/bp-sunnypilot", "feat/x", "B2", "B1"), "ford-op/bp-sunnypilot")

  def test_normal_pr_bluepilot(self):
    self.assert_own(self.sources("BluePilotDev/bluepilot", "feat/x", "PIN", "D1"), "BluePilotDev/bluepilot")

  def test_upstream_sync_pr_reads_sunnypilot_at_the_merged_commit(self):
    s = self.sources("ford-op/bp-sunnypilot", "sunnypilot-clean", "S2", "B1")
    self.assertEqual((s.bluepilot, s.others), (Source("ford-op/bp-sunnypilot", None), Source("sunnypilot/ci-artifacts", "S2")))

  def test_resolve_pr_reads_sunnypilot_at_the_merged_commit_after_the_mirror_moved_on(self):
    s = self.sources("ford-op/bp-sunnypilot", "sync/resolve-0badc0de", "R", "B1")
    self.assertEqual((s.bluepilot, s.others), (Source("ford-op/bp-sunnypilot", None), Source("sunnypilot/ci-artifacts", "S2")))

  def test_sync_pr_after_the_move_reads_sunnypilot_at_the_merged_commit(self):
    # BluePilotDev/bluepilot#816: the same repo under its new owner; its own refs stay at the old name until the second
    # PR (GitHub serves the moved repo's files there)
    s = self.sources("BluePilotDev/bp-sunnypilot", "sync/resolve-bp-sunnypilot", "R", "B1")
    self.assertEqual((s.bluepilot, s.others), (Source("ford-op/bp-sunnypilot", None), Source("sunnypilot/ci-artifacts", "S2")))

  def test_resolve_pr_with_a_fix_commit_on_top(self):
    self.assertEqual(self.sources("ford-op/bp-sunnypilot", "sync/resolve-0badc0de", "R_FIX", "B1").others,
                     Source("sunnypilot/ci-artifacts", "S2"))

  def test_resolve_pr_with_the_base_merged_in(self):
    self.assertEqual(self.sources("ford-op/bp-sunnypilot", "sync/resolve-0badc0de", "R_BASE_IN", "B2").others,
                     Source("sunnypilot/ci-artifacts", "S2"))

  def test_resolve_pr_on_the_jobs_branch_reads_sunnypilot_at_the_merged_commit(self):
    s = self.sources("ford-op/bp-sunnypilot", "sync/resolve-bp-sunnypilot", "R", "B1")
    self.assertEqual((s.bluepilot, s.others), (Source("ford-op/bp-sunnypilot", None), Source("sunnypilot/ci-artifacts", "S2")))

  def test_bluepilot_resolve_pr_reads_ford_op_at_the_merged_mirror_commit(self):
    s = self.sources("BluePilotDev/bluepilot", "sync/resolve-bp-dev", "X", "D1")
    self.assertEqual((s.bluepilot, s.others), (Source("BluePilotDev/bluepilot", None), Source("ford-op/bp-sunnypilot", "T2")))

  def test_bpx_sync_pr_reads_ford_op_at_the_merged_mirror_commit(self):
    s = self.sources("BluePilotDev/bluepilot", "bpx-sync/bp-dev", "X", "D1")
    self.assertEqual((s.bluepilot, s.others), (Source("BluePilotDev/bluepilot", None), Source("ford-op/bp-sunnypilot", "T2")))

  def test_mirror_branch_pr_reads_ford_op_at_its_head(self):
    self.assertEqual(self.sources("BluePilotDev/bluepilot", "bp-sunnypilot", "T2", "D1").others, Source("ford-op/bp-sunnypilot", "T2"))

  def test_bpx_sync_pr_that_only_moves_the_pin_is_a_normal_pr(self):
    # nothing new from the mirror: bp-dev already has T1
    self.assert_own(self.sources("BluePilotDev/bluepilot", "bpx-sync/bp-dev", "PIN", "D1"), "BluePilotDev/bluepilot")

  def test_sync_branch_name_from_a_fork_is_a_normal_pr(self):
    s = self.sources("ford-op/bp-sunnypilot", "sunnypilot-clean", "S2", "B1", head_repo="someone/bp-sunnypilot")
    self.assert_own(s, "ford-op/bp-sunnypilot")

  def test_ford_op_sync_branch_name_in_bluepilot_is_a_normal_pr(self):
    self.assert_own(self.sources("BluePilotDev/bluepilot", "sunnypilot-clean", "X", "D1"), "BluePilotDev/bluepilot")

  def test_bluepilot_sync_branch_name_in_ford_op_is_a_normal_pr(self):
    self.assert_own(self.sources("ford-op/bp-sunnypilot", "bpx-sync/bp-sunnypilot", "R", "B1"), "ford-op/bp-sunnypilot")


class TestGithubMergeBase(unittest.TestCase):
  SHA = "397e2c1b4b3eb6bb4aa42d8e61b426faef0cd224"

  def test_reads_the_compare_apis_merge_base(self):
    asked = []
    def opener(req, timeout):
      asked.append((req.full_url, req.get_header("Authorization")))
      return io.BytesIO(b'{"merge_base_commit": {"sha": "6732fcc52a26ad6eda10f436595ca67c892c58cf"}}')
    sha = github_merge_base("ford-op/bp-sunnypilot", "sunnypilot-clean", self.SHA, {"GH_TOKEN": "t0k"}, opener)
    self.assertEqual(sha, "6732fcc52a26ad6eda10f436595ca67c892c58cf")
    self.assertEqual(asked, [(f"https://api.github.com/repos/ford-op/bp-sunnypilot/compare/sunnypilot-clean...{self.SHA}?per_page=1",
                              "Bearer t0k")])

  def assert_fails_naming_what_it_asked(self, opener):
    with self.assertRaises(RuntimeError) as e:
      github_merge_base("ford-op/bp-sunnypilot", "sunnypilot-clean", self.SHA, {}, opener)
    for part in ("ford-op/bp-sunnypilot", "sunnypilot-clean", self.SHA):
      self.assertTrue(part in str(e.exception), part)

  def test_http_error_fails_loudly(self):
    def opener(req, timeout):
      raise urllib.error.HTTPError(req.full_url, 404, "Not Found", Message(), None)
    self.assert_fails_naming_what_it_asked(opener)

  def test_no_merge_base_fails_loudly(self):
    self.assert_fails_naming_what_it_asked(lambda req, timeout: io.BytesIO(b'{"merge_base_commit": null}'))


RAW = "https://raw.githubusercontent.com/{}/refs/heads/process-replay/"


class TestRefBases(unittest.TestCase):
  """(base_url, commit) per car group, as test_processes.py uses them."""
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.root = str(tmp.name)
    self.read = []

  def bases(self, local_commit=None, environ=None, live=None):
    def read(url):
      self.read.append(url)
      if live is None:
        raise URLFileException("404")
      return live
    return ref_bases(local_commit, environ or {}, self.root, read, fake_merge_base)

  def test_local_refs_stay_local_for_every_car(self):
    refs = self.bases("c0ffee")
    local = Ref(RAW.format("sunnypilot/ci-artifacts"), "c0ffee")  # upstream's BASE_URL, for a ref not in fakedata
    self.assertEqual((refs.bluepilot, refs.others, self.read), (local, local, []))

  def test_own_refs_read_the_live_ref_commit(self):
    refs = self.bases(live="c1")
    own = Ref(RAW.format("ford-op/bp-sunnypilot"), "c1")
    self.assertEqual((refs.bluepilot, refs.others), (own, own))
    self.assertEqual(set(self.read), {RAW.format("ford-op/bp-sunnypilot") + "ref_commit"})

  def test_no_published_refs_fail_to_load(self):
    self.assertEqual(self.bases().others.commit, "none-published")

  def test_a_sync_reads_no_live_ref_commit_for_the_source(self):
    env = {"GITHUB_REPOSITORY": "ford-op/bp-sunnypilot", "GITHUB_HEAD_REF": "sync/resolve-0badc0de", "BP_PR_HEAD_SHA": "R",
           "BP_PR_BASE_SHA": "B1", "BP_PR_HEAD_REPO": "ford-op/bp-sunnypilot"}
    refs = self.bases(environ=env, live="c1")
    self.assertEqual(refs.others, Ref(RAW.format("sunnypilot/ci-artifacts"), "S2"))
    self.assertEqual(self.read, [RAW.format("ford-op/bp-sunnypilot") + "ref_commit"])  # Ford's own only

  def test_for_brand(self):
    refs = self.bases("c0ffee")
    self.assertIs(refs.for_brand("FORD"), refs.bluepilot)
    self.assertIs(refs.for_brand("TOYOTA"), refs.others)


class TestVersionBranchRefs(unittest.TestCase):
  """A version branch (bp-X.Y) keeps its own results on process-replay-bp-X.Y; everything else reads process-replay."""
  BP = "https://raw.githubusercontent.com/BluePilotDev/bluepilot/refs/heads/"

  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    (Path(tmp.name) / "BPVERSION").write_text("7.1\n")
    self.root = tmp.name
    self.read = []

  def bases(self, environ):
    def read(url):
      self.read.append(url)
      return "c1"
    return ref_bases(None, {"GITHUB_REPOSITORY": "BluePilotDev/bluepilot"} | environ, self.root, read, fake_merge_base)

  def assert_reads(self, environ, branch):
    refs = self.bases(environ)
    own = Ref(f"{self.BP}{branch}/", "c1")
    self.assertEqual((refs.bluepilot, refs.others), (own, own))
    self.assertEqual(set(self.read), {f"{self.BP}{branch}/ref_commit"})

  def test_pr_into_a_version_branch(self):
    self.assert_reads({"GITHUB_BASE_REF": "bp-7.1", "GITHUB_REF_NAME": "524/merge"}, "process-replay-bp-7.1")

  def test_push_to_a_version_branch(self):
    # Actions sets GITHUB_BASE_REF empty on a push
    self.assert_reads({"GITHUB_BASE_REF": "", "GITHUB_REF_NAME": "bp-7.12"}, "process-replay-bp-7.12")

  def test_pr_into_bp_dev(self):
    self.assert_reads({"GITHUB_BASE_REF": "bp-dev", "GITHUB_REF_NAME": "525/merge"}, "process-replay")

  def test_push_to_bp_dev(self):
    self.assert_reads({"GITHUB_BASE_REF": "", "GITHUB_REF_NAME": "bp-dev"}, "process-replay")

  def test_pr_from_a_version_branch_into_bp_dev(self):
    self.assert_reads({"GITHUB_BASE_REF": "bp-dev", "GITHUB_REF_NAME": "bp-7.1"}, "process-replay")

  def test_names_that_only_start_like_a_version_branch(self):
    for name in ("bp-7.1-dev", "bp-7.1-tony", "bp-7", "xbp-7.1", "bpx-test/bp-7.1"):
      with self.subTest(name=name):
        self.read = []
        self.assert_reads({"GITHUB_BASE_REF": name}, "process-replay")
        self.read = []
        self.assert_reads({"GITHUB_REF_NAME": name}, "process-replay")

  def test_local_run(self):
    self.assert_reads({}, "process-replay")

  def test_sync_pr_reads_its_source_from_the_default_branch(self):
    env = {"GITHUB_BASE_REF": "bp-7.1", "GITHUB_HEAD_REF": "bpx-sync/bp-7.1", "BP_PR_HEAD_SHA": "X", "BP_PR_BASE_SHA": "D1",
           "BP_PR_HEAD_REPO": "BluePilotDev/bluepilot"}
    refs = self.bases(env)
    self.assertEqual(refs.bluepilot, Ref(f"{self.BP}process-replay-bp-7.1/", "c1"))
    self.assertEqual(refs.others, Ref(RAW.format("ford-op/bp-sunnypilot"), "T2"))

  def test_says_which_branch(self):
    out = io.StringIO()
    with redirect_stdout(out):
      self.bases({"GITHUB_BASE_REF": "bp-7.1"})
    self.assertTrue("against BluePilotDev/bluepilot process-replay-bp-7.1 commit c1" in out.getvalue(), out.getvalue())
    out = io.StringIO()
    with redirect_stdout(out):
      self.bases({"GITHUB_BASE_REF": "bp-dev"})
    self.assertTrue("against BluePilotDev/bluepilot commit c1" in out.getvalue(), out.getvalue())


if __name__ == "__main__":
  unittest.main()
