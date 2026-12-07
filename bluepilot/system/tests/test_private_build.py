"""A private build (common/bluepilot.py is_private_build): the checkout's git remote is the private repository. These
tests stand a made-up repository in for it (its URL's SHA-256), so they never name the private one."""
import hashlib
import os
import subprocess
import tempfile
from unittest import mock

from openpilot.common import bluepilot
from openpilot.common.test import OpenpilotTestCase

PRIVATE = "github.com/example-org/example-private"
PRIVATE_URLS = (
  "https://github.com/example-org/example-private.git",
  "https://github.com/example-org/example-private",
  "https://github.com/Example-Org/Example-Private/",
  "https://user:token@github.com/example-org/example-private.git",
  "git@github.com:example-org/example-private.git",
  "ssh://git@github.com/example-org/example-private.git",
  "ssh://git@github.com:22/example-org/example-private",
)
PUBLIC_URLS = (
  "https://github.com/example-org/example-public.git",
  "git@github.com:example-org/example-private-fork.git",
  "https://github.com/another-org/example-private.git",
  "https://example.com/example-org/example-private.git",
  "/data/example-org/example-private",
  "",
)


def _git(cwd: str, *args: str) -> None:
  subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True)


class TestNormalizedRemote(OpenpilotTestCase):
  def test_every_form_of_one_url_is_the_same(self):
    for url in PRIVATE_URLS:
      self.assertEqual(bluepilot.normalized_remote(url), PRIVATE, url)
    for url in PUBLIC_URLS:
      self.assertNotEqual(bluepilot.normalized_remote(url), PRIVATE, url)

  def test_the_private_repository_is_a_sha256(self):
    self.assertEqual(len(bytes.fromhex(bluepilot.PRIVATE_REPOSITORY_SHA256)), 32)


class TestPrivateBuild(OpenpilotTestCase):
  """In a git repository of its own: the remote the checked-out branch tracks, else origin, decides."""

  def setup_method(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.repo = tmp.name
    _git(self.repo, "init", "-q", "-b", "main")
    _git(self.repo, "-c", "user.name=t", "-c", "user.email=t@example.com", "commit", "-q", "--allow-empty", "-m", "start")
    for patch in (mock.patch.object(bluepilot, "ROOT", self.repo),
                  mock.patch.object(bluepilot, "PRIVATE_REPOSITORY_SHA256", hashlib.sha256(PRIVATE.encode()).hexdigest()),
                  mock.patch.dict(os.environ)):
      patch.start()
      self.addCleanup(patch.stop)
    os.environ.pop(bluepilot.PRIVATE_BUILD_ENV, None)
    bluepilot._private_checkout.cache_clear()
    self.addCleanup(bluepilot._private_checkout.cache_clear)

  def _private(self) -> bool:
    bluepilot._private_checkout.cache_clear()
    return bluepilot.is_private_build()

  def test_the_branchs_remote_decides(self):
    _git(self.repo, "remote", "add", "origin", PUBLIC_URLS[0])
    _git(self.repo, "remote", "add", "private", PRIVATE_URLS[4])
    _git(self.repo, "config", "branch.main.remote", "private")
    self.assertEqual(bluepilot.checkout_remote(), PRIVATE_URLS[4])
    self.assertTrue(self._private())
    _git(self.repo, "config", "branch.main.remote", "origin")
    self.assertFalse(self._private())

  def test_every_form_of_the_url(self):
    _git(self.repo, "remote", "add", "origin", PUBLIC_URLS[0])
    _git(self.repo, "config", "branch.main.remote", "origin")
    for url in PRIVATE_URLS:
      _git(self.repo, "remote", "set-url", "origin", url)
      self.assertTrue(self._private(), url)
    for url in PUBLIC_URLS[:-1]:
      _git(self.repo, "remote", "set-url", "origin", url)
      self.assertFalse(self._private(), url)

  def test_origin_without_a_tracked_branch(self):
    _git(self.repo, "remote", "add", "origin", PRIVATE_URLS[0])
    self.assertTrue(self._private())  # main tracks nothing
    _git(self.repo, "checkout", "-q", "--detach")
    self.assertTrue(self._private())

  def test_no_remote_or_no_repository_is_public(self):
    self.assertEqual(bluepilot.checkout_remote(), "")
    self.assertFalse(self._private())
    with tempfile.TemporaryDirectory() as empty, mock.patch.object(bluepilot, "ROOT", empty):
      self.assertFalse(self._private())

  def test_the_variable_at_0_runs_it_as_public(self):
    _git(self.repo, "remote", "add", "origin", PRIVATE_URLS[0])
    self.assertTrue(self._private())
    os.environ[bluepilot.PRIVATE_BUILD_ENV] = "0"
    self.assertFalse(bluepilot.is_private_build())
    os.environ[bluepilot.PRIVATE_BUILD_ENV] = "1"
    self.assertTrue(bluepilot.is_private_build())

  def test_git_is_asked_once(self):
    _git(self.repo, "remote", "add", "origin", PRIVATE_URLS[0])
    with mock.patch.object(bluepilot, "checkout_remote", wraps=bluepilot.checkout_remote) as remote:
      bluepilot._private_checkout.cache_clear()
      for _ in range(5):
        self.assertTrue(bluepilot.is_private_build())
    self.assertEqual(remote.call_count, 1)

  def test_not_bluepilot(self):
    _git(self.repo, "remote", "add", "origin", PRIVATE_URLS[0])
    with mock.patch.object(bluepilot, "is_bluepilot", return_value=False):
      self.assertFalse(self._private())
