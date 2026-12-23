import unittest
from tempfile import TemporaryDirectory
from unittest import mock

from bluepilot.ui.layouts.home_bp import HomeLayout, HomeLayoutBP
from openpilot.common.params import Params


class TestHomeVersionBadge(unittest.TestCase):
  def badge(self, **params: str):
    home = HomeLayoutBP.__new__(HomeLayoutBP)
    home._bp_version = "8.0.0"
    with TemporaryDirectory() as params_dir:
      home.params = Params(params_dir)
      for key, value in params.items():
        home.params.put(key, value, block=True)
      with mock.patch.object(HomeLayout, "_get_version_text", return_value="upstream text"):
        self.assertEqual(home._get_version_text(), "upstream text")
    return home._badge_parts

  def test_falls_back_to_manager_git_metadata(self):
    self.assertEqual(self.badge(GitBranch="bp-dev", GitCommit="123456789abc", GitCommitDate="'1796492062 2026-12-05 12:34:22 -0500'"),
                     ("bluepilot v8.0.0", "bp-dev", "1234567", "Dec 05"))

  def test_missing_or_invalid_metadata(self):
    self.assertEqual(self.badge(GitBranch="bp-dev", GitCommit="123456789abc", GitCommitDate="bad"), ("bluepilot v8.0.0",))
    self.assertEqual(self.badge(), ("bluepilot v8.0.0",))

  def test_updater_description_still_takes_precedence(self):
    self.assertEqual(self.badge(UpdaterCurrentDescription="7.1 / stable / abcdef0 / Jan 09", GitBranch="bp-dev"),
                     ("bluepilot v8.0.0", "stable", "abcdef0", "Jan 09"))
