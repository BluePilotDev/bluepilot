"""Validate Portal parameter names before dispatching to storage."""
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

from bluepilot.backend.params import params_manager
from openpilot.common.params import Params


class TestPortalParamKeys(unittest.TestCase):
  def test_names(self):
    for name in ("IsMetric", "Custom_Param_1", "NoSuchParamOfOurs"):
      with self.subTest(name=name):
        self.assertTrue(params_manager.is_param_name(name))
    for name in ("", "white space", "name!", "name\n", None, 42):
      with self.subTest(name=name):
        self.assertFalse(params_manager.is_param_name(name))

  def test_registered_param(self):
    with tempfile.TemporaryDirectory() as storage:
      params = Params(storage)
      self.assertTrue(params_manager.set_param_value("IsMetric", True, params)["success"])
      deadline = time.monotonic() + 2
      while time.monotonic() < deadline and not params.get_bool("IsMetric"):
        time.sleep(0.01)
      self.assertTrue(params.get_bool("IsMetric"))

  def test_unregistered_param(self):
    with tempfile.TemporaryDirectory() as storage, mock.patch.object(params_manager, "PARAMS_DIR", storage):
      self.assertEqual(params_manager.write_param_direct("NoSuchParamOfOurs", "value"), (True, None))
      self.assertEqual((Path(storage) / "NoSuchParamOfOurs").read_text(), "value")

  def test_invalid_name_does_not_touch_storage(self):
    with tempfile.TemporaryDirectory() as storage, mock.patch.object(params_manager, "PARAMS_DIR", storage):
      ok, _ = params_manager.write_param_direct("white space", "value")
      self.assertFalse(ok)
      self.assertEqual(list(Path(storage).iterdir()), [])
