import os
import stat
import tempfile
import unittest
from unittest import mock

from bluepilot.backend import config
from bluepilot.backend.params.params_watcher import ParamsWatcher


class _FakeParams:
  def __init__(self, values):
    self.values = values

  def get(self, key):
    if key not in self.values:
      raise KeyError(key)
    return self.values[key]


class TestTypedReads(unittest.TestCase):
  def _read(self, value):
    watcher = ParamsWatcher.__new__(ParamsWatcher)
    watcher.params = _FakeParams({"k": value})
    return watcher._read_param_value("k")

  def test_declared_types_pass_through(self):
    for value in (True, 3, 1.5, "abc", {"a": 1}, [1]):
      self.assertEqual(self._read(value), value)

  def test_numeric_looking_string_stays_string(self):
    self.assertEqual(self._read("12345"), "12345")

  def test_bytes_decoded_and_empty_is_none(self):
    self.assertEqual(self._read(b"hi"), "hi")
    self.assertIsNone(self._read(""))
    self.assertIsNone(self._read(None))

  def test_unreadable_is_none(self):
    watcher = ParamsWatcher.__new__(ParamsWatcher)
    watcher.params = _FakeParams({})
    self.assertIsNone(watcher._read_param_value("missing"))


class TestFindBinary(unittest.TestCase):
  def test_finds_binary_next_to_interpreter(self):
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "bp-fake-tool")
      with open(path, "w") as f:
        f.write("#!/bin/sh\n")
      os.chmod(path, os.stat(path).st_mode | stat.S_IXUSR)
      with mock.patch.object(config.shutil, "which", return_value=None), \
           mock.patch.object(config.sys, "executable", os.path.join(d, "python")):
        self.assertEqual(config._find_binary("bp-fake-tool"), path)


if __name__ == "__main__":
  unittest.main()
