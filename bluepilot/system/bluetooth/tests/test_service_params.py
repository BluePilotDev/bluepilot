import os
import threading
import tempfile
import unittest
from unittest import mock

from bluepilot.system.bluetooth.service_params import ServiceParams


class FakeParams:
  def __init__(self, folder):
    self.folder = folder
    self.values = {}
    self.blocks = []

  def get_param_path(self, key=""):
    return os.path.join(self.folder, key)

  def put(self, key, value, block=False):
    self.blocks.append(block)
    self.values[key] = value
    with open(self.get_param_path(key), "w") as file:
      file.write(str(value))

  def put_bool(self, key, value, block=False):
    self.put(key, value, block)

  def get(self, key):
    return self.values.get(key)


class TestServiceParams(unittest.TestCase):
  def setUp(self):
    self.folder = tempfile.TemporaryDirectory()
    self.fake = FakeParams(self.folder.name)
    self.params = ServiceParams(self.fake)

  def tearDown(self):
    self.folder.cleanup()

  def test_root_write_is_handed_to_folder_owner(self):
    owner = os.stat(self.folder.name)
    with mock.patch("os.geteuid", return_value=0), mock.patch("os.chown") as chown:
      self.params.put("FordPrefShowRadarLeadOverlay", 1, block=True)
      self.params.put_bool("IsMetric", True)
    self.assertEqual(chown.call_args_list, [
      mock.call(os.path.join(self.folder.name, "FordPrefShowRadarLeadOverlay"), owner.st_uid, owner.st_gid),
      mock.call(os.path.join(self.folder.name, "IsMetric"), owner.st_uid, owner.st_gid),
    ])

  def test_writes_block_so_the_file_exists_before_it_is_handed_over(self):
    with mock.patch("os.geteuid", return_value=1000):
      self.params.put("Key", "value")
      self.params.put_bool("Flag", True, block=False)
      self.params.put_nonblocking("Later", "value")
    for thread in threading.enumerate():
      if thread is not threading.current_thread():
        thread.join(timeout=1)
    self.assertEqual(self.fake.blocks, [True, True, True])

  def test_non_root_write_leaves_ownership_alone(self):
    with mock.patch("os.geteuid", return_value=1000), mock.patch("os.chown") as chown:
      self.params.put("Key", "value")
    chown.assert_not_called()
    self.assertEqual(self.fake.values["Key"], "value")

  def test_reads_pass_through(self):
    self.fake.values["Key"] = b"x"
    self.assertEqual(self.params.get("Key"), b"x")


if __name__ == "__main__":
  unittest.main()
