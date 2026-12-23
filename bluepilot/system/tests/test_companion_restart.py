import unittest
from unittest.mock import Mock

from openpilot.bluepilot.system.manager import companion_restart
from openpilot.system.manager.process import DaemonProcess


class TestCompanionRestart(unittest.TestCase):
  def setUp(self):
    self.values = {}
    self.params = Mock()
    self.params.get.side_effect = lambda key: self.values.get(key)
    self.params.remove.side_effect = lambda key: self.values.pop(key, None)
    self.ui = Mock(proc=Mock())
    self.processes = {"ui": self.ui}

  def request(self, name, started=False):
    self.values[companion_restart.REQUEST] = name
    return companion_restart.handle_request(self.params, self.processes, started)

  def test_no_request_does_nothing(self):
    self.assertIsNone(companion_restart.handle_request(self.params, self.processes, False))
    self.params.remove.assert_not_called()

  def test_a_requested_process_is_stopped_once_offroad(self):
    self.assertEqual(self.request("ui"), "ui")
    self.ui.stop.assert_called_once_with(block=True)
    self.assertNotIn(companion_restart.REQUEST, self.values, "the request is consumed")
    self.assertIsNone(companion_restart.handle_request(self.params, self.processes, False))
    self.ui.stop.assert_called_once()

  def test_onroad_unknown_stopped_and_daemon_requests_are_dropped(self):
    daemon = Mock(spec=DaemonProcess, proc=None)
    self.processes |= {"manage_athenad": daemon, "idle": Mock(proc=None)}
    for name, started in (("ui", True), ("nope", False), ("idle", False), ("manage_athenad", False)):
      with self.subTest(name=name, started=started):
        self.assertIsNone(self.request(name, started))
        self.assertNotIn(companion_restart.REQUEST, self.values)
    self.ui.stop.assert_not_called()
    daemon.stop.assert_not_called()

  def test_a_params_file_without_the_key_is_ignored(self):
    self.params.get.side_effect = KeyError("unknown param")
    self.assertIsNone(companion_restart.handle_request(self.params, self.processes, False))


if __name__ == "__main__":
  unittest.main()
