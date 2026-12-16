from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock

from openpilot.common.params import UnknownKeyName
from openpilot.system.manager.process import DaemonProcess

from bluepilot.system.hardware import companion_power
from bluepilot.system.manager import companion_restart


class Params:
  def __init__(self, stopped=None):
    self.values = {} if stopped is None else {companion_restart.STOPPED: stopped}

  def get(self, key):
    return self.values.get(key)

  def put(self, key, value):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


class TestCompanionStop(unittest.TestCase):
  def setUp(self):
    self.daemon = Mock(spec=DaemonProcess)
    self.processes = {"ui": Mock(), "loggerd": Mock(), "pandad": Mock(), "hardwared": Mock(), "bp_bluetooth": Mock(),
                      "manage_athenad": self.daemon}

  def test_manager_keeps_down_what_the_phone_stopped_while_parked(self):
    params = Params("ui,loggerd")
    self.assertEqual(companion_restart.held_stopped(params, self.processes, started=False), ["ui", "loggerd"])

  def test_nothing_stays_down_once_the_car_starts(self):
    self.assertEqual(companion_restart.held_stopped(Params("ui"), self.processes, started=True), [])

  def test_protected_daemon_and_unknown_names_are_never_held(self):
    params = Params("pandad,hardwared,bp_bluetooth,manage_athenad,nonexistent,ui")
    self.assertEqual(companion_restart.held_stopped(params, self.processes, started=False), ["ui"])

  def test_the_list_round_trips_and_empties_to_no_key(self):
    params = Params()
    companion_restart.set_stopped(params, ["ui", "loggerd", "ui"])
    self.assertEqual(companion_restart.stopped(params), ["loggerd", "ui"])
    companion_restart.set_stopped(params, [])
    self.assertNotIn(companion_restart.STOPPED, params.values)

  def test_an_older_params_list_stops_nothing(self):
    params = Mock()
    params.get.side_effect = UnknownKeyName("unknown param")
    self.assertFalse(companion_restart.stop_supported(params))
    self.assertEqual(companion_restart.held_stopped(params, self.processes, started=False), [])


class TestCompanionPower(unittest.TestCase):
  def test_power_save_reads_the_big_cluster(self):
    online = Path(self.enterContext(tempfile.TemporaryDirectory())) / "online"
    online.write_text("0\n")
    self.assertTrue(companion_power.active(online))
    online.write_text("1\n")
    self.assertFalse(companion_power.active(online))
    self.assertIsNone(companion_power.active(online.with_name("missing")))

  def test_an_older_params_list_holds_nothing(self):
    params = Mock()
    params.get.side_effect = params.get_bool.side_effect = UnknownKeyName("unknown param")
    self.assertFalse(companion_power.supported(params))
    self.assertFalse(companion_power.held(params))


if __name__ == "__main__":
  unittest.main()
