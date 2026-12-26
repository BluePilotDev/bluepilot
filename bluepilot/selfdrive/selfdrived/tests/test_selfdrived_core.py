"""selfdrived runs on core 6: at comma's 1.69 GHz cap, core 4 has no room for it beside card and controlsd (#811)."""
import unittest
from unittest import mock

from openpilot.common.realtime import Priority
from openpilot.selfdrive.selfdrived import selfdrived


class TestSelfdrivedCore(unittest.TestCase):
  def test_main_asks_for_core_6(self):
    with mock.patch.object(selfdrived, 'config_realtime_process') as config, \
         mock.patch.object(selfdrived, 'SelfdriveD'):
      selfdrived.main()
    config.assert_called_once_with(6, Priority.CTRL_HIGH)


if __name__ == '__main__':
  unittest.main()
