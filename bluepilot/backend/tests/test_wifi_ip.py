"""The Wi-Fi address read keeps its default on the failures it expects, and does not swallow Ctrl-C (#205)."""
import subprocess
import sys
import unittest
from unittest import mock

from bluepilot.backend.network import utils


def wifi_ip(side_effect):
  # Without netifaces the read falls back to `ip addr`
  with mock.patch.dict(sys.modules, {"netifaces": None}), mock.patch("subprocess.run", side_effect=side_effect):
    return utils.get_wifi_ip()


def short_inet_line(*args, **kwargs):
  return subprocess.CompletedProcess(args[0], 0, stdout="    inet \n", stderr="")


class TestWifiIp(unittest.TestCase):
  def test_expected_failure_gives_none(self):
    for failure in (FileNotFoundError("ip"), subprocess.TimeoutExpired(["ip"], 2), short_inet_line):
      with self.subTest(failure=failure):
        self.assertIsNone(wifi_ip(failure))

  def test_keyboard_interrupt_propagates(self):
    with self.assertRaises(KeyboardInterrupt):
      wifi_ip(KeyboardInterrupt())

  def test_reads_the_address(self):
    found = subprocess.CompletedProcess(["ip"], 0, stdout="    inet 192.168.4.7/24 brd 192.168.4.255 scope global wlan0\n")
    self.assertEqual(wifi_ip(lambda *args, **kwargs: found), "192.168.4.7")


if __name__ == "__main__":
  unittest.main()
