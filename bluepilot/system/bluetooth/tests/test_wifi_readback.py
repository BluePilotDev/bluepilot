import socket
import struct
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth import wifi_readback


def attribute(kind, payload):
  return struct.pack("=HH", len(payload) + 4, kind) + payload + bytes(-len(payload) % 4)


def reply(family, command, seq, payload):
  return struct.pack("=IHHIIBBH", 20 + len(payload), family, 0, seq, 321, command, 1, 0) + payload


def controller(family):
  # A padded attribute precedes the family id. The family number is not fixed.
  return reply(16, 1, 1, attribute(2, b"nl80211\0") + attribute(1, struct.pack("=H", family)))


class TestWifiReadback(unittest.TestCase):
  def setUp(self):
    self.enterContext(patch.object(socket, "AF_NETLINK", 16, create=True))
    self.index = self.enterContext(patch.object(socket, "if_nametoindex", return_value=7))
    self.open = self.enterContext(patch.object(socket, "socket"))
    self.sock = self.open.return_value.__enter__.return_value

  def test_read_only_kernel_queries(self):
    for family, value, expected in ((19, 1, True), (31, 0, False), (31, 2, None)):
      with self.subTest(family=family, value=value):
        self.sock.reset_mock()
        self.sock.recvfrom.side_effect = [(controller(family), (0, 0)), (reply(family, 62, 2, attribute(93, struct.pack("=I", value))), (0, 0))]
        self.assertIs(wifi_readback.power_save(), expected)
        self.index.assert_called_with("wlan0")
        self.open.assert_called_with(16, socket.SOCK_RAW, 16)
        self.sock.settimeout.assert_called_once()
        self.assertGreater(self.sock.settimeout.call_args.args[0], 0)
        self.assertLessEqual(self.sock.settimeout.call_args.args[0], .3)
        self.assertEqual(self.sock.sendto.call_count, 2)
        lookup, read = self.sock.sendto.call_args_list
        self.assertEqual(lookup.args, (struct.pack("=IHHIIBBH", 32, 16, 1, 1, 0, 3, 1, 0) + attribute(2, b"nl80211\0"), (0, 0)))
        self.assertEqual(read.args, (struct.pack("=IHHIIBBH", 28, family, 1, 2, 0, 62, 1, 0) + attribute(3, struct.pack("=I", 7)), (0, 0)))

  def test_unsupported_platform_or_missing_adapter(self):
    with patch.object(socket, "AF_NETLINK", None):
      self.assertIsNone(wifi_readback.power_save())
    self.index.side_effect = OSError("no wlan0")
    self.assertIsNone(wifi_readback.power_save())
    self.open.assert_not_called()

  def test_failed_lookup_never_sends_a_second_command(self):
    for response in [TimeoutError(), (b"", (0, 0)), (controller(0), (0, 0)), (controller(19), (123, 0)), (controller(19)[:-1], (0, 0))]:
      with self.subTest(response=response):
        self.sock.reset_mock()
        self.sock.recvfrom.side_effect = [response]
        self.assertIsNone(wifi_readback.power_save())
        self.sock.sendto.assert_called_once()
    self.open.side_effect = PermissionError()
    self.assertIsNone(wifi_readback.power_save())

  def test_missing_or_malformed_power_save_never_means_off(self):
    state = attribute(93, struct.pack("=I", 0))
    valid = reply(19, 62, 2, state)
    for response in [
      TimeoutError(), (valid, (10, 0)), (valid[:-1], (0, 0)), (reply(2, 0, 2, b""), (0, 0)),  # NLMSG_ERROR
      (reply(19, 62, 1, state), (0, 0)), (reply(20, 62, 2, state), (0, 0)), (reply(19, 61, 2, state), (0, 0)),
      (reply(19, 62, 2, attribute(94, bytes(4))), (0, 0)), (reply(19, 62, 2, attribute(93, bytes(1))), (0, 0)),
      (reply(19, 62, 2, bytes(4)), (0, 0)), (reply(19, 62, 2, struct.pack("=HH", 8, 93)), (0, 0)),
    ]:
      with self.subTest(response=response):
        self.sock.recvfrom.side_effect = [(controller(19), (0, 0)), response]
        self.assertIsNone(wifi_readback.power_save())
