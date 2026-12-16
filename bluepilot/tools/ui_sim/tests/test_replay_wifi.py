"""Exercise the simulator's Wi-Fi lifetime without touching the host's network."""
from threading import Event
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth import wifi_awake
from openpilot.bluepilot.tools.ui_sim import replay


class TestReplayWifi(unittest.TestCase):
  def setUp(self):
    self.commands = []
    self.now = 0.
    self.reasserted = Event()
    self.power = wifi_awake.WifiPower(send=self.send, clock=lambda: self.now)
    self.enterContext(patch.object(replay, 'COMMA_HARDWARE', True))
    self.factory = self.enterContext(patch.object(wifi_awake, 'WifiPower', return_value=self.power))

  def send(self, command):
    self.commands.append(command)
    if self.commands.count('SET ps 0') == 2:
      self.reasserted.set()
    return True

  def test_reasserts_during_playback_and_restores_on_exit(self):
    with replay.replay_wifi():
      self.assertEqual(self.commands, ['SET ps 0'])
      self.now += wifi_awake.REASSERT_SECONDS
      self.assertTrue(self.reasserted.wait(3))
    self.assertEqual(self.commands, ['SET ps 0', 'SET ps 0', 'SET ps 1'])

  def test_no_restore_if_wifi_never_answered(self):
    with patch.object(self.power, '_send', return_value=False) as send, replay.replay_wifi():
      pass
    send.assert_called_once_with('SET ps 0')

  def test_replay_interrupted_retries_failed_restore(self):
    with patch.object(self.power, '_send', side_effect=[True, False, True]) as send, self.assertRaises(SystemExit), replay.replay_wifi():
      raise SystemExit(0)
    self.assertEqual([call.args[0] for call in send.call_args_list], ['SET ps 0', 'SET ps 1', 'SET ps 1'])

  def test_desktop_does_not_manage_wifi(self):
    with patch.object(replay, 'COMMA_HARDWARE', False), replay.replay_wifi():
      pass
    self.factory.assert_not_called()

  def test_only_bpview_changes_the_phase_and_restores_it_before_releasing_wifi(self):
    for bpview in (False, True):
      self.commands.clear()
      args = ['replay.py', 'test', '1', '2'] + (['--bpview'] if bpview else [])
      with self.subTest(bpview=bpview), patch.object(replay.sys, 'argv', args), patch.object(replay.signal, 'signal'), \
           patch('openpilot.common.params.Params') as params, patch.object(replay, 'play', side_effect=RuntimeError('replay failed')):
        params.return_value.put_bool.side_effect = lambda name, value: self.commands.append((name, value))
        with self.assertRaisesRegex(RuntimeError, 'replay failed'):
          replay.main()
        phases = [('IsOffroad', False), ('IsOffroad', True)] if bpview else []
        self.assertEqual(self.commands, ['SET ps 0', *phases, 'SET ps 1'])
