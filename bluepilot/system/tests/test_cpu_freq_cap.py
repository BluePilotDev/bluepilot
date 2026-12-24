"""set_power_save: out of power save the comma 3X gets comma's 1689600 cap, the comma four its hardware maximum.

The comma four boots with scaling_max_freq capped at 1689600 on both clusters. BluePilot doesn't apply comma's cap,
but nothing raised the one already there, so core 4 (card, selfdrived, controlsd) ran at 60 % of its speed.
"""
import unittest
from unittest import mock

from openpilot.common.hardware.comma import hardware

CPUFREQ = '/sys/devices/system/cpu/cpufreq'
HW_MAX = {f'{CPUFREQ}/policy0/cpuinfo_max_freq': '2016000', f'{CPUFREQ}/policy4/cpuinfo_max_freq': '2803200'}


class TestCpuFreqCap(unittest.TestCase):
  def _run(self, powersave_enabled, hw_max=None, device='mici'):
    hw = hardware.HardwareComma.__new__(hardware.HardwareComma)
    hw.amplifier = None
    writes = {}
    hw_max = HW_MAX if hw_max is None else hw_max
    with mock.patch.object(hardware, 'sudo_read', side_effect=lambda path: hw_max.get(path, '')), \
         mock.patch.object(hardware, 'sudo_write', side_effect=lambda val, path: writes.__setitem__(path, val)), \
         mock.patch.object(hardware, 'get_device_type', return_value=device), \
         mock.patch.object(hardware, 'affine_irq'):
      hw.set_power_save(powersave_enabled)
    return writes

  def test_out_of_power_save_lifts_both_clusters(self):
    writes = self._run(False)
    self.assertEqual(writes[f'{CPUFREQ}/policy0/scaling_max_freq'], '2016000')
    self.assertEqual(writes[f'{CPUFREQ}/policy4/scaling_max_freq'], '2803200')

  def test_comma_3x_out_of_power_save_is_capped(self):
    writes = self._run(False, device='tizi')
    self.assertEqual(writes[f'{CPUFREQ}/policy0/scaling_max_freq'], '1689600')
    self.assertEqual(writes[f'{CPUFREQ}/policy4/scaling_max_freq'], '1689600')

  def test_power_save_leaves_the_cap_alone(self):
    for device in ('mici', 'tizi'):
      writes = self._run(True, device=device)
      self.assertFalse([p for p in writes if p.endswith('scaling_max_freq')])

  def test_unreadable_maximum_writes_nothing(self):
    writes = self._run(False, hw_max={})
    self.assertFalse([p for p in writes if p.endswith('scaling_max_freq')])


if __name__ == '__main__':
  unittest.main()
