"""
modelDataV2BP's host and link fields: the Jetson's health and the link's numbers while the big model drives, from what
JetLink's client already holds (bluepilot/jetlink_adapter/telemetry.py). Runs without jetlink_repo: the model and its
client are stand-ins with JetLink's attribute names.
"""
import math
import types
import unittest

import openpilot.cereal.messaging as messaging
from openpilot.bluepilot.jetlink_adapter import telemetry

TEGRA = {'temp_c': 61.4, 'memory_temp_c': 55.2, 'power_w': 11.25, 'power_limit_w': 25.0, 'gpu_load_pct': 87,
         'gpu_clock_mhz': 1020, 'fan_rpm': 3100, 'supply_mv': 19120, 'supply_ma': 588}


class Hooks:
  def __init__(self, state):
    self._state = state

  def state(self, model):
    return self._state


def big_model(state=TEGRA, timings=(9100, 300, 9800), dead=False, held=2, over=1, lost=0):
  client = types.SimpleNamespace(last_state=state, last_timings=timings, dead=dead, frames_lost=lost)
  return types.SimpleNamespace(handovers=1, client=client, trips=types.SimpleNamespace(held=held, over=over))


def sent(state, model):
  return messaging.log_from_bytes(telemetry.message(Hooks(state), model).to_bytes()).modelDataV2BP


class TestHostTelemetry(unittest.TestCase):
  def test_running_carries_host_and_link(self):
    data = sent('running', big_model())
    h, lk = data.host, data.link
    self.assertTrue(h.valid)
    self.assertAlmostEqual(h.tempC, 61.4, places=3)
    self.assertAlmostEqual(h.memoryTempC, 55.2, places=3)
    self.assertAlmostEqual(h.powerW, 11.25, places=3)
    self.assertAlmostEqual(h.powerLimitW, 25.0, places=3)
    self.assertEqual((h.supplyMv, h.supplyMa, h.gpuLoadPct, h.gpuClockMhz, h.fanRpm), (19120, 588, 87, 1020, 3100))
    self.assertTrue(lk.valid)
    self.assertAlmostEqual(lk.serverGpuMs, 9.1, places=3)
    self.assertAlmostEqual(lk.serverQueueMs, 0.3, places=3)
    self.assertAlmostEqual(lk.serverTotalMs, 9.8, places=3)
    self.assertEqual((lk.heldFrames, lk.overFrames, lk.framesLost), (2, 1, 0))

  def test_not_running_carries_nothing(self):
    # the small model drives: no host, whatever a stale client still holds
    for state in ('none', 'joining', 'ready', 'retrying', 'unavailable'):
      with self.subTest(state=state):
        data = sent(state, big_model())
        self.assertFalse(data.host.valid)
        self.assertFalse(data.link.valid)

  def test_dead_or_missing_client(self):
    self.assertFalse(sent('running', big_model(dead=True)).host.valid)
    self.assertFalse(sent('running', types.SimpleNamespace(handovers=0)).host.valid)

  def test_no_telemetry_yet(self):
    # the first second of a drive: timings but no piggybacked state
    data = sent('running', big_model(state=None))
    self.assertFalse(data.host.valid)
    self.assertTrue(data.link.valid)

  def test_bad_values_never_raise(self):
    state = {'temp_c': math.nan, 'power_w': 'hot', 'gpu_load_pct': 400, 'fan_rpm': -5, 'supply_mv': True,
             'gpu_clock_mhz': 1.5e3, 'memory_temp_c': math.inf}
    data = sent('running', big_model(state=state, timings=(math.nan, 0, 0)))
    h = data.host
    self.assertTrue(h.valid)
    self.assertEqual(h.tempC, 0.0)
    self.assertEqual(h.memoryTempC, 0.0)
    self.assertEqual(h.powerW, 0.0)
    self.assertEqual(h.gpuLoadPct, telemetry.UINT8_MAX)
    self.assertEqual(h.fanRpm, 0)
    self.assertEqual(h.supplyMv, 0)
    self.assertEqual(h.gpuClockMhz, 1500)
    self.assertFalse(data.link.valid)

  def test_a_raising_model_still_sends(self):
    class Raising:
      handovers = 0

      @property
      def client(self):
        raise RuntimeError("frame thread must not see this")
    data = sent('running', Raising())
    self.assertEqual(str(data.acceleratorState), 'running')
    self.assertFalse(data.host.valid)

  def test_link_off_model_has_no_fields(self):
    data = sent('none', types.SimpleNamespace())
    self.assertFalse(data.host.valid)
    self.assertFalse(data.link.valid)


if __name__ == '__main__':
  unittest.main()
