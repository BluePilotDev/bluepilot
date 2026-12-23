"""The Jetson's stats as the menus show them: both sources, the words, and the reader's rate and side effects."""
import types
import unittest

import openpilot.cereal.messaging as messaging
from openpilot.bluepilot.jetlink_adapter import telemetry
from openpilot.selfdrive.ui.bp.lib import jetson_stats
from openpilot.selfdrive.ui.bp.lib.jetson_stats import StatsReader, View

HOST = {'temp_c': 61.4, 'memory_temp_c': 55.2, 'power_w': 11.25, 'power_limit_w': 25.0, 'gpu_load_pct': 87,
        'gpu_clock_mhz': 1020, 'fan_rpm': 3100, 'supply_mv': 19120, 'supply_ma': 588}
SAMPLE = {'host': HOST, 'engine': {'engine_state': 'ready', 'frames_served': 0},
          'server': {'device': 'Orin Nano Super', 'backend': 'trt', 'trt_version': '10.16'}, 'round_trip_ms': 1.8,
          'at': 100.0}


def model_data(state='running', host=HOST):
  class Hooks:
    def state(self, model):
      return state
  client = types.SimpleNamespace(last_state=host, last_timings=(9100, 300, 9800), dead=False, frames_lost=0)
  model = types.SimpleNamespace(handovers=1, client=client, trips=types.SimpleNamespace(held=2, over=1))
  return messaging.log_from_bytes(telemetry.message(Hooks(), model).to_bytes()).modelDataV2BP


class FakeSM:
  def __init__(self, data=None, alive=True, valid=True):
    self.data = data
    self.updates = 0
    self.recv_frame = {'modelDataV2BP': 1 if data is not None else 0}
    self.alive = {'modelDataV2BP': alive}
    self.valid = {'modelDataV2BP': valid}

  def update(self, timeout):
    self.updates += 1

  def __getitem__(self, key):
    return self.data


class TestViews(unittest.TestCase):
  def test_parked_reading(self):
    view = jetson_stats.from_record({'ok': True, 'reason': None, 'at': 101.0, 'sample': SAMPLE}, now=102.0)
    self.assertEqual(jetson_stats.chip(view), "61°C · 11.2 W")
    lines = jetson_stats.detail_lines(view)
    self.assertTrue("Temperature 61.4°C, SoC 55.2°C" in lines, lines)
    self.assertTrue("Power 11.2 W of 25 W, supply 19.12 V 0.59 A" in lines, lines)
    self.assertTrue("GPU 87% at 1020 MHz" in lines, lines)
    self.assertTrue("Fan 3100 rpm" in lines, lines)
    self.assertTrue("Link round trip 1.8 ms" in lines, lines)
    self.assertTrue("Orin Nano Super trt 10.16" in lines, lines)
    self.assertTrue("Model ready, 0 frames served" in lines, lines)
    self.assertEqual(jetson_stats.headline(view), "gpu 87% 1020 mhz")
    self.assertEqual(jetson_stats.card_title(view), "jetson: 61°C · 11.2 W")

  def test_parked_blocked_shows_the_last_reading_and_why(self):
    view = jetson_stats.from_record({'ok': False, 'reason': 'busy', 'at': 110.0, 'sample': SAMPLE}, now=110.0)
    self.assertEqual(jetson_stats.chip(view), "Preparing model")
    lines = jetson_stats.detail_lines(view)
    self.assertEqual(lines[0], jetson_stats.REASON_LINES['busy'])
    self.assertEqual(lines[1], "Last read 10 s ago:")
    self.assertEqual(jetson_stats.card_title(view), "jetson: preparing model")

  def test_no_or_stale_record_is_waiting(self):
    for record in (None, {}, {'ok': True, 'at': 1.0, 'sample': SAMPLE}, {'ok': True, 'at': 'x'}):
      with self.subTest(record=record):
        view = jetson_stats.from_record(record, now=100.0)
        self.assertEqual(view.reason, 'waiting')
        self.assertEqual(jetson_stats.chip(view), "Waiting")

  def test_every_reason_has_words(self):
    from openpilot.bluepilot.system.jetson import stats
    for reason in stats.REASONS:
      with self.subTest(reason=reason):
        self.assertTrue(reason in jetson_stats.REASON_LABELS, reason)

  def test_driving(self):
    view = jetson_stats.from_model_data(model_data())
    self.assertEqual(view.source, 'drive')
    self.assertEqual(jetson_stats.chip(view), "61°C · 11.2 W")
    lines = jetson_stats.detail_lines(view)
    self.assertTrue("Server 9.8 ms a frame (GPU 9.1, queue 0.3)" in lines, lines)
    self.assertTrue("Frames held 2, over 50 ms 1, lost 0" in lines, lines)

  def test_driving_on_the_small_model(self):
    view = jetson_stats.from_model_data(model_data(state='retrying'))
    self.assertEqual(view.reason, 'not_driving')
    self.assertEqual(jetson_stats.chip(view), "Small model driving")

  def test_partial_host(self):
    # a host that sends only some keys: a Mac's server, or an older one
    view = View(source='parked', host={'gpu_load_pct': 12})
    self.assertEqual(jetson_stats.chip(view), "Connected")
    self.assertEqual(jetson_stats.detail_lines(view), ["GPU 12%"])


class TestReader(unittest.TestCase):
  def reader(self, started=False, link=1, record=None, sm=None):
    self.t = [100.0]
    self.touches = 0
    self.reads = 0

    def touch():
      self.touches += 1

    def read():
      self.reads += 1
      return record
    return StatsReader(clock=lambda: self.t[0], started=lambda: started, link=lambda: link, touch=touch, read=read,
                       sm_factory=(lambda: sm) if sm is not None else None)

  def test_parked_reads_once_a_second_and_asks_for_the_poller(self):
    r = self.reader(record={'ok': True, 'reason': None, 'at': 100.0, 'sample': SAMPLE})
    for _ in range(30):
      view = r.get()
    self.assertEqual((self.touches, self.reads), (1, 1))
    self.assertEqual(jetson_stats.chip(view), "61°C · 11.2 W")
    self.t[0] += jetson_stats.READ_PERIOD_S
    r.get()
    self.assertEqual((self.touches, self.reads), (2, 2))

  def test_link_not_usb_asks_for_nothing(self):
    for link, reason in ((0, 'link_off'), (2, 'not_usb')):
      with self.subTest(link=link):
        r = self.reader(link=link)
        self.assertEqual(r.get().reason, reason)
        self.assertEqual((self.touches, self.reads), (0, 0))

  def test_driving_reads_its_own_submaster(self):
    sm = FakeSM(model_data())
    r = self.reader(started=True, sm=sm)
    view = r.get()
    r.get()
    self.assertEqual(sm.updates, 1)
    self.assertEqual(view.source, 'drive')
    self.assertEqual(self.touches, 0, "no poller onroad")

  def test_driving_before_the_first_message(self):
    r = self.reader(started=True, sm=FakeSM(None))
    self.assertEqual(r.get().reason, 'not_driving')

  def test_driving_on_a_dead_or_invalid_stream_is_no_reading(self):
    # the SubMaster keeps the last message (61 C) after modeld stops sending, or when it marks the message invalid
    for alive, valid in ((False, True), (True, False), (False, False)):
      with self.subTest(alive=alive, valid=valid):
        view = self.reader(started=True, sm=FakeSM(model_data(), alive=alive, valid=valid)).get()
        self.assertEqual(view.reason, 'stale')
        self.assertFalse(jetson_stats.has_reading(view))
        self.assertNotIn("61", jetson_stats.chip(view) + jetson_stats.headline(view))

  def test_errors_read_as_waiting(self):
    def boom():
      raise OSError("tmpfs gone")
    r = StatsReader(clock=lambda: 0.0, started=lambda: False, link=lambda: 1, touch=boom, read=lambda: None)
    self.assertEqual(r.get().reason, 'waiting')


if __name__ == '__main__':
  unittest.main()
