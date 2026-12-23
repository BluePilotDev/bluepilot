"""
The Big Model settings panel's view (lib/big_model_panel.py): what it shows for a JetLink host in each phase, for a
chestnut in each state and fault, and with nothing in play. The drawing is in test_ui_frames.py.
"""
import types
import unittest

from openpilot.selfdrive.ui.bp.lib import big_model_panel as bmp
from openpilot.selfdrive.ui.bp.lib import driving_models as dm
from openpilot.selfdrive.ui.bp.lib import egpu_badge
from openpilot.selfdrive.ui.bp.lib.egpu_badge import ChestnutFaults
from openpilot.selfdrive.ui.bp.lib.jetson_stats import View as StatsView

BIG = "Fairy Tale v1.1 (November 04, 2026)"
SMALL = "Down To Ride"
HOST = {'temp_c': 61.4, 'memory_temp_c': 55.2, 'power_w': 23.0, 'power_limit_w': 25.0, 'gpu_load_pct': 87,
        'gpu_clock_mhz': 1020, 'fan_rpm': 3100, 'supply_mv': 19120, 'supply_ma': 588}
PARKED = StatsView(source='parked', host=HOST, server={'device': 'Orin Nano Super', 'trt_version': '10.16.2.10'},
                   engine={'engine_state': 'none', 'loaded': 'ceb38c59', 'frames_served': 1234}, round_trip_ms=1.8)
DRIVING = StatsView(source='drive', host=HOST, link={'server_gpu_ms': 9.1, 'server_queue_ms': 0.3, 'server_total_ms': 9.8,
                                                      'held': 2, 'over': 1, 'lost': 0})
CHESTNUT = bmp.ChestnutReading(temp_c=71, memory_temp_c=64, power_w=142, power_limit_w=150, gpu_pct=64,
                               gpu_clock_mhz=1890, fan_rpm=1450, supply_mv=12100, supply_ma=9800)
NO_FAULTS = ChestnutFaults()


def status(phase: str, **fields):
  """jetlink.openpilot.status.Status's fields the panel reads, with the link on and a host on the port."""
  base = {'phase': phase, 'shown': True, 'reason': None, 'progress': None, 'port_state': 'connected', 'transport': 'USB',
          'enabled': True, 'active_model': BIG, 'model': BIG, 'holds_port': True, 'mode': 'usb', 'default_model': None,
          'present': True, 'ready': True, 'port': 'host'}
  return types.SimpleNamespace(**{**base, **fields})


def jetlink(phase: str, offroad: bool = True, stats: StatsView = PARKED, speed: str | None = 'super-speed',
            wake_asked: bool = False, host_held: bool = False, **fields) -> bmp.View:
  st = status(phase, **fields)
  return bmp.view(bmp.Inputs(offroad=offroad, models=dm.view(SMALL, st, speed), status=st, speed=speed, stats=stats,
                             host_name=stats.server.get('device'), wake_asked=wake_asked, host_held=host_held))


def chestnut(state: str, reading: bmp.ChestnutReading | None = CHESTNUT, faults: ChestnutFaults = NO_FAULTS,
             offroad: bool = True) -> bmp.View:
  return bmp.view(bmp.Inputs(offroad=offroad, models=dm.view(SMALL, None, None, state, BIG), chestnut_state=state,
                             chestnut=reading, faults=faults))


def notice(v: bmp.View) -> bmp.Notice:
  assert v.notice is not None, v
  return v.notice


class TestNothingInPlay(unittest.TestCase):
  def test_setup_with_no_jetlink_and_no_chestnut(self):
    v = bmp.view(bmp.Inputs(models=dm.view(SMALL)))
    self.assertIsNone(v.hardware)
    self.assertTrue(v.setup)
    self.assertEqual((v.title, v.facts), ("No big model", "Nothing on the USB-C port"))
    self.assertIsNone(v.stats)
    self.assertIsNone(v.notice, "the setup card says how to add one")
    self.assertEqual((v.models[0].role, v.models[1].name, v.models[1].role), ("Not set up", SMALL, "Drives"))

  def test_the_small_model_drives_onroad(self):
    self.assertEqual(bmp.view(bmp.Inputs(offroad=False)).models[1].role, "Driving")


class TestJetLink(unittest.TestCase):
  def test_ready_parked(self):
    v = jetlink('prepared')
    self.assertEqual((v.hardware, v.kicker, v.title, v.tone), (bmp.JETLINK, "JETLINK", "Orin Nano Super", dm.READY))
    self.assertEqual(v.badges, (("USB 3", dm.DRIVE), ("Ping 1.8 ms", dm.DRIVE), ("TensorRT 10.16", dm.IDLE)))
    self.assertEqual(v.facts, "", "the badges say how it is linked")
    self.assertEqual(v.models[0].detail, "Engine loaded, 1,234 frames served")
    self.assertEqual(v.models[1].detail, bmp.BACKS_UP)
    self.assertEqual([(m.name, m.role) for m in v.models], [("Fairy Tale v1.1", "Ready"), (SMALL, "Fallback")])
    assert v.stats is not None
    self.assertEqual(v.stats.source, "Parked")
    self.assertEqual([r.value for r in v.stats.rings], ["61", "23.0", "87"])
    self.assertEqual([r.sub for r in v.stats.rings], ["SoC 55 °C", "of 25 W", "1020 MHz"])
    self.assertEqual(v.stats.rings[1].tone, dm.WORK, "power near its limit is orange")
    self.assertEqual(v.stats.metrics, (("Fan", "3100 rpm", dm.IDLE), ("Supply", "19.1 V", dm.IDLE),
                                       ("Current", "0.59 A", dm.IDLE)))
    self.assertIsNone(v.notice)

  def test_state_is_said_once(self):
    # the big model's role carries the state: the header's line and the stats do not repeat it
    v = jetlink('prepared')
    self.assertFalse(any("Ready" in text for text, _ in v.badges))
    assert v.stats is not None
    self.assertFalse(any("USB" in r.sub or "ms" in r.sub for r in v.stats.rings))

  def test_driving_shows_the_frames_that_went_wrong(self):
    v = jetlink('active', offroad=False, stats=DRIVING)
    self.assertEqual(v.tone, dm.DRIVE)
    self.assertEqual([m.role for m in v.models], ["Driving", "Standby"])
    assert v.stats is not None
    self.assertEqual(v.stats.source, "Driving")
    self.assertEqual(v.stats.metrics, (("Queue", "0.3 ms", dm.IDLE), ("Held", "2", dm.IDLE), ("Late", "1", dm.WORK),
                                       ("Lost", "0", dm.IDLE)))
    self.assertEqual(v.badges[:2], (("USB 3", dm.DRIVE), ("Frame 9.8 ms", dm.DRIVE)), "the frame time is a badge")
    self.assertEqual(v.models[0].detail, "Inference 9.1 ms a frame")

  def test_preparing_shows_the_build_not_the_stats(self):
    v = jetlink('preparing', active_model=None, ready=False, progress={'stage': 'compile', 'frac': 0.42, 'msg': 'about 2 min left'})
    self.assertIsNone(v.stats)
    self.assertIsNone(v.notice)
    assert v.work is not None
    self.assertEqual((v.work.big, v.work.frac, v.work.msg), ("42%", 0.42, "about 2 min left"))
    self.assertEqual(v.work.steps, (("Connect", bmp.DONE), ("Upload", bmp.DONE), ("Build", bmp.NOW), ("Ready", bmp.TODO)))
    self.assertEqual(v.models[0].role, "Preparing", "the percentage is the progress card's")
    self.assertEqual((v.models[1].role, v.models[1].detail), ("Drives next", bmp.UNTIL_READY))

  def test_connecting_has_no_measure(self):
    v = jetlink('connecting', progress={'stage': 'connect', 'frac': 0.0, 'msg': ''})
    assert v.work is not None
    self.assertIsNone(v.work.frac)
    self.assertEqual(v.work.steps[0], ("Connect", bmp.NOW))

  def test_waiting_asks_for_a_re_engage(self):
    v = jetlink('waiting', offroad=False, stats=StatsView(source='drive', reason='not_driving'))
    self.assertEqual([m.role for m in v.models], ["Re-engage", "Driving"])
    self.assertIsNone(v.stats, "no reading: no rings of dashes")
    self.assertEqual((notice(v).title, notice(v).tone), ("Disengage, then re-engage", dm.READY))

  def test_reconnecting_names_the_cable_once_jetlink_counts_drops(self):
    v = jetlink('reconnecting', offroad=False, stats=StatsView(source='drive', reason='not_driving'),
                progress={'stage': 'connect', 'frac': 0.0, 'msg': 'reconnecting', 'drops': 4})
    self.assertEqual((notice(v).title, notice(v).tone), ("Check the cable (4 drops)", dm.WORK))
    self.assertTrue(SMALL in notice(v).text)
    self.assertIsNone(v.work, "a reconnect is not a build")

  def test_failed_and_unavailable_say_why(self):
    v = jetlink('failed', active_model=None, progress={'stage': 'failed', 'frac': 0.0, 'msg': 'engine build failed'})
    self.assertEqual(v.notice, bmp.Notice("The big model failed", "engine build failed", dm.ERROR, action=bmp.LOG))
    self.assertEqual(v.tone, dm.ERROR)
    v = jetlink('unavailable', reason="JetLink needs a newer API")
    self.assertEqual(v.notice, bmp.Notice("JetLink cannot run", "JetLink needs a newer API", dm.ERROR, action=bmp.LOG))
    self.assertFalse("newer API" in v.facts, "the notice says why, the header does not repeat it")
    self.assertEqual(v.models[1].detail, bmp.IN_ITS_PLACE, "the on-device model does not wait for a big one that cannot run")

  def test_off_with_and_without_a_host(self):
    self.assertEqual(notice(jetlink('off')).title, "A host is on the USB-C port")
    self.assertEqual(notice(jetlink('off', present=False, port_state='empty')).title, "JetLink is off")

  def test_asleep_offers_wake(self):
    v = jetlink('prepared', stats=StatsView(source='parked', reason='asleep'))
    self.assertEqual((notice(v).title, notice(v).action, notice(v).busy), ("The Jetson is asleep", bmp.WAKE, False))

  def test_no_wake_for_an_iphone(self):
    v = jetlink('prepared', mode='ios', stats=StatsView(source='parked', reason='asleep'))
    self.assertIsNone(notice(v).action)

  def test_waking_from_the_tap_until_the_first_reading(self):
    for reason in ('asleep', 'waiting', 'waking'):
      with self.subTest(reason=reason):
        v = jetlink('prepared', stats=StatsView(source='parked', reason=reason), wake_asked=reason != 'waking')
        self.assertEqual((notice(v).title, notice(v).busy, notice(v).action), ("Waking the Jetson", True, None))
    self.assertIsNone(jetlink('prepared', wake_asked=True).notice, "a reading ends the wake")

  def test_waiting_for_a_first_reading(self):
    v = jetlink('prepared', stats=StatsView(source='parked', reason='waiting'))
    self.assertEqual((notice(v).title, notice(v).busy), ("Reading the Jetson", True))

  def test_no_reading_onroad_while_the_small_model_drives(self):
    v = jetlink('prepared', offroad=False, stats=StatsView(source='drive', reason='not_driving'))
    self.assertEqual(notice(v).title, "No reading while the small model drives")

  def test_an_unknown_reason_still_says_something(self):
    v = jetlink('prepared', stats=StatsView(source='parked', reason='something new'))
    self.assertEqual(notice(v).title, "No reading")

  def test_a_gadget_bounce_is_not_an_unplug(self):
    self.assertEqual(jetlink('prepared', host_held=True, port_state='empty', present=False).badges[0], ("USB 3", dm.DRIVE))
    v = bmp.view(bmp.Inputs(status=status('prepared', port_state='empty', present=False), models=dm.view(SMALL)))
    self.assertEqual(v.title, "JetLink")
    self.assertEqual(v.badges, ())
    self.assertTrue(v.facts)

  def test_slow_links_are_orange(self):
    v = jetlink('prepared', speed='high-speed', stats=StatsView(source='parked', host=HOST, round_trip_ms=12.0,
                                                                  server={'device': 'Orin'}))
    self.assertEqual(v.badges, (("USB 2", dm.WORK), ("Ping 12.0 ms", dm.WORK)))
    late = {**DRIVING.link, 'server_total_ms': 61.0}
    v = jetlink('active', offroad=False, stats=StatsView(source='drive', host=HOST, link=late))
    self.assertEqual(v.badges[1], ("Frame 61.0 ms", dm.WORK))

  def test_the_engine_line(self):
    def detail(engine):
      return jetlink('prepared', stats=StatsView(source='parked', host=HOST, engine=engine)).models[0].detail
    self.assertEqual(detail({'engine_state': 'ready', 'frames_served': 0}), "Engine built, 0 frames served")
    self.assertEqual(detail({'engine_state': 'building', 'frames_served': 5}), "Engine building")
    self.assertEqual(detail({'engine_state': 'none'}), "No engine loaded")
    self.assertEqual(detail({}), "")
    self.assertEqual(jetlink('prepared', stats=StatsView(source='parked', reason='asleep')).models[0].detail, "",
                     "no reading, no engine line")

  def test_ios_and_an_unnamed_host(self):
    v = jetlink('prepared', mode='ios', stats=StatsView(source='parked', reason='not_usb'))
    self.assertEqual((v.kicker, v.title), ("JETLINK iOS", "iPhone or iPad"))

  def test_the_jetson_shortcut_says_its_power_state_parked_on_the_usb_link(self):
    self.assertEqual(jetlink('prepared').jetson, (bmp.AWAKE, dm.DRIVE))
    self.assertEqual(jetlink('prepared', stats=StatsView(source='parked', reason='asleep')).jetson, (bmp.ASLEEP, dm.IDLE))
    self.assertEqual(jetlink('prepared', stats=StatsView(source='parked', reason='asleep'), wake_asked=True).jetson,
                     (bmp.WAKING, dm.WORK))
    self.assertEqual(jetlink('prepared', stats=StatsView(source='parked', reason='busy')).jetson, ("Preparing model", dm.IDLE))
    for case, v in (("driving", jetlink('active', offroad=False, stats=DRIVING)),
                    ("an iPhone", jetlink('prepared', mode='ios', stats=StatsView(source='parked', reason='not_usb'))),
                    ("no host", jetlink('prepared', present=False, port_state='empty')),
                    ("the link off", jetlink('off', stats=StatsView(source='parked', reason='link_off'))),
                    ("JetLink unavailable", jetlink('unavailable', reason="JetLink needs a newer API"))):
      with self.subTest(case=case):
        self.assertIsNone(v.jetson)

  def test_the_onroad_badge_preview(self):
    self.assertEqual(jetlink('prepared').onroad, egpu_badge.Badge(egpu_badge.Level.IDLE, "LINK", "READY"))
    driving = jetlink('active', offroad=False, stats=DRIVING).onroad
    assert driving is not None
    self.assertEqual(driving.level, egpu_badge.Level.GOOD)
    self.assertIsNone(bmp.view(bmp.Inputs(models=dm.view(SMALL))).onroad, "nothing in play: no badge")

  def test_rings_carry_their_readings_for_the_trend(self):
    v = jetlink('prepared')
    assert v.stats is not None
    self.assertEqual([r.num for r in v.stats.rings], [61.4, 23.0, 87.0])
    self.assertEqual([r.trend for r in v.stats.rings], [(), (), ()], "the view has no trend of its own")
    trended = bmp.with_trends(v, {"Power": (22.0, 23.0)})
    assert trended.stats is not None
    self.assertEqual([r.trend for r in trended.stats.rings], [(), (22.0, 23.0), ()])
    self.assertIs(bmp.with_trends(jetlink('prepared', stats=StatsView(source='parked', reason='asleep')), {"Power": (1.0,)}).stats,
                  None, "no reading, nothing to add a trend to")

  def test_hot_jetson_is_red(self):
    v = jetlink('prepared', stats=StatsView(source='parked', host={**HOST, 'temp_c': 92.0}))
    assert v.stats is not None
    self.assertEqual(v.stats.rings[0].tone, dm.ERROR)


class TestChestnut(unittest.TestCase):
  def test_driving(self):
    v = chestnut('active', offroad=False)
    self.assertEqual((v.hardware, v.tone, v.facts), (bmp.CHESTNUT, dm.DRIVE, "On the USB-C port"))
    self.assertEqual([m.role for m in v.models], ["Driving", "Standby"])
    assert v.stats is not None
    self.assertEqual(v.stats.source, "Driving")
    self.assertEqual([r.value for r in v.stats.rings], ["71", "142", "64"])
    self.assertEqual(v.stats.rings[0].sub, "VRAM 64 °C")
    self.assertEqual(v.stats.rings[1].tone, dm.WORK)
    self.assertEqual(v.stats.metrics[1], ("Supply", "12.1 V", dm.IDLE))
    self.assertIsNone(v.notice)

  def test_loading_has_steps_and_no_measure(self):
    v = chestnut('loading', reading=None, offroad=False)
    assert v.work is not None
    self.assertIsNone(v.work.frac)
    self.assertEqual(v.work.steps[2], ("Loading", bmp.NOW))
    self.assertTrue(SMALL in v.work.msg)

  def test_no_reading_yet(self):
    v = chestnut('ready', reading=None)
    self.assertIsNone(v.stats)
    self.assertEqual((notice(v).title, notice(v).busy), ("Reading the chestnut", True))

  def test_faults_come_first(self):
    for faults, title in ((ChestnutFaults(overheated=True), "The chestnut overheated"),
                          (ChestnutFaults(model=True), "The big model failed on the chestnut"),
                          (ChestnutFaults(pcie="Power lost"), "The chestnut's GPU is unavailable")):
      with self.subTest(title=title):
        v = chestnut('ready', faults=faults)
        self.assertEqual((notice(v).title, notice(v).tone, v.tone), (title, dm.ERROR, dm.ERROR))

  def test_gone_from_the_port_this_drive(self):
    v = chestnut('disconnected', reading=None, faults=ChestnutFaults(not_detected=True))
    self.assertEqual(v.hardware, bmp.CHESTNUT)
    self.assertEqual(v.facts, "Not on the USB-C port")
    self.assertEqual((v.models[0].name, v.models[0].role, v.models[0].tone), ("Chestnut", "Not detected", dm.ERROR))
    self.assertEqual(notice(v).title, "The chestnut is not detected")

  def test_the_badge_preview_and_the_heat_bar(self):
    v = chestnut('active', offroad=False)
    self.assertEqual(v.onroad, egpu_badge.Badge(egpu_badge.Level.GOOD, "142W", "71°"))
    self.assertEqual(v.onroad_bar, egpu_badge.Badge(egpu_badge.Level.GOOD, "142W", "", 0.275))
    self.assertAlmostEqual(v.heat or 0.0, 0.275)
    self.assertAlmostEqual(chestnut('ready').heat or 0.0, 0.275, msg="the heat with the chestnut parked too")
    self.assertIsNone(chestnut('ready', reading=None).heat)
    self.assertIsNone(chestnut('active').jetson, "a chestnut has no Jetson shortcut")

  def test_supply_fault(self):
    import dataclasses
    v = chestnut('active', reading=dataclasses.replace(CHESTNUT, supply_fault=True))
    assert v.stats is not None
    self.assertEqual(v.stats.metrics[1], ("Supply", "12.1 V", dm.ERROR))
    self.assertEqual((notice(v).title, notice(v).tone), ("The 12V supply has a fault", dm.ERROR))

  def test_jetlink_comes_first(self):
    st = status('prepared')
    v = bmp.view(bmp.Inputs(models=dm.view(SMALL, st, None, 'ready', BIG), status=st, chestnut_state='ready'))
    self.assertEqual(v.hardware, bmp.JETLINK)


class TestPanelReader(unittest.TestCase):
  """A borrower's gadget bounce reads as no host and no speed for a few seconds: the panel holds both."""
  def setUp(self):
    from openpilot.selfdrive.ui.bp.lib import big_model_panel_reader as bmr
    self.bmr = bmr
    self.now = 100.0
    self.reader = bmr.PanelReader(clock=lambda: self.now)
    self.models = types.SimpleNamespace(status=status('prepared'), speed='super-speed')
    self.models.update = lambda: dm.view(SMALL, self.models.status, self.models.speed)
    self.reader._models = self.models  # ty: ignore[invalid-assignment]
    self.reader._stats = types.SimpleNamespace(get=lambda: PARKED)  # ty: ignore[invalid-assignment]

  def read(self, dt: float) -> bmp.View:
    self.now += dt
    return self.reader.update()

  def test_the_speed_and_host_hold_through_a_bounce(self):
    self.assertEqual(self.read(1).badges[0], ("USB 3", dm.DRIVE))
    self.models.status, self.models.speed = status('prepared', present=False, port_state='empty'), None
    self.assertEqual(self.read(3).badges[0], ("USB 3", dm.DRIVE), "a bounce does not drop the connection")
    self.assertEqual(self.read(self.bmr.HOST_HOLD_S).badges, (), "a host gone past the hold is gone")

  def test_another_link_drops_the_host(self):
    """USB to iOS: the Jetson's name and speed are gone at once, not held as through a bounce."""
    v = self.read(1)
    self.assertEqual(v.badges[0], ("USB 3", dm.DRIVE))
    self.assertEqual(self.reader._host_name, 'Orin Nano Super')
    self.models.status, self.models.speed = status('prepared', mode='ios', transport='iOS'), None
    self.reader._stats = types.SimpleNamespace(get=lambda: StatsView(source='parked', reason='not_usb'))  # ty: ignore[invalid-assignment]
    self.read(1)
    self.assertIsNone(self.reader._host_name)
    self.assertIsNone(self.reader._speed)
    self.read(30)
    self.assertIsNone(self.reader._host_name, "still gone 30 s later")

  def trends(self, v: bmp.View) -> list[tuple[float, ...]]:
    assert v.stats is not None
    return [r.trend for r in v.stats.rings]

  def test_a_reading_a_second_into_each_trend(self):
    self.assertEqual(self.trends(self.read(1))[1], (23.0,))
    self.assertEqual(self.trends(self.read(0.5))[1], (23.0,), "the view refreshes faster than the trend")
    hosts = iter(range(24, 200))
    self.reader._stats = types.SimpleNamespace(  # ty: ignore[invalid-assignment]
      get=lambda: StatsView(source='parked', host={**HOST, 'power_w': float(next(hosts))}, server=PARKED.server))
    self.assertEqual(self.trends(self.read(0.5))[1], (23.0, 24.0))
    for _ in range(self.bmr.TREND_LEN + 5):
      v = self.read(self.bmr.TREND_PERIOD_S)
    power = self.trends(v)[1]
    self.assertEqual(len(power), self.bmr.TREND_LEN, "the last minute only")
    self.assertEqual(power[-1], v.stats.rings[1].num if v.stats else None, "the newest last")

  def test_a_trend_starts_over_after_a_gap_or_on_another_source(self):
    self.read(1)
    self.read(1)
    self.assertEqual(len(self.trends(self.read(1))[0]), 3)
    self.assertEqual(len(self.trends(self.read(self.bmr.TREND_GAP_S + 1))[0]), 1, "the panel was hidden")
    self.read(1)
    self.reader._stats = types.SimpleNamespace(get=lambda: DRIVING)  # ty: ignore[invalid-assignment]
    self.models.status = status('active')
    self.assertEqual(len(self.trends(self.read(1))[0]), 1, "parked and driving are two stretches")


if __name__ == "__main__":
  unittest.main()
