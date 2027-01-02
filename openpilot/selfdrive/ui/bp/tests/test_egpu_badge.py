"""
The onroad external GPU badge (lib/egpu_badge.py): what a chestnut or a JetLink host shows in each state, which
states the Warnings setting keeps, the heat bar, and the reader's timers. The drawing is in test_ui_frames.py.
"""
import unittest
from typing import NamedTuple
from unittest import mock

from openpilot.selfdrive.ui.bp.lib import egpu_badge
from openpilot.selfdrive.ui.bp.lib.egpu_badge import (Badge, BadgeMode, BadgeReader, ChestnutFaults, ChestnutTelemetry,
                                                      Level, chestnut_badge, jetlink_badge, visible)

WORKING = ChestnutTelemetry(power_w=142.4, temp_c=71.0, memory_temp_c=64.0)
NO_FAULTS = ChestnutFaults()


class Status(NamedTuple):
  """jetlink.openpilot.status.Status's fields the badge reads."""
  phase: str
  shown: bool = True
  reason: str | None = None
  progress: dict | None = None
  mode: str = 'usb'


def shown(badge: Badge | None) -> Badge:
  assert badge is not None
  return badge


class TestChestnutBadge(unittest.TestCase):
  def test_big_model_driving_shows_watts_and_temperature(self):
    self.assertEqual(chestnut_badge('active', WORKING, NO_FAULTS), Badge(Level.GOOD, "142W", "71°"))

  def test_before_modeld_reads_the_gpu(self):
    self.assertEqual(chestnut_badge('active', ChestnutTelemetry(), NO_FAULTS), Badge(Level.GOOD, "GPU", ""))

  def test_hot_before_the_overheat_alert(self):
    for t in (ChestnutTelemetry(150., 91., 60.), ChestnutTelemetry(150., 70., 86.)):
      with self.subTest(t=t):
        self.assertEqual(shown(chestnut_badge('active', t, NO_FAULTS)).level, Level.WARN)
    self.assertEqual(shown(chestnut_badge('active', ChestnutTelemetry(176., 97., 80.), NO_FAULTS)).label, "HOT 97°")
    self.assertEqual(shown(chestnut_badge('active', WORKING, ChestnutFaults(overheated=True))).level, Level.WARN)

  def test_faults_by_hardwared_s_alerts(self):
    cases = {
      ChestnutFaults(not_detected=True): "NO USB",
      ChestnutFaults(pcie="Chestnut power lost. Check the 12V connection, then restart the car."): "NO 12V",
      ChestnutFaults(pcie="Chestnut power disconnected. Check the 12V connection, then restart the car."): "NO 12V",
      ChestnutFaults(pcie="Chestnut power restored. Restart the car to retry."): "RESTART",
      ChestnutFaults(pcie="Chestnut GPU unavailable. Check the GPU is securely seated, then restart the car."): "PCIe LINK",
      ChestnutFaults(model=True): "MODEL",
    }
    for faults, label in cases.items():
      with self.subTest(label=label):
        # a fault wins over whatever ui_state still says
        self.assertEqual(chestnut_badge('active', WORKING, faults), Badge(Level.FAULT, "GPU", label))
    self.assertEqual(chestnut_badge('failed', WORKING, NO_FAULTS), Badge(Level.FAULT, "GPU", "FAILED"))

  def test_not_driving_yet(self):
    self.assertEqual(chestnut_badge('loading', WORKING, NO_FAULTS), Badge(Level.IDLE, "GPU", "LOADING"))
    self.assertEqual(chestnut_badge('uncompiled', WORKING, NO_FAULTS), Badge(Level.IDLE, "GPU", "NOT BUILT", outline=True))
    self.assertIsNone(chestnut_badge('disconnected', WORKING, NO_FAULTS))

  def test_heat_bar_stands_in_for_the_temperature(self):
    badge = chestnut_badge('active', WORKING, NO_FAULTS, bar=True)
    assert badge is not None and badge.fill is not None
    self.assertEqual(badge.label, "")
    self.assertAlmostEqual(badge.fill, (71. - 60.) / 40.)
    # the memory's own limit counts when it is the nearer one
    memory = egpu_badge.heat_fraction(ChestnutTelemetry(0., 70., 88.))
    assert memory is not None
    self.assertAlmostEqual(memory, (88. - 60.) / 35.)
    self.assertEqual(egpu_badge.heat_fraction(ChestnutTelemetry(0., 40., 30.)), 0.0)
    self.assertEqual(egpu_badge.heat_fraction(ChestnutTelemetry(0., 120., 30.)), 1.0)
    # no reading, no bar; a hot GPU keeps its label
    self.assertIsNone(shown(chestnut_badge('active', ChestnutTelemetry(), NO_FAULTS, bar=True)).fill)
    self.assertEqual(shown(chestnut_badge('active', ChestnutTelemetry(176., 97., 80.), NO_FAULTS, bar=True)).label, "HOT 97°")


class TestJetlinkBadge(unittest.TestCase):
  def test_by_phase(self):
    cases = {
      'active': Badge(Level.GOOD, "LINK", "USB3"),
      'waiting': Badge(Level.READY, "LINK", "RE-ENGAGE"),
      'reconnecting': Badge(Level.FAULT, "LINK", "RECONNECT"),
      'failed': Badge(Level.FAULT, "LINK", "FAILED"),
      'prepared': Badge(Level.IDLE, "LINK", "READY"),
      'some new phase': Badge(Level.IDLE, "LINK", ""),
    }
    for phase, badge in cases.items():
      with self.subTest(phase=phase):
        self.assertEqual(jetlink_badge(Status(phase), 'super-speed'), badge)

  def test_connecting_names_what_it_is_set_to_connect_to(self):
    for mode, text in (('usb', "USB"), ('ios', "iOS"), ('wifi', "Wi-Fi"), ('some new mode', "LINK")):
      with self.subTest(mode=mode):
        self.assertEqual(jetlink_badge(Status('connecting', mode=mode), None), Badge(Level.IDLE, text, "CONNECTING", outline=True))

  def test_usb2_link_is_a_warning(self):
    self.assertEqual(jetlink_badge(Status('active'), 'high-speed'), Badge(Level.WARN, "LINK", "USB2"))
    self.assertEqual(jetlink_badge(Status('active'), None), Badge(Level.GOOD, "LINK", ""))

  def test_preparing_shows_progress(self):
    status = Status('preparing', progress={'stage': 'build', 'frac': 0.64, 'msg': 'Building'})
    self.assertEqual(jetlink_badge(status, None), Badge(Level.IDLE, "64%", "PREPARING"))

  def test_nothing_with_the_link_off_or_no_jetlink(self):
    self.assertIsNone(jetlink_badge(None, None))
    self.assertIsNone(jetlink_badge(Status('off'), None))
    self.assertIsNone(jetlink_badge(Status('connecting', shown=False), None))
    self.assertEqual(shown(jetlink_badge(Status('unavailable', shown=False, reason="USB 2 port"), None)).level, Level.FAULT)


class TestVisible(unittest.TestCase):
  def test_modes(self):
    by_level = {level: Badge(level, "GPU") for level in Level}
    for level, badge in by_level.items():
      with self.subTest(level=level):
        self.assertTrue(visible(badge, BadgeMode.always))
        self.assertFalse(visible(badge, BadgeMode.off))
        self.assertEqual(visible(badge, BadgeMode.warnings), level in (Level.WARN, Level.FAULT))
    self.assertFalse(visible(None, BadgeMode.always))

  def test_default_is_always(self):
    self.assertEqual(BadgeMode(1), BadgeMode.always)

  def test_the_style_is_the_badge_unless_set_to_the_icon(self):
    self.assertEqual(egpu_badge.read_style(FakeParams({})), egpu_badge.BadgeStyle.badge)  # ty: ignore[invalid-argument-type]
    self.assertEqual(egpu_badge.read_style(FakeParams({egpu_badge.STYLE_PARAM: 1})), egpu_badge.BadgeStyle.icon)  # ty: ignore[invalid-argument-type]
    self.assertEqual(egpu_badge.read_style(FakeParams({egpu_badge.STYLE_PARAM: 7})), egpu_badge.BadgeStyle.badge)  # ty: ignore[invalid-argument-type]


class FakeParams:
  def __init__(self, values: dict):
    self.values = values
    self.reads = 0

  def get(self, key, return_default=False):
    self.reads += 1
    return self.values.get(key)

  def get_bool(self, key):
    self.reads += 1
    return bool(self.values.get(key))


class TestBadgeReader(unittest.TestCase):
  def setUp(self):
    self.now = [0.0]
    self.params = FakeParams({egpu_badge.MODE_PARAM: 1})
    self.reader = BadgeReader(self.params, clock=lambda: self.now[0])  # ty: ignore[invalid-argument-type]  # a fake Params
    self.state = mock.patch.object(egpu_badge.ui_state, 'chestnut_state', mock.Mock(value='active'), create=True)
    self.state.start()
    self.addCleanup(self.state.stop)
    self.reader._read_telemetry = lambda: WORKING  # no chestnutState socket here

  def test_the_style_is_read_with_the_other_settings_and_changes_nothing_shown(self):
    self.assertEqual(self.reader.style, egpu_badge.BadgeStyle.badge)
    self.params.values[egpu_badge.STYLE_PARAM] = 1
    self.assertEqual(self.reader.update(), Badge(Level.GOOD, "142W", "71°"))  # each widget draws only its own style
    self.assertEqual(self.reader.style, egpu_badge.BadgeStyle.icon)
    self.params.values[egpu_badge.MODE_PARAM] = 0  # read even with the badge off: the settings gray by it
    self.params.values[egpu_badge.STYLE_PARAM] = 0
    self.now[0] += egpu_badge.SLOW_PERIOD_S
    self.assertIsNone(self.reader.update())
    self.assertEqual(self.reader.style, egpu_badge.BadgeStyle.badge)

  def test_chestnut_badge_and_params_on_a_timer(self):
    self.assertEqual(self.reader.update(), Badge(Level.GOOD, "142W", "71°"))
    self.assertFalse(self.reader.jetlink)
    reads = self.params.reads
    for _ in range(30):
      self.reader.update()
    self.assertEqual(self.params.reads, reads)
    self.now[0] = egpu_badge.SLOW_PERIOD_S
    self.reader.update()
    self.assertGreater(self.params.reads, reads)

  def test_off_and_warnings_only(self):
    self.params.values[egpu_badge.MODE_PARAM] = 0
    self.assertIsNone(self.reader.update())
    self.params.values[egpu_badge.MODE_PARAM] = 2
    self.now[0] += egpu_badge.SLOW_PERIOD_S
    self.assertIsNone(self.reader.update())
    self.params.values[egpu_badge.OVERHEATED_ALERT] = {'text': 'Chestnut overheated.', 'extra': ''}
    self.now[0] += egpu_badge.SLOW_PERIOD_S
    self.assertEqual(shown(self.reader.update()).level, Level.WARN)

  def test_a_chestnut_gone_from_the_port_is_no_usb(self):
    self.reader.update()
    with mock.patch.object(egpu_badge.ui_state, 'chestnut_state', mock.Mock(value='disconnected'), create=True):
      self.params.values[egpu_badge.NOT_DETECTED_ALERT] = {'text': 'Chestnut not detected.', 'extra': ''}
      self.now[0] += egpu_badge.SLOW_PERIOD_S
      self.assertEqual(self.reader.update(), Badge(Level.FAULT, "GPU", "NO USB"))

  def test_jetlink_without_a_chestnut(self):
    with mock.patch.object(egpu_badge.ui_state, 'chestnut_state', mock.Mock(value='disconnected'), create=True), \
         mock.patch.object(egpu_badge.jetlink_adapter, 'link_on', return_value=True), \
         mock.patch.object(egpu_badge.jetlink_adapter, 'status', return_value=Status('reconnecting')), \
         mock.patch.object(egpu_badge.jetlink_adapter, 'usb_speed', return_value='super-speed'):
      self.assertEqual(self.reader.update(), Badge(Level.FAULT, "LINK", "RECONNECT"))
      self.assertTrue(self.reader.jetlink)
    with mock.patch.object(egpu_badge.ui_state, 'chestnut_state', mock.Mock(value='disconnected'), create=True), \
         mock.patch.object(egpu_badge.jetlink_adapter, 'link_on', return_value=False):
      self.now[0] += egpu_badge.SLOW_PERIOD_S
      self.assertIsNone(self.reader.update())



class TestEgpuIconView(unittest.TestCase):
  """egpu_watts.icon_view: the eGPU icon as BP view reads it (bluetooth/egpu_share.py IconShare)."""

  def test_running_loading_and_failed(self):
    from openpilot.selfdrive.ui.bp.lib.egpu_watts import icon_view
    self.assertIsNone(icon_view(None, None, 140., 70., 50., "MODEL"))
    self.assertEqual(icon_view("watts", None, 141.6, 71.2, 55., "MODEL"),
                     {"mode": "running", "link": False, "text": "142W", "temp": "71°", "tempColor": "#ffd200", "usage": .55,
                      "caption": ""})
    self.assertEqual((icon_view("watts", None, None, None, None, "MODEL") or {}).get("text"), "--W")
    self.assertEqual(icon_view("loading", None, None, None, None, "MODEL"),
                     {"mode": "loading", "link": False, "text": "", "temp": "", "tempColor": "#ffffff", "usage": None,
                      "caption": "LOADING"})
    self.assertEqual((icon_view("failed", None, None, None, None, "NO 12V") or {}).get("caption"), "NO 12V")

  def test_jetlink(self):
    from openpilot.selfdrive.ui.bp.lib.egpu_watts import icon_view
    from types import SimpleNamespace
    usb3 = SimpleNamespace(level=Level.GOOD, label="USB3")
    self.assertEqual(icon_view("link", usb3, 140., 70., 50., "MODEL"),
                     {"mode": "running", "link": True, "text": "LINK", "temp": "USB3", "tempColor": "#3cdc64", "usage": None,
                      "caption": ""})
    for text, label, shown_text in (("iOS", "CONNECTING", "iOS"), ("USB", "CONNECTING", "USB"), ("64%", "PREPARING", "")):
      view = icon_view("loading", Badge(Level.IDLE, text, label), None, None, None, "MODEL") or {}
      self.assertEqual((view.get("text"), view.get("caption")), (shown_text, label))


if __name__ == '__main__':
  unittest.main()
