"""
The home screen's Driving Models card (selfdrive/ui/bp/lib/driving_models.py): which models it shows, which drives,
and what it says about JetLink's link. Pure view logic, so no JetLink or UI is needed; the StatusReader's USB speed is
read through a patched jetlink_adapter.
"""
import types
import unittest
from unittest import mock

from openpilot.bluepilot import jetlink_adapter
from openpilot.selfdrive.ui.bp.lib import driving_models as dm, jetlink_status


def status(**fields):
  base = {'phase': 'off', 'progress': None, 'mode': 'usb', 'port_state': None, 'transport': 'USB', 'reason': None,
          'enabled': True, 'active_model': None, 'model': None, 'holds_port': False, 'shown': True, 'default_model': None}
  return types.SimpleNamespace(**{**base, **fields})


def texts(tile):
  return [n.text for n in tile.notes]


class TestView(unittest.TestCase):
  def test_no_big_model(self):
    v = dm.view(None)
    self.assertIsNone(v.big)
    self.assertEqual((v.small.name, v.small.tag), (dm.DEFAULT_SMALL, ""))
    # JetLink checked out but the link off and nothing to say: still no big model
    self.assertIsNone(dm.view("Mine", status(shown=False)).big)

  def test_ios_ready_on_usb2(self):
    s = status(phase='prepared', mode='ios', port_state='connected', transport='iOS over USB (192.168.60.12)',
               model='Light Speed 2', active_model='Light Speed 2')
    v = dm.view("Small One", s, 'high-speed')
    self.assertEqual(v.big.role, dm.BIG)
    self.assertEqual((v.big.name, v.big.tag, v.big.tone), ("Light Speed 2", "Ready", dm.READY))
    self.assertEqual(v.big.facts, (dm.Fact(dm.SOURCE, "JetLink iOS"), dm.Fact(dm.LINK, "iOS over USB")))
    self.assertEqual([f.label for f in v.big.facts], ["Source", "Link"])
    self.assertEqual((v.big.badge, v.big.badge_tone), ("USB2", dm.WORK))
    self.assertEqual(v.big.notes, ())
    self.assertFalse(v.big.driving)
    self.assertEqual((v.small.name, v.small.tag, v.small.standby), ("Small One", "Fallback", False))

  def test_driving_on_usb3(self):
    v = dm.view(None, status(phase='active', active_model='Big', port_state='connected'), 'super-speed')
    self.assertTrue(v.big.driving)
    self.assertEqual((v.big.badge, v.big.badge_tone), ("USB3", dm.DRIVE))
    self.assertEqual((v.small.tag, v.small.standby), ("Standby", True))

  def test_no_speed_no_badge(self):
    self.assertEqual(dm.view(None, status(phase='prepared', model='Big')).big.badge, "")

  def test_preparing_shows_progress(self):
    s = status(phase='preparing', model='Big', progress={'stage': 'compile', 'frac': 0.42, 'msg': 'about 2 min left'})
    v = dm.view(None, s)
    self.assertEqual(v.big.tag, "Preparing 42%")
    self.assertAlmostEqual(v.big.progress, 0.42)
    self.assertEqual(texts(v.big), ["about 2 min left"])
    self.assertEqual(v.big.notes[0].tone, dm.WORK)

  def test_not_built_yet_and_port(self):
    v = dm.view(None, status(phase='prepared', model='Next', port_state='empty'))
    self.assertEqual(texts(v.big), ["Nothing on the USB port", dm.NOT_BUILT])
    self.assertIsNone(v.big.progress)
    self.assertEqual([f.kind for f in v.big.facts], [dm.SOURCE])

  def test_failed_and_unavailable(self):
    v = dm.view(None, status(phase='failed', model='Big'))
    self.assertEqual((v.big.tag, v.big.tone), ("Failed", dm.ERROR))
    v = dm.view(None, status(phase='unavailable', shown=False, reason="no warp built for this camera"))
    self.assertEqual(v.big.notes[0], dm.Note("no warp built for this camera", dm.ERROR))

  def test_unknown_phase_and_default_name(self):
    v = dm.view(None, status(phase='a phase from a newer jetlink', default_model='Default Big'))
    self.assertEqual((v.big.tag, v.big.name), ("Working", "Default Big"))
    self.assertEqual(dm.view(None, status(phase='prepared')).big.name, dm.NO_BIG_PICK)

  def test_chestnut(self):
    v = dm.view(None, chestnut_state='ready', chestnut_name='Nutty')
    self.assertEqual((v.big.name, v.big.tag, v.big.facts), ("Nutty", "Ready", (dm.Fact(dm.SOURCE, "chestnut"),)))
    self.assertTrue(dm.view(None, chestnut_state='active').big.driving)
    self.assertIsNone(dm.view(None, chestnut_state='disconnected').big)

  def test_jetlink_wins_over_a_chestnut_guess(self):
    # a JetLink host on the port can look like a chestnut to ui_state; JetLink's tile is the one shown
    v = dm.view(None, status(phase='prepared', model='Big'), chestnut_state='ready', chestnut_name='Nutty')
    self.assertEqual(v.big.facts[0].value, "JetLink")

  def test_every_phase_has_a_tag(self):
    for phase in jetlink_status.PHASE_LABELS:
      self.assertIn(phase, dm.JETLINK_TAGS)


# (view() arguments, the big tile's fact kinds, its link text, its badge and the badge's tone); None: no big model
STATES = {
  "no big model": (("S",), None),
  "usb, driving": (("S", status(phase='active', port_state='connected', active_model='B'), 'super-speed'),
                   ([dm.SOURCE, dm.LINK], "JetLink, USB", "USB3", dm.DRIVE)),
  "ios, ready on usb 2": (("S", status(phase='prepared', mode='ios', port_state='connected', model='B',
                                       transport='iOS over USB (192.168.60.12)'), 'high-speed'),
                          ([dm.SOURCE, dm.LINK], "JetLink, iOS over USB", "USB2", dm.WORK)),
  # the setting moved to iOS, the live link is still USB until the next boot: the source keeps its iOS
  "ios setting, usb link": (("S", status(phase='prepared', mode='ios', port_state='connected', model='B'), 'super-speed'),
                            ([dm.SOURCE, dm.LINK], "JetLink iOS, USB", "USB3", dm.DRIVE)),
  "usb 1": (("S", status(phase='prepared', port_state='connected', model='B'), 'full-speed'),
            ([dm.SOURCE, dm.LINK], "JetLink, USB", "USB1", dm.WORK)),
  "port empty": (("S", status(phase='prepared', port_state='empty', model='B')), ([dm.SOURCE], "JetLink", "", dm.IDLE)),
  "failed": (("S", status(phase='failed', reason='Phone app not running', model='B')), ([dm.SOURCE], "JetLink", "", dm.IDLE)),
  "chestnut": (("S", None, None, 'ready', 'Nutty'), ([dm.SOURCE], "chestnut", "", dm.IDLE)),
}


class TestFieldsNotText(unittest.TestCase):
  """What the surfaces decide on is data on the view (a fact's kind, a tile's role, its link text, the USB speed's
  tone), never the words drawn: renaming a label changes no decision."""

  def test_each_state(self):
    for name, (args, big) in STATES.items():
      with self.subTest(name):
        v = dm.view(*args)
        self.assertEqual((v.small.role, v.small.facts, v.small.link_text), (dm.SMALL, (), None))
        if big is None:
          self.assertIsNone(v.big)
          continue
        kinds, link_text, badge, badge_tone = big
        self.assertEqual(v.big.role, dm.BIG)
        self.assertEqual([f.kind for f in v.big.facts], kinds)
        self.assertEqual((v.big.link_text, v.big.badge, v.big.badge_tone), (link_text, badge, badge_tone))

  def test_compact_card_drops_the_source_row_and_keeps_why_it_cannot_run(self):
    tile = dm.view(*STATES["ios, ready on usb 2"][0]).big
    self.assertEqual(dm.card_rows(tile, compact=False), (tile.facts, tile.notes))
    self.assertEqual(dm.card_rows(tile, compact=True), ((dm.Fact(dm.LINK, "iOS over USB"),), ()))
    s = status(phase='preparing', reason='Phone app not running', model='B',
               progress={'stage': 'compile', 'frac': 0.5, 'msg': 'Compiling B'})
    failed = dm.view("S", s).big
    self.assertEqual(dm.card_rows(failed, compact=True), ((), (dm.Note('Phone app not running', dm.ERROR),)))

  def test_renaming_the_labels_changes_nothing(self):
    def decisions():
      out = []
      for args, _ in STATES.values():
        v = dm.view(*args)
        for tile in (v.small, v.big):
          if tile is not None:
            out.append((tile, dm.compact_detail(tile), dm.card_rows(tile, True), dm.card_rows(tile, False)))
      return out
    before = decisions()
    with mock.patch.dict(dm.FACT_LABELS, {dm.SOURCE: "Runs on", dm.LINK: "Via"}), \
         mock.patch.dict(dm.ROLE_LABELS, {dm.BIG: "Large", dm.SMALL: "Local"}):
      self.assertEqual(decisions(), before)
      self.assertEqual(dm.Fact(dm.SOURCE, "JetLink").label, "Runs on")


class TestSpeed(unittest.TestCase):
  def test_generations(self):
    self.assertEqual(jetlink_status.usb_generation('super-speed-plus'), 3)
    self.assertEqual(jetlink_status.usb_generation('super-speed'), 3)
    self.assertEqual(jetlink_status.usb_generation('high-speed'), 2)
    self.assertEqual(jetlink_status.usb_generation('low-speed'), 1)
    self.assertIsNone(jetlink_status.usb_generation(None))
    self.assertIsNone(jetlink_status.usb_generation('UNKNOWN'))

  def test_reader_reads_speed_only_when_asked_and_with_status(self):
    calls = []
    with mock.patch.object(jetlink_adapter, 'status', lambda: status()), \
         mock.patch.object(jetlink_adapter, 'usb_speed', lambda: calls.append(1) or 'high-speed'):
      self.assertIsNone(jetlink_status.StatusReader().speed())
      self.assertEqual(calls, [])
      self.assertEqual(jetlink_status.StatusReader(speed=True).speed(), 'high-speed')
    with mock.patch.object(jetlink_adapter, 'status', lambda: None), \
         mock.patch.object(jetlink_adapter, 'usb_speed', lambda: 'high-speed'):
      self.assertIsNone(jetlink_status.StatusReader(speed=True).speed())

  def test_usb_speed_off_without_link(self):
    with mock.patch.object(jetlink_adapter, 'link_on', lambda: False):
      self.assertIsNone(jetlink_adapter.usb_speed())


class TestCompactTile(unittest.TestCase):
  """MICI's page: one block of text under the chip."""

  def test_short_name(self):
    self.assertEqual(dm.short_name("North Nevada v2 (November 04, 2026)"), "North Nevada v2")
    self.assertEqual(dm.short_name("Plain"), "Plain")
    self.assertEqual(dm.short_name("(Only parens)"), "(Only parens)")

  def test_link_text(self):
    usb = dm.view("S", status(phase='active', port_state='connected', transport='USB', active_model='B')).big
    self.assertEqual(usb.link_text, "JetLink, USB")
    ios = dm.view("S", status(phase='prepared', mode='ios', port_state='connected',
                              transport='iOS over USB (192.168.60.12)', active_model='B')).big
    self.assertEqual(ios.link_text, "JetLink, iOS over USB")
    self.assertEqual(dm.view("S", None, None, 'ready', 'C').big.link_text, "chestnut")
    self.assertIsNone(dm.view("S").small.link_text)

  def test_detail_order(self):
    # why it cannot run beats the build's progress
    failed = dm.view("S", status(phase='failed', reason='Phone app not running', model='B',
                                 progress={'stage': 'compile', 'frac': 0.5, 'msg': 'Compiling B'})).big
    self.assertEqual(dm.compact_detail(failed), ("Phone app not running", dm.ERROR))
    preparing = dm.view("S", status(phase='preparing', model='B',
                                    progress={'stage': 'compile', 'frac': 0.5, 'msg': 'Compiling B'})).big
    self.assertEqual(dm.compact_detail(preparing), ("Compiling B", dm.WORK))
    # what is on the port beats the bare source
    empty = dm.view("S", status(phase='connecting', port_state='empty', model='B')).big
    self.assertEqual(dm.compact_detail(empty)[0], "Nothing on the USB port")
    # connected and nothing else to say: the link
    linked = dm.view("S", status(phase='active', port_state='connected', transport='USB', active_model='B')).big
    self.assertEqual(dm.compact_detail(linked), ("JetLink, USB", dm.IDLE))
    # the on-device model alone has nothing to add
    self.assertIsNone(dm.compact_detail(dm.view("S").small))


class TestViewReader(unittest.TestCase):
  """The live reader both homes share (driving_models_reader.ViewReader), against a patched JetLink and ui_state."""

  def setUp(self):
    from openpilot.selfdrive.ui.bp.lib import driving_models_reader
    self.mod = driving_models_reader
    self.ui = types.SimpleNamespace(chestnut_state=types.SimpleNamespace(value='disconnected'), sm={})
    patcher = mock.patch.object(driving_models_reader, 'ui_state', self.ui)
    patcher.start()
    self.addCleanup(patcher.stop)

  def reader(self, clock):
    return self.mod.ViewReader(params=mock.Mock(), clock=clock)

  def test_jetlink_view_and_speed(self):
    s = status(phase='active', port_state='connected', transport='USB', active_model='Big')
    with mock.patch.object(jetlink_adapter, 'status', return_value=s), \
         mock.patch.object(jetlink_adapter, 'usb_speed', return_value='super-speed'):
      v = self.reader(lambda: 0.0).update()
    self.assertEqual((v.big.name, v.big.badge), ("Big", "USB3"))
    self.assertTrue(v.small.standby)

  def test_on_device_name_and_no_big(self):
    self.ui.sm = {"modelManagerSP": types.SimpleNamespace(activeBundle=types.SimpleNamespace(ref='x', displayName='Mine'))}
    with mock.patch.object(jetlink_adapter, 'status', return_value=None):
      v = self.reader(lambda: 0.0).update()
    self.assertIsNone(v.big)
    self.assertEqual(v.small.name, "Mine")

  def test_chestnut_name_read_at_most_once_a_second(self):
    self.ui.chestnut_state = types.SimpleNamespace(value='ready')
    now = [0.0]
    bundle = types.SimpleNamespace(displayName='Chestnut One')
    with mock.patch.object(jetlink_adapter, 'status', return_value=None), \
         mock.patch('openpilot.sunnypilot.models.helpers.get_selected_bundle', return_value=bundle) as picked:
      r = self.reader(lambda: now[0])
      self.assertEqual(r.update().big.name, "Chestnut One")
      now[0] = 0.5
      r.update()
      self.assertEqual(picked.call_count, 1)
      now[0] = 1.2
      r.update()
      self.assertEqual(picked.call_count, 2)


if __name__ == '__main__':
  unittest.main()
