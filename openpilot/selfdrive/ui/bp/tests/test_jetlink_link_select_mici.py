"""The comma four JetLink link selector (#314): a button showing the stored link that opens an Off / USB / iOS list.
Choosing one writes the setting once and goes back, so JetLink never sees an in-between mode; the current value, back,
and anything onroad write nothing.

No window here: fonts and textures are stubbed, and a tap is fed through the widget's own event handling with
drawing patched out.
"""
from unittest import mock

import raylib_nb as rl

from openpilot.bluepilot import jetlink_adapter
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.bp.lib import jetlink_settings
from openpilot.system.ui.lib.application import gui_app, MouseEvent, MousePos

LINK = jetlink_settings.LINK_PARAM
LABELS = [jetlink_settings.LINK_LABELS[m] for m in jetlink_adapter.SELECTABLE_MODES]


def _tap(widget) -> None:
  """Press and release inside the widget in one frame, through Widget.render's event handling (drawing patched out)."""
  pos = MousePos(20, 20)
  events = [MouseEvent(pos, 0, True, False, True, 0.0), MouseEvent(pos, 0, False, True, False, 0.0)]
  with mock.patch.object(type(gui_app), "mouse_events", new_callable=mock.PropertyMock, return_value=events), \
       mock.patch.object(widget, "_render"):
    widget.render(rl.Rectangle(0, 0, 160, 80))


class TestJetlinkLinkSelectMici(OpenpilotTestCase):
  def setUp(self):
    from openpilot.selfdrive.ui.ui_state import ui_state
    self.ui_state = ui_state
    self.writes: list[tuple[str, object]] = []
    self.pushed: list = []
    self.pops = mock.Mock()
    real_put, real_remove = Params.put, Params.remove

    def put(params, key, dat, block=False):
      self.writes.append((key, dat))
      real_put(params, key, dat, block=True)

    def remove(params, key):
      self.writes.append((key, None))
      real_remove(params, key)

    # ui_state is a singleton: its Params can belong to an earlier test's params directory
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture()),
                  mock.patch.object(gui_app, "push_widget", side_effect=self.pushed.append),
                  mock.patch.object(gui_app, "pop_widget", self.pops),
                  mock.patch.object(ui_state, "params", Params()),
                  mock.patch.object(ui_state, "started", False),
                  mock.patch.object(jetlink_adapter, "status", return_value=None),
                  mock.patch("raylib_nb.get_time", return_value=0.0),
                  mock.patch.object(Params, "put", put),
                  mock.patch.object(Params, "remove", remove)):
      patch.start()
      self.addCleanup(patch.stop)

  def _store(self, value):
    Params().put(LINK, value, block=True)
    self.writes.clear()

  def _layout(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.jetlink_mici import JetlinkLayoutMici
    layout = JetlinkLayoutMici()
    layout.show_event()
    return layout

  def _open_list(self, layout):
    _tap(layout.link)
    self.assertEqual(len(self.pushed), 1, "a tap on the link button opened no list")
    return self.pushed[-1]

  def _options(self, select) -> dict:
    return {button.text: button for button in select._scroller.items}

  def test_button_shows_the_stored_link_and_opens_the_three_choices(self):
    for value, shown in ((0, "Off"), (1, "USB"), (2, "iOS")):
      self._store(value)
      self.pushed.clear()
      layout = self._layout()
      with self.subTest(value=value):
        self.assertEqual(layout.link.value, shown)
        self.assertEqual(list(self._options(self._open_list(layout))), LABELS)
        self.assertEqual(self.writes, [])

  def test_choosing_a_new_link_writes_it_once_and_goes_back(self):
    self._store(0)
    layout = self._layout()
    _tap(self._options(self._open_list(layout))["iOS"])
    self.assertEqual([w for w in self.writes if w[0] == LINK], [(LINK, 2)])
    self.assertEqual(Params().get(LINK), 2)
    self.pops.assert_called_once_with()
    self.assertEqual(layout.link.value, "iOS")

  def test_button_shows_the_choice_before_the_write_lands(self):
    # the UI's put is asynchronous: a read straight after can still see the old value
    self._store(0)
    layout = self._layout()
    with mock.patch.object(Params, "put", lambda params, key, dat, block=False: self.writes.append((key, dat))):
      _tap(self._options(self._open_list(layout))["USB"])
    self.assertEqual(Params().get(LINK), 0)
    self.assertEqual(layout.link.value, "USB")

  def test_choosing_the_current_link_writes_nothing(self):
    self._store(1)
    _tap(self._options(self._open_list(self._layout()))["USB"])
    self.assertEqual(self.writes, [])
    self.pops.assert_called_once_with()

  def test_back_writes_nothing(self):
    self._store(1)
    layout = self._layout()
    select = self._open_list(layout)
    select._back_callback()  # what a swipe down runs, after NavWidget has popped the list itself
    self.assertEqual(self.writes, [])
    self.pops.assert_not_called()
    self.assertEqual(layout.link.value, "USB")

  def test_nothing_is_written_onroad(self):
    self._store(0)
    layout = self._layout()
    select = self._open_list(layout)
    self.ui_state.started = True
    self.assertFalse(layout.link.enabled)
    _tap(layout.link)
    self.assertEqual(len(self.pushed), 1, "the list opened onroad")
    _tap(self._options(select)["USB"])  # the list was already open when the car started
    self.assertEqual(self.writes, [])
    self.assertEqual(Params().get(LINK), 0)

  def test_a_value_the_list_does_not_offer_shows_off_and_is_left_alone(self):
    self._store(5)
    layout = self._layout()
    self.assertEqual(layout.link.value, "Off")
    layout.show_event()
    self.assertEqual(self.writes, [])
    self.assertEqual(Params().get(LINK), 5)
    _tap(self._options(self._open_list(layout))["Off"])  # Off is a real choice from an unoffered value
    self.assertEqual([w for w in self.writes if w[0] == LINK], [(LINK, 0)])

  def _confirm_adb_off(self, layout, choice):
    """Choose `choice` with ADB on: the list goes back and the ADB question is pushed. Returns its Yes: the slider the
    page's button opens, with the page's dismiss animation patched out."""
    Params().put_bool(jetlink_adapter.ADB, True, block=True)
    _tap(self._options(self._open_list(layout))[choice])
    page = self.pushed[-1]
    self.assertTrue(jetlink_settings.ADB_PROMPT in [getattr(w, "value", None) for w in page._scroller.items])
    page.dismiss = lambda callback: callback()
    _tap(page._scroller.items[-1])
    return self.pushed[-1]._confirm_callback

  def test_usb_or_ios_with_adb_on_asks_first_and_yes_turns_adb_off(self):
    # #584: JetLink will not take the USB port while ADB has it
    for choice, value in (("USB", 1), ("iOS", 2)):
      with self.subTest(choice=choice):
        self._store(0)
        self.pushed.clear()
        layout = self._layout()
        yes = self._confirm_adb_off(layout, choice)
        self.assertEqual(Params().get(LINK), 0)  # nothing written before Yes
        self.assertTrue(Params().get_bool(jetlink_adapter.ADB))
        yes()
        self.assertEqual(Params().get(LINK), value)
        self.assertFalse(Params().get_bool(jetlink_adapter.ADB))
        self.assertEqual(layout.link.value, choice)

  def test_no_leaves_adb_and_the_link_as_they_were(self):
    self._store(0)
    layout = self._layout()
    self._confirm_adb_off(layout, "USB")  # never confirmed: back is No
    self.assertEqual(Params().get(LINK), 0)
    self.assertTrue(Params().get_bool(jetlink_adapter.ADB))
    self.assertEqual(layout.link.value, "Off")

  def test_off_with_adb_on_does_not_ask(self):
    self._store(1)
    Params().put_bool(jetlink_adapter.ADB, True, block=True)
    layout = self._layout()
    _tap(self._options(self._open_list(layout))["Off"])
    self.assertEqual(len(self.pushed), 1)  # the list only
    self.assertEqual(Params().get(LINK), 0)
    self.assertTrue(Params().get_bool(jetlink_adapter.ADB))

  def test_adb_toggle_is_locked_with_the_reason_while_the_link_holds_the_port(self):
    # the developer panel's hook (#584); the link off again unlocks it
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.jetlink_mici import lock_adb
    from openpilot.selfdrive.ui.mici.widgets.button import GreyBigButton
    from openpilot.system.ui.widgets.scroller import NavScroller
    shown: list[bool] = []

    class Toggle(GreyBigButton):  # a stand-in with the real toggle's set_checked
      def set_checked(self, checked: bool):
        shown.append(checked)

    page, adb, ssh = NavScroller(), Toggle("adb", ""), GreyBigButton("ssh", "")
    page._scroller.add_widgets([adb, ssh])
    lock_adb(page._scroller, adb)
    items = page._scroller.items
    self.assertEqual((items[0], items[2]), (adb, ssh))
    self.assertEqual(getattr(items[1], "value", None), jetlink_settings.ADB_LOCKED)
    for link, locked in ((0, False), (1, True), (2, True), (3, False), (0, False)):
      with self.subTest(link=link):
        self._store(link)
        Params().put_bool(jetlink_adapter.ADB, True, block=True)
        del shown[:]
        self.assertEqual(adb.enabled, not locked)
        # locked: shown off, and ADB is turned off even where jetlinkd's guard is not running
        self.assertEqual(shown, [False] if locked else [])
        self.assertEqual(Params().get_bool(jetlink_adapter.ADB), not locked)
        self.assertEqual(items[1].is_visible, locked)

  def test_status_card_never_asks_for_a_reboot(self):
    from openpilot.selfdrive.ui.bp.lib import jetlink_status
    self._store(0)
    layout = self._layout()
    _tap(self._options(self._open_list(layout))["USB"])
    layout.status._update_state()
    self.assertEqual(layout.status.value, jetlink_status.headline(None))
    self.assertFalse("reboot" in layout.status.value.lower())
