"""The comma four home's update chip and the sheet it opens (bp/mici/layouts/update_sheet.py): what they say in each
updater state, which buttons the sheet offers and what each does, and the home's tap on the chip and swipe up."""
import types
from typing import Any
from unittest import mock

import raylib_nb as rl

from openpilot.bluepilot.system.updated import status as st
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import updater_view as uv
from openpilot.selfdrive.ui.bp.mici.layouts import update_sheet as us
from openpilot.selfdrive.ui.bp.tests.test_updater_view import params, status, view
from openpilot.system.ui.lib.application import MouseEvent, MousePos

READY = {"p": params(update_available=True, new_description="8.0 / bp-dev / d41e2a9 / Dec 06"),
         "s": status(check={"result": st.AVAILABLE, "ahead": 0, "behind": 4, "remote": "d41e2a9c0"}), "notes": "- fixes"}
DOWNLOADING = {"p": params(updater_state="downloading...", fetch_available=True),
               "s": status(phase=st.DOWNLOADING, detail="Receiving objects", percent=45.0)}


def names(row) -> list[str]:
  return [b.name for b in row]


class TestChip(OpenpilotTestCase):
  def test_a_running_step_shows_its_percent_and_fills(self):
    c = us.chip(view(**DOWNLOADING))
    self.assertEqual((c.label, c.tone, c.fraction, c.working), ("Downloading 45%", hc.WORK, 0.45, True))

  def test_a_step_with_no_percent_sweeps(self):
    c = us.chip(view(p=params(updater_state="downloading..."), s=status(phase=st.LFS, detail="Large files")))
    self.assertTrue(c.working)
    self.assertIsNone(c.fraction)

  def test_otherwise_the_state(self):
    for kw, label, tone in ((READY, "Update ready", hc.INFO), ({}, "Up to date", hc.GOOD),
                            ({"p": params(failed_count=2)}, "Check failed", hc.BAD),
                            ({"running": False}, "Updater not running", hc.BAD),
                            ({"p": params(disabled=True)}, "Updates off", hc.IDLE)):
      with self.subTest(label=label):
        c = us.chip(view(**kw))
        self.assertEqual((c.label, c.tone, c.working), (label, tone, False))


class TestSheetWords(OpenpilotTestCase):
  def test_the_second_line(self):
    self.assertEqual(us.fact(view(**READY)), "Origin: 4 commits ahead")
    self.assertEqual(us.fact(view(p=params(target_branch="bp-dev"))), "Next branch: bp-dev")
    self.assertEqual(us.fact(view()), "Branch: bp-8.0-tony-dev")


class TestButtons(OpenpilotTestCase):
  def test_a_ready_update(self):
    row = us.buttons(view(**READY), offroad=True, has_panel=True)
    self.assertEqual(names(row), [uv.INSTALL, us.REFRESH, us.NOTES, us.MORE])
    self.assertTrue(all(b.enabled for b in row))
    self.assertEqual([b.primary for b in row], [True, False, False, False])

  def test_with_the_car_on_only_notes_and_more_can_be_pressed(self):
    for offroad, onroad_view in ((False, False), (True, True), (False, True)):
      row = us.buttons(view(**READY, onroad=onroad_view), offroad=offroad, has_panel=True)
      with self.subTest(offroad=offroad, onroad_view=onroad_view):
        self.assertEqual({b.name for b in row if b.enabled}, {us.NOTES, us.MORE})

  def test_check_and_download(self):
    self.assertEqual(names(us.buttons(view(), True, True)), [hc.CHECK, us.MORE])
    row = us.buttons(view(p=params(fetch_available=True)), True, True)
    self.assertEqual(names(row), [hc.DOWNLOAD, us.REFRESH, us.MORE])

  def test_while_a_step_runs_only_more(self):
    self.assertEqual(names(us.buttons(view(**DOWNLOADING), True, True)), [us.MORE])

  def test_the_repairs_while_the_updater_is_down(self):
    row = us.buttons(view(running=False), True, True)
    self.assertEqual(names(row), [us.REPAIR, us.MORE])
    self.assertTrue(row[0].primary and row[0].enabled)
    self.assertFalse(us.buttons(view(running=False), False, True)[0].enabled)

  def test_updates_off_and_no_panel(self):
    self.assertEqual(names(us.buttons(view(p=params(disabled=True)), True, True)), [us.MORE])
    self.assertEqual(names(us.buttons(view(), True, False)), [hc.CHECK])

  def test_a_waiting_press_disables_the_action(self):
    row = us.buttons(view(waiting=True), True, True)
    self.assertEqual((row[0].text, row[0].enabled), ("Waiting...", False))


class TestButtonWidths(OpenpilotTestCase):
  def test_labels_fit_whole_at_the_largest_size_that_fits_and_fill_the_row(self):
    def measure(_font, text, size):
      return types.SimpleNamespace(x=len(text) * size / 2)
    with mock.patch.object(us, "measure_text_cached", measure):
      size, widths = us.button_widths(["Install", "Refresh", "Notes", "More"], 496, None)
      self.assertEqual(size, us.BUTTON_FONTS[0])  # 434 px of labels and padding in 466: the largest size fits
      self.assertAlmostEqual(sum(widths) + 3 * us.BUTTON_GAP, 496)
      for label, w in zip(["Install", "Refresh", "Notes", "More"], widths, strict=True):
        self.assertGreaterEqual(w, len(label) * size / 2 + 2 * us.BUTTON_MIN_PAD)
      size, widths = us.button_widths(["x" * 60, "More"], 496, None)  # never fits: equal widths at the least size
      self.assertEqual(size, us.BUTTON_FONTS[-1])
      self.assertEqual(widths[0], widths[1])


class FakeState:
  def __init__(self, v: uv.PanelView):
    self.view = v
    self.checked = "5 min ago"
    self.signal = mock.Mock()

  def force(self):
    pass

  def poll(self):
    pass


class TestSheetPresses(OpenpilotTestCase):
  def sheet(self, v: uv.PanelView, panel=None) -> Any:
    sheet = us.UpdateSheetMici(panel)
    self.state = FakeState(v)
    patch = mock.patch.object(us, "update_state", lambda: self.state)
    patch.start()
    self.addCleanup(patch.stop)
    offroad = mock.patch.object(us.ui_state, "is_offroad", return_value=True)
    self.offroad = offroad.start()
    self.addCleanup(offroad.stop)
    return sheet

  def test_check_and_download_signal_updated(self):
    for kw, sig in (({}, us.CHECK_SIGNAL), ({"p": params(fetch_available=True)}, us.DOWNLOAD_SIGNAL)):
      sheet = self.sheet(view(**kw))
      with self.subTest(signal=sig), mock.patch("openpilot.common.time_helpers.system_time_valid", return_value=True):
        sheet.press(us.buttons(sheet.view, True, False)[0].name)
        self.state.signal.assert_called_once_with(sig)

  def test_no_clock_asks_for_wifi_instead(self):
    from openpilot.selfdrive.ui.mici.widgets import dialog
    sheet = self.sheet(view())
    with (mock.patch("openpilot.common.time_helpers.system_time_valid", return_value=False),
          mock.patch.object(dialog, "BigDialog") as message, mock.patch.object(us.gui_app, "push_widget") as pushed):
      sheet.press(hc.CHECK)
    self.state.signal.assert_not_called()
    pushed.assert_called_once_with(message.return_value)

  def test_nothing_runs_with_the_car_on(self):
    sheet = self.sheet(view(**READY))
    self.offroad.return_value = False
    with mock.patch.object(us.gui_app, "push_widget") as pushed:
      for name in (uv.INSTALL, us.REFRESH):
        sheet.press(name)
    pushed.assert_not_called()
    self.state.signal.assert_not_called()

  def test_a_button_the_sheet_does_not_show_does_nothing(self):
    sheet = self.sheet(view(**DOWNLOADING))
    with mock.patch.object(us.gui_app, "push_widget") as pushed:
      sheet.press(hc.CHECK)
      sheet.press(uv.INSTALL)
    pushed.assert_not_called()
    self.state.signal.assert_not_called()

  def test_install_asks_with_a_slider_or_backs_the_key_up_first(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings import utilities_mici
    from openpilot.selfdrive.ui.mici.widgets import dialog
    sheet = self.sheet(view(**READY))
    with (mock.patch.object(utilities_mici, "install_guard", return_value=False) as guard,
          mock.patch.object(dialog, "BigConfirmationDialog") as slider, mock.patch.object(us.gui_app, "push_widget") as pushed,
          mock.patch.object(us.gui_app, "texture")):
      sheet.press(uv.INSTALL)
      guard.assert_called_once()
      pushed.assert_called_once_with(slider.return_value)
      guard.return_value = True  # an AGNOS flash with the key's backup due: the guard asks instead
      pushed.reset_mock()
      sheet.press(uv.INSTALL)
      pushed.assert_not_called()

  def test_more_closes_the_sheet_then_opens_the_software_panel(self):
    panel = object()
    sheet = self.sheet(view(), panel)
    with mock.patch.object(sheet, "dismiss") as dismiss, mock.patch.object(us.gui_app, "push_widget") as pushed:
      sheet.press(us.MORE)
      pushed.assert_not_called()
      dismiss.call_args.args[0]()
      pushed.assert_called_once_with(panel)

  def test_a_tap_runs_the_button_it_starts_and_ends_on(self):
    sheet = self.sheet(view(**READY))
    install, notes = us.Button(uv.INSTALL, "Install", True, True), us.Button(us.NOTES, "Notes", True)
    sheet._targets = [(install, rl.Rectangle(20, 166, 100, 60)), (notes, rl.Rectangle(130, 166, 100, 60))]
    with mock.patch.object(sheet, "press") as press, mock.patch.object(us.NavWidget, "_handle_mouse_release"):
      for start, end, want in (((50, 190), (60, 200), uv.INSTALL), ((50, 190), (150, 200), None), ((50, 20), (50, 20), None)):
        press.reset_mock()
        sheet._pressed = MousePos(*start)
        sheet._handle_mouse_release(MousePos(*end))
        with self.subTest(start=start, end=end):
          if want is None:
            press.assert_not_called()
          else:
            press.assert_called_once_with(want)


def event(x: float, y: float, pressed: bool = False, released: bool = False) -> MouseEvent:
  return MouseEvent(MousePos(x, y), 0, pressed, released, not released, 0.0)


class TestHomeOpensTheSheet(OpenpilotTestCase):
  def home_view(self) -> tuple[Any, Any]:
    from openpilot.selfdrive.ui.bp.mici.layouts import home
    view: Any = home.BpMiciHomeLayout.__new__(home.BpMiciHomeLayout)  # no window: textures aren't loaded
    view._fan_icon = types.SimpleNamespace(rect=rl.Rectangle(484, 194, 44, 44))
    view._shortcut_icons = {}
    view._shortcut_actions = {}
    view._update_chip = types.SimpleNamespace(rect=rl.Rectangle(330, 110, 198, 44))
    view._software_panel = "panel"
    view._swipe_from, view._swiped_up = None, False
    return home, view

  def swipe(self, home, view, start: tuple[float, float], end: tuple[float, float]) -> None:
    """A press, a release and the release's tap, in the order Widget delivers them."""
    with mock.patch.object(home.Widget, "_handle_mouse_event"):
      home.BpMiciHomeLayout._handle_mouse_event(view, event(*start, pressed=True))
      home.BpMiciHomeLayout._handle_mouse_event(view, event(*end, released=True))
    home.BpMiciHomeLayout._handle_mouse_release(view, MousePos(*end))

  def test_a_tap_on_the_chip_opens_the_sheet(self):
    home, view = self.home_view()
    with mock.patch.object(home.update_sheet, "open_update_sheet") as opened, \
         mock.patch.object(home.MiciHomeLayoutSP, "_handle_mouse_release") as settings:
      self.swipe(home, view, (400, 130), (402, 131))
      opened.assert_called_once_with("panel")
      settings.assert_not_called()

  def test_a_swipe_up_opens_the_sheet_and_not_settings(self):
    home, view = self.home_view()
    with mock.patch.object(home.update_sheet, "open_update_sheet") as opened, \
         mock.patch.object(home.MiciHomeLayoutSP, "_handle_mouse_release") as settings:
      self.swipe(home, view, (200, 200), (220, 80))
      opened.assert_called_once_with("panel")
      settings.assert_not_called()
      self.assertFalse(view._swiped_up)

  def test_a_short_or_sideways_move_is_a_tap(self):
    home, view = self.home_view()
    for start, end in (((200, 200), (200, 170)), ((100, 200), (300, 120)), ((200, 80), (200, 200))):
      with (self.subTest(start=start, end=end), mock.patch.object(home.update_sheet, "open_update_sheet") as opened,
            mock.patch.object(home.MiciHomeLayoutSP, "_handle_mouse_release") as settings):
        self.swipe(home, view, start, end)
        opened.assert_not_called()
        settings.assert_called_once()

  def test_the_chip_leaves_room_for_the_commit(self):
    home, view = self.home_view()
    chip = mock.Mock()
    view._update_chip = chip
    view._version_commit_label = types.SimpleNamespace(text="abc1234", text_width=140.0)
    home.BpMiciHomeLayout._place_chip(view, rl.Rectangle(0, 0, 536, 240))
    right, _center, room = chip.set_anchor.call_args.args
    self.assertEqual(right, 536 - home.HOME_PADDING)
    self.assertEqual(right - room, home.HOME_PADDING + 140 + home.CHIP_GAP)
    view._version_commit_label = types.SimpleNamespace(text="", text_width=0.0)  # a release branch: no commit line
    home.BpMiciHomeLayout._place_chip(view, rl.Rectangle(0, 0, 536, 240))
    self.assertEqual(chip.set_anchor.call_args.args[2], 536 - 2 * home.HOME_PADDING)


class TestUpdateState(OpenpilotTestCase):
  def test_a_press_waits_until_updated_leaves_idle_or_the_wait_runs_out(self):
    state = us.UpdateState(mock.Mock())
    reader = state._reader
    reader.params, reader.status = params(), status(phase=st.IDLE)
    with mock.patch.object(us.threading, "Thread"), mock.patch.object(us.time, "monotonic", return_value=100.0):
      state.signal(us.CHECK_SIGNAL)
      self.assertTrue(state.waiting())
    with mock.patch.object(us.time, "monotonic", return_value=100.0 + us.UPDATED_TIMEOUT + 1):
      self.assertFalse(state.waiting())
    with mock.patch.object(us.threading, "Thread"), mock.patch.object(us.time, "monotonic", return_value=200.0):
      state.signal(us.CHECK_SIGNAL)
      reader.params = params(updater_state="checking...")
      self.assertFalse(state.waiting())
