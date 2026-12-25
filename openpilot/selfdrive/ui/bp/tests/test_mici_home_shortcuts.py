"""The comma four home row's BluePilot, Companion and Big Model shortcuts, as the comma 3X sidebar has them
(bp/mici/layouts/home.py): after the settings icon, each opening its panel, Big Model only with a big model in play."""
import types
from typing import Any
from unittest import mock

from openpilot.bluepilot import jetlink_adapter
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.bp.lib import jetlink_status
from openpilot.selfdrive.ui.ui_state import ChestnutState
from openpilot.system.ui.lib.application import MousePos


class FakeIcon:
  def __init__(self, x: float, visible: bool = True):
    self.rect = types.SimpleNamespace(x=x, y=180.0, width=44.0, height=44.0)
    self.is_visible = visible

  def set_visible(self, visible: bool) -> None:
    self.is_visible = visible


def view_with_icons(home, actions: dict[str, Any], big_model_shown: bool = True) -> Any:
  view: Any = home.BpMiciHomeLayout.__new__(home.BpMiciHomeLayout)  # no window: the icons' textures aren't loaded
  view._shortcut_icons = {home.BLUEPILOT: FakeIcon(80.0), home.COMPANION: FakeIcon(142.0),
                          home.BIG_MODEL: FakeIcon(204.0, visible=big_model_shown)}
  view._shortcut_actions = actions
  view._fan_icon = FakeIcon(484.0)  # the fan at the row's right end (test_fan_control.py)
  view._update_chip = types.SimpleNamespace(rect=types.SimpleNamespace(x=0.0, y=0.0, width=0.0, height=0.0))  # not drawn
  view._swiped_up = False
  return view


class TestMiciHomeShortcuts(OpenpilotTestCase):
  def test_a_tap_on_a_shortcut_opens_its_panel_and_anywhere_else_opens_settings(self):
    from openpilot.selfdrive.ui.bp.mici.layouts import home

    actions: dict[str, Any] = {name: mock.Mock() for name in (home.BLUEPILOT, home.COMPANION, home.BIG_MODEL)}
    view = view_with_icons(home, actions)
    point = MousePos
    with mock.patch.object(home.MiciHomeLayoutSP, "_handle_mouse_release") as settings:
      for name, x in ((home.BLUEPILOT, 100.0), (home.COMPANION, 136.0), (home.BIG_MODEL, 250.0)):  # 136: inside Companion's pad
        home.BpMiciHomeLayout._handle_mouse_release(view, point(x=x, y=200.0))
        actions[name].assert_called_once_with()
      home.BpMiciHomeLayout._handle_mouse_release(view, point(x=300.0, y=60.0))  # the title: settings, as upstream's
      settings.assert_called_once()

  def test_a_hidden_or_unwired_shortcut_takes_no_tap(self):
    from openpilot.selfdrive.ui.bp.mici.layouts import home

    view = view_with_icons(home, {home.BLUEPILOT: mock.Mock()}, big_model_shown=False)
    point = MousePos
    self.assertEqual(view.shortcut_at(point(x=100.0, y=200.0)), home.BLUEPILOT)
    self.assertIsNone(view.shortcut_at(point(x=160.0, y=200.0)))  # Companion: not wired
    self.assertIsNone(view.shortcut_at(point(x=220.0, y=200.0)))  # Big Model: hidden

  def test_big_model_shows_only_with_a_big_model_in_play(self):
    from openpilot.selfdrive.ui.bp.mici.layouts import home

    view = view_with_icons(home, {home.BIG_MODEL: mock.Mock()}, big_model_shown=False)
    view._link_icons = {}
    for in_play in (True, False):
      view._links_checked = -home.LINK_CHECK_S
      with (mock.patch.object(home.MiciHomeLayoutSP, "_update_state"), mock.patch.object(home, "active_links", return_value=set()),
            mock.patch.object(home.jetlink_status, "big_model_in_play", return_value=in_play)):
        home.BpMiciHomeLayout._update_state(view)
      self.assertEqual(view._shortcut_icons[home.BIG_MODEL].is_visible, in_play)
    view._shortcut_actions = {}  # no panel to open: hidden whatever is in play
    view._links_checked = -home.LINK_CHECK_S
    with (mock.patch.object(home.MiciHomeLayoutSP, "_update_state"), mock.patch.object(home, "active_links", return_value=set()),
          mock.patch.object(home.jetlink_status, "big_model_in_play", return_value=True)):
      home.BpMiciHomeLayout._update_state(view)
    self.assertFalse(view._shortcut_icons[home.BIG_MODEL].is_visible)

  def test_the_row_runs_settings_shortcuts_network_then_links(self):
    from openpilot.selfdrive.ui.bp.mici.layouts import home

    icon_paths = []

    class Icon:
      def __init__(self, path, *_a, **_k):
        icon_paths.append(path)
        self.path = path
        self.is_visible = True

      def set_visible(self, visible):
        self.is_visible = visible

    class Row:
      def __init__(self):
        self.widgets = [Icon("settings"), Icon("network")]

      def add_widget(self, widget):
        self.widgets.append(widget)

    view: Any = home.BpMiciHomeLayout.__new__(home.BpMiciHomeLayout)
    view._status_bar_layout = Row()
    with mock.patch.object(home.MiciHomeLayoutSP, "__init__", return_value=None), mock.patch.object(home, "IconWidget", Icon), \
         mock.patch.object(home, "HomeWordmark"):
      home.BpMiciHomeLayout.__init__(view)
    order = [icon.path for icon in view._status_bar_layout.widgets]
    shortcuts = [path for path, _size in home.SHORTCUT_ICONS.values()]
    self.assertEqual(order, ["settings", *shortcuts, "network", *home.LINK_ICONS.values()])
    self.assertFalse(any(view._shortcut_icons[name].is_visible for name in home.SHORTCUT_ICONS))  # until wired


class TestBigModelInPlay(OpenpilotTestCase):
  def test_a_chestnut_or_jetlink_with_something_to_show(self):
    status = types.SimpleNamespace
    with mock.patch.object(jetlink_adapter, "status", return_value=status(shown=False, reason=None)):
      self.assertFalse(jetlink_status.big_model_in_play(ChestnutState.DISCONNECTED))
      self.assertTrue(jetlink_status.big_model_in_play(ChestnutState.ACTIVE))
    with mock.patch.object(jetlink_adapter, "status", return_value=status(shown=True, reason=None)):
      self.assertTrue(jetlink_status.big_model_in_play(ChestnutState.DISCONNECTED))
    with mock.patch.object(jetlink_adapter, "status", side_effect=OSError):
      self.assertFalse(jetlink_status.big_model_in_play(ChestnutState.DISCONNECTED))
