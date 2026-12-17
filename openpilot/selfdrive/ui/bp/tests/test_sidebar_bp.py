"""The 3X sidebar's chestnut status icon (no window: textures stubbed, child widgets and drawing mocked)."""
import math
import unittest
from unittest import mock

import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.application import gui_app

RECT = rl.Rectangle(0, 0, 460, 1080)  # BPConstants.SIDEBAR_WIDTH x the 3X height
CHILDREN = ("_network_card", "_cpu_card", "_gpu_card", "_memory_card", "_vehicle_card", "_connect_card", "_sunnylink_card",
            "_fan_widget", "_settings_btn", "_flag_btn", "_info_btn", "_debug_btn")


class TestSidebarChestnut(OpenpilotTestCase):
  def setUp(self):
    from openpilot.selfdrive.ui.ui_state import ui_state  # inside the test's params prefix: building it writes params
    self.ui_state = ui_state
    self.textures: dict[str, rl.Texture] = {}

    def texture(path, width=0, height=0, *args, **kwargs):
      return self.textures.setdefault(path, rl.Texture(0, width, height, 1, 7))

    for patch in (mock.patch.object(gui_app, "texture", side_effect=texture),
                  mock.patch.object(gui_app, "font", return_value=rl.Font())):
      patch.start()
      self.addCleanup(patch.stop)

  def _frame(self, state, started=False, time=0.0):
    """One sidebar frame; returns (chestnut draws as (icon path, position, scale, alpha), each child's render rect)."""
    from bluepilot.ui.widgets.sidebar import SidebarBP
    sidebar = SidebarBP()
    for name in CHILDREN:
      setattr(sidebar, name, mock.Mock())
    with (mock.patch.object(self.ui_state, "chestnut_state", state), mock.patch.object(self.ui_state, "started", started),
          mock.patch.object(rl, "get_time", return_value=time), mock.patch.object(rl, "draw_rectangle_rec"),
          mock.patch.object(rl, "draw_line"), mock.patch.object(rl, "draw_texture_ex") as draw):
      sidebar._render(RECT)
    paths = {id(tex): path for path, tex in self.textures.items() if "chestnut" in path}
    chestnut = [(paths[id(c.args[0])], c.args[1], c.args[3], c.args[4].a) for c in draw.call_args_list if id(c.args[0]) in paths]
    rects = {name: tuple((r.x, r.y, r.width, r.height) for (r,), _ in getattr(sidebar, name).render.call_args_list) for name in CHILDREN}
    return chestnut, rects

  def test_icon_for_each_connected_state(self):
    from openpilot.selfdrive.ui.ui_state import ChestnutState
    for state, icon in ((ChestnutState.READY, "icons_mici/chestnut_green.png"), (ChestnutState.ACTIVE, "icons_mici/chestnut_green.png"),
                        (ChestnutState.UNCOMPILED, "icons_mici/chestnut_orange.png"), (ChestnutState.FAILED, "icons_mici/chestnut_orange.png"),
                        (ChestnutState.LOADING, "icons_mici/chestnut.png")):
      with self.subTest(state=state):
        (drawn,), _ = self._frame(state, time=math.pi / 6)  # LOADING pulses: full opacity at this time
        self.assertEqual((drawn[0], drawn[3]), (icon, 255))

  def test_loading_pulses(self):
    from openpilot.selfdrive.ui.ui_state import ChestnutState
    (drawn,), _ = self._frame(ChestnutState.LOADING, time=0.0)
    self.assertEqual(drawn[3], int(255 * 0.35))  # sunnypilot's dimmest point of the pulse

  def test_icon_sits_in_the_button_column_above_the_buttons(self):
    from openpilot.selfdrive.ui.ui_state import ChestnutState
    for started, slot_y in ((False, 715), (True, 475)):  # next 100 px slot above info (offroad) or debug (onroad)
      with self.subTest(started=started):
        ((_, pos, scale, _),), _ = self._frame(ChestnutState.READY, started=started)
        width, height = 180 * scale, 133 * scale  # sunnypilot loads it at 180 x 133
        self.assertLessEqual(width, 100)
        self.assertAlmostEqual(pos.x + width / 2, 335 + 50, places=3)  # button column: x 335, 100 px wide
        self.assertAlmostEqual(pos.y + height / 2, slot_y + 50, places=3)  # rl.Vector2 is float32

  def test_no_icon_without_a_chestnut(self):
    from openpilot.selfdrive.ui.ui_state import ChestnutState
    for started in (False, True):
      with self.subTest(started=started):
        chestnut, _ = self._frame(ChestnutState.DISCONNECTED, started=started)
        self.assertEqual(chestnut, [])

  def test_chestnut_moves_nothing_else(self):
    from openpilot.selfdrive.ui.ui_state import ChestnutState
    for started in (False, True):
      with self.subTest(started=started):
        self.assertEqual(self._frame(ChestnutState.READY, started=started)[1], self._frame(ChestnutState.DISCONNECTED, started=started)[1])


class TestSidebarLinks(OpenpilotTestCase):
  """The icons under the fan for each link a paired phone is connected over (bluetooth/links.py)."""

  def setUp(self):
    from openpilot.selfdrive.ui.ui_state import ui_state
    self.ui_state = ui_state
    self.textures: dict[str, rl.Texture] = {}

    def texture(path, width=0, height=0, *args, **kwargs):
      return self.textures.setdefault(path, rl.Texture(0, width, height, 1, 7))

    for patch in (mock.patch.object(gui_app, "texture", side_effect=texture),
                  mock.patch.object(gui_app, "font", return_value=rl.Font())):
      patch.start()
      self.addCleanup(patch.stop)

  def _sidebar(self):
    from bluepilot.ui.widgets.sidebar import SidebarBP
    sidebar = SidebarBP()
    for name in CHILDREN:
      setattr(sidebar, name, mock.Mock())
    return sidebar

  def _frame(self, sidebar, connected, started=False, now=100.0):
    """One frame with `connected` as links.read()'s answer; returns the link icons drawn as (name, x, y, size)."""
    from bluepilot.ui.widgets import sidebar as module
    from openpilot.selfdrive.ui.ui_state import ChestnutState
    with (mock.patch.object(module.links, "read", return_value=connected) as read,
          mock.patch.object(module.time, "monotonic", return_value=now),
          mock.patch.object(self.ui_state, "chestnut_state", ChestnutState.DISCONNECTED),
          mock.patch.object(self.ui_state, "started", started), mock.patch.object(rl, "draw_rectangle_rec"),
          mock.patch.object(rl, "draw_line"), mock.patch.object(rl, "draw_texture_ex") as draw):
      sidebar._render(RECT)
    names = {id(tex): path.rsplit("icon_link_", 1)[1].removesuffix(".png") for path, tex in self.textures.items() if "icon_link_" in path}
    drawn = [(names[id(c.args[0])], c.args[1].x, c.args[1].y, c.args[0].width * c.args[3]) for c in draw.call_args_list
             if id(c.args[0]) in names]
    return drawn, read.call_count

  def test_an_icon_for_each_link_in_a_fixed_order(self):
    connected = [{"phone": "b", "via": "tailscale"}, {"phone": "a", "via": "wifi"}, {"phone": "a", "via": "bluetooth"},
                 {"phone": "b", "via": "bluetooth"}]
    drawn, _ = self._frame(self._sidebar(), connected)
    self.assertEqual([name for name, *_ in drawn], ["bluetooth", "wifi", "tailscale"])
    self.assertEqual({size for *_, size in drawn}, {40})

  def test_none_without_a_phone(self):
    drawn, _ = self._frame(self._sidebar(), [])
    self.assertEqual(drawn, [])

  def test_row_sits_under_the_fan_clear_of_the_cards(self):
    for count, vias in ((1, ["wifi"]), (3, ["bluetooth", "wifi", "tailscale"])):
      with self.subTest(count=count):
        drawn, _ = self._frame(self._sidebar(), [{"phone": "a", "via": via} for via in vias])
        xs = [x for _, x, _, _ in drawn]
        fan_center = 335 + 90 / 2  # the fan: x 335, 90 px wide, at y 10
        self.assertAlmostEqual((xs[0] + xs[-1] + 40) / 2, fan_center, places=3)
        self.assertGreater(xs[0], 30 + 280)  # right of the cards (x 30, 280 wide)
        self.assertLess(xs[-1] + 40, 460)
        self.assertEqual({y for _, _, y, _ in drawn}, {10 + 135})
        self.assertLess(10 + 135 + 40, 235)  # above the highest button onroad without a big model

  def test_read_once_a_second(self):
    sidebar = self._sidebar()
    _, first = self._frame(sidebar, [{"phone": "a", "via": "wifi"}], now=100.0)
    drawn, again = self._frame(sidebar, [], now=100.5)
    self.assertEqual((first, again), (1, 0))
    self.assertEqual([name for name, *_ in drawn], ["wifi"])
    drawn, later = self._frame(sidebar, [], now=101.0)
    self.assertEqual((later, drawn), (1, []))

  def test_a_bad_read_shows_nothing(self):
    from bluepilot.ui.widgets import sidebar as module
    sidebar = self._sidebar()
    with mock.patch.object(module.links, "read", side_effect=OSError):
      self.assertEqual(sidebar._active_links(), ())

  def test_links_move_nothing_else(self):
    def rects(connected):
      sidebar = self._sidebar()
      self._frame(sidebar, connected)
      return {name: tuple((r.x, r.y, r.width, r.height) for (r,), _ in getattr(sidebar, name).render.call_args_list)
              for name in CHILDREN}
    self.assertEqual(rects([{"phone": "a", "via": "bluetooth"}]), rects([]))


class TestActiveSsid(unittest.TestCase):
  """The network card's SSID, read from `nmcli -t -f active,ssid dev wifi list` (AGNOS 20.6 has no iwgetid)."""

  def test_the_active_line(self):
    from bluepilot.ui.widgets.sidebar import active_ssid
    out = "no:Home-IoT\nno:\nyes:Home\nno:Home\n"
    self.assertEqual(active_ssid(out), "Home")

  def test_escaped_colon_and_backslash(self):
    from bluepilot.ui.widgets.sidebar import active_ssid
    self.assertEqual(active_ssid("yes:Cafe\\:5G\\\\x\n"), "Cafe:5G\\x")

  def test_none_active(self):
    from bluepilot.ui.widgets.sidebar import active_ssid
    self.assertEqual(active_ssid("no:Home\nno:Other\n"), "")
    self.assertEqual(active_ssid(""), "")


if __name__ == "__main__":
  unittest.main()
