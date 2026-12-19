"""The comma four's home status row: an icon for each way a paired phone is connected now, as the 3X's sidebar shows."""
from typing import Any
from unittest import mock

from openpilot.common.test import OpenpilotTestCase


class TestMiciHomeLinks(OpenpilotTestCase):
  def test_an_icon_shows_for_each_link_a_phone_is_on(self):
    from openpilot.selfdrive.ui.bp.mici.layouts import home

    view = home.BpMiciHomeLayout.__new__(home.BpMiciHomeLayout)  # no window: the icons' textures aren't loaded
    view._links_checked = -home.LINK_CHECK_S
    icons: dict[str, Any] = {via: mock.Mock() for via in home.LINK_ICONS}
    view._link_icons = icons
    view._shortcut_icons = {name: mock.Mock() for name in home.SHORTCUT_ICONS}
    view._shortcut_actions = {}
    with (mock.patch.object(home.MiciHomeLayoutSP, "_update_state"), mock.patch.object(home.time, "monotonic", return_value=100.),
          mock.patch.object(home, "active_links", return_value={home.links.WIFI}) as active):
      home.BpMiciHomeLayout._update_state(view)
      for via, icon in icons.items():
        icon.set_visible.assert_called_once_with(via == home.links.WIFI)
      # read again only after a second
      home.BpMiciHomeLayout._update_state(view)
      self.assertEqual(active.call_count, 1)

  def test_no_links_file_is_no_links(self):
    from openpilot.selfdrive.ui.bp.mici.layouts import home

    with mock.patch.object(home.links, "read", side_effect=OSError):
      self.assertEqual(home.active_links(), set())
    with mock.patch.object(home.links, "read", return_value=[{"via": "bluetooth", "phone": "a"}, {"via": "tailscale", "phone": "b"}]):
      self.assertEqual(home.active_links(), {"bluetooth", "tailscale"})
