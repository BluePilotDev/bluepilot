import time

import raylib_nb as rl
from openpilot.bluepilot.system.bluetooth import links
from openpilot.system.ui.widgets.icon_widget import IconWidget
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.lib.application import gui_app
# BluePilot: extend sunnypilot's home, which upstream's _render relies on (chestnut icons)
from openpilot.selfdrive.ui.sunnypilot.mici.layouts.home import MiciHomeLayoutSP

# BluePilot: an icon for each way a paired phone is connected to the comma right now (bluetooth/links.py), in the status
# row after the network icon, as the 3X's sidebar shows them under its fan; read once a second
LINK_ICONS = {
  links.BLUETOOTH: "../../../bluepilot/assets/offroad/icon_link_bluetooth.png",
  links.WIFI: "../../../bluepilot/assets/offroad/icon_link_wifi.png",
  links.TAILSCALE: "../../../bluepilot/assets/offroad/icon_link_tailscale.png",
}
LINK_ICON_SIZE = 40
LINK_CHECK_S = 1.0


def active_links() -> set[str]:
  """The links a paired phone is connected over now: a read of one small file in /dev/shm, none when it can't be read."""
  try:
    return {link["via"] for link in links.read()}
  except Exception:
    return set()


# BluePilot: the home title is the BluePilot wordmark, a picture (road mark, "blue" in blue, "pilot" in white)
WORDMARK_ASSET = "../../../bluepilot/assets/images/home_wordmark_mici.png"
WORDMARK_SIZE = (296, 50)  # drawn size; the file is twice that, for a sharp edge


class HomeWordmark(UnifiedLabel):
  """The wordmark in place of upstream's text title. Upstream's home places the version row and its wake animation by
  the title's font_size, so the label keeps a font size (67) that fits the picture, and draws the picture instead."""

  def __init__(self):
    super().__init__("bluepilot", font_size=67)
    self._texture = gui_app.texture(WORDMARK_ASSET, *WORDMARK_SIZE)

  def _render(self, _):
    rl.draw_texture_v(self._texture, rl.Vector2(self.rect.x + 4, self.rect.y + 29), rl.WHITE)


class BpMiciHomeLayout(MiciHomeLayoutSP):
  def __init__(self):
    super().__init__()
    self._openpilot_label = HomeWordmark()
    self._link_icons = {via: IconWidget(path, (LINK_ICON_SIZE, LINK_ICON_SIZE), opacity=0.9) for via, path in LINK_ICONS.items()}
    row = self._status_bar_layout.widgets
    for place, icon in enumerate(self._link_icons.values()):
      icon.set_visible(False)
      self._status_bar_layout.add_widget(icon)
      row.insert(2 + place, row.pop())  # after the settings and network icons
    self._links_checked = -LINK_CHECK_S

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    if now - self._links_checked >= LINK_CHECK_S:
      self._links_checked = now
      active = active_links()
      for via, icon in self._link_icons.items():
        icon.set_visible(via in active)
