import time

import raylib_nb as rl
from openpilot.bluepilot.system.bluetooth import links
from openpilot.system.ui.widgets.icon_widget import IconWidget
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.lib.application import FontWeight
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


class BpMiciHomeLayout(MiciHomeLayoutSP):
  def __init__(self):
    super().__init__()
    self._openpilot_label = UnifiedLabel("bluepilot", font_size=96, text_color=rl.Color(0, 0, 255, int(255 * 0.9)), font_weight=FontWeight.AUDIOWIDE,
                                         max_width=480, wrap_text=False)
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
