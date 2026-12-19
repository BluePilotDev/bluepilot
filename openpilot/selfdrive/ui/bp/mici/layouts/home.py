import time
from collections.abc import Callable

import raylib_nb as rl
from openpilot.bluepilot.system.bluetooth import links
from openpilot.selfdrive.ui.bp.lib import jetlink_status
from openpilot.selfdrive.ui.bp.lib.bp_icon import BP_ICON
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.icon_widget import IconWidget
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.lib.application import MousePos, gui_app
from openpilot.selfdrive.ui.mici.layouts.home import (AlertsPill, HOME_PADDING, WAKE_ICON_DURATION, WAKE_ICON_STAGGER,
                                                      WAKE_ICONS_START)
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


# BluePilot: the comma 3X sidebar's BluePilot, Companion and Big Model shortcuts, in the status row after the settings
# icon, with the 3X's icons. Big Model shows only while a big model is in play (jetlink_status.big_model_in_play, read
# with the links once a second). A tap on one opens its panel; a tap anywhere else opens settings, as upstream's does.
BLUEPILOT, COMPANION, BIG_MODEL = "bluepilot", "companion", "big_model"
SHORTCUT_ICONS = {
  BLUEPILOT: (BP_ICON, (56, 56)),  # the letters sit in more empty space than the other icons: drawn larger
  COMPANION: ("../../../bluepilot/assets/offroad/icon_companion.png", (44, 44)),
  BIG_MODEL: ("../../../bluepilot/assets/offroad/icon_big_model.png", (52, 52)),  # a wide, short card: drawn larger
}
SHORTCUT_HIT_PAD = 9  # a shortcut's tap area reaches this far past its icon: half the row's spacing


# BluePilot: the fan at the right end of the row, turning with the fan's speed as the 3X's sidebar fan does. A tap opens
# the fan slider (bp/mici/widgets/fan_control_mici.py). Upstream puts the alerts pill at the right end: it moves left of
# the fan.
FAN_ICON = "../../../bluepilot/assets/images/button_fan.png"
FAN_SIZE = 44
FAN_GAP = 14  # between the alerts pill and the fan
FAN_HIT_PAD = 14  # the fan's tap area reaches this far past its icon
FAN_DEG_PER_S_PER_PERCENT = 2.0  # the 3X's sidebar fan: 0.1 degree per frame per percent at 20 fps
ROW_H = 48  # upstream's status row height, at the bottom of the screen


class FanIcon(Widget):
  """The fan, turning at the speed hardwared asks for."""

  def __init__(self):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, FAN_SIZE, FAN_SIZE))
    self._texture = gui_app.texture(FAN_ICON, FAN_SIZE, FAN_SIZE)
    self._angle = 0.0

  def _render(self, rect: rl.Rectangle) -> None:
    speed = ui_state.sm["deviceState"].fanSpeedPercentDesired
    self._angle = (self._angle + speed * FAN_DEG_PER_S_PER_PERCENT * rl.get_frame_time()) % 360 if speed > 0 else 0.0
    source = rl.Rectangle(0, 0, self._texture.width, self._texture.height)
    center = rl.Rectangle(rect.x + rect.width / 2, rect.y + rect.height / 2, rect.width, rect.height)
    rl.draw_texture_pro(self._texture, source, center, rl.Vector2(rect.width / 2, rect.height / 2), self._angle,
                        rl.Color(255, 255, 255, int(255 * 0.9)))


class AlertsPillBP(AlertsPill):
  """Upstream's alerts pill, left of the fan: upstream's home places it at the row's right end."""

  def set_position(self, x: float, y: float) -> None:
    super().set_position(x - FAN_SIZE - FAN_GAP, y)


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
    row = self._status_bar_layout.widgets
    # shortcuts after the settings icon, hidden until set_shortcut_panels gives them somewhere to go
    self._shortcut_icons = {name: IconWidget(path, size, opacity=0.9) for name, (path, size) in SHORTCUT_ICONS.items()}
    self._shortcut_actions: dict[str, Callable[[], None]] = {}
    for place, icon in enumerate(self._shortcut_icons.values()):
      icon.set_visible(False)
      self._status_bar_layout.add_widget(icon)
      row.insert(1 + place, row.pop())
    self._link_icons = {via: IconWidget(path, (LINK_ICON_SIZE, LINK_ICON_SIZE), opacity=0.9) for via, path in LINK_ICONS.items()}
    for place, icon in enumerate(self._link_icons.values()):
      icon.set_visible(False)
      self._status_bar_layout.add_widget(icon)
      row.insert(2 + len(self._shortcut_icons) + place, row.pop())  # after the shortcuts and the network icon
    self._links_checked = -LINK_CHECK_S
    self._fan_icon = FanIcon()
    self._alerts_pill = AlertsPillBP()  # before main sets the callbacks, which go to the pill

  def set_shortcut_panels(self, bluepilot_panel: Widget | None) -> None:
    """The BluePilot settings panel (the four's settings layout's), which the BluePilot shortcut opens, and whose JetLink
    panel the Big Model shortcut opens; Companion opens the Companion page. None leaves the shortcuts hidden."""
    if bluepilot_panel is None:
      return
    from openpilot.selfdrive.ui.bp.widgets.companion_setup import open_companion_setup
    self._shortcut_actions = {BLUEPILOT: lambda: gui_app.push_widget(bluepilot_panel), COMPANION: open_companion_setup}
    jetlink_panel = getattr(bluepilot_panel, "jetlink_panel", None)
    if jetlink_panel is not None:
      self._shortcut_actions[BIG_MODEL] = lambda: gui_app.push_widget(jetlink_panel)
    for name in (BLUEPILOT, COMPANION):
      self._shortcut_icons[name].set_visible(True)

  def shortcut_at(self, mouse_pos: MousePos) -> str | None:
    """The shown shortcut whose icon, widened by SHORTCUT_HIT_PAD, holds this point."""
    for name, icon in self._shortcut_icons.items():
      box = icon.rect
      if (name in self._shortcut_actions and icon.is_visible and box.x - SHORTCUT_HIT_PAD <= mouse_pos.x <= box.x + box.width + SHORTCUT_HIT_PAD
          and box.y - SHORTCUT_HIT_PAD <= mouse_pos.y <= box.y + box.height + SHORTCUT_HIT_PAD):
        return name
    return None

  def fan_at(self, mouse_pos: MousePos) -> bool:
    box = self._fan_icon.rect
    return (box.x - FAN_HIT_PAD <= mouse_pos.x <= box.x + box.width + FAN_HIT_PAD
            and box.y - FAN_HIT_PAD <= mouse_pos.y <= box.y + box.height + FAN_HIT_PAD)

  def _handle_mouse_release(self, mouse_pos: MousePos):
    if self.fan_at(mouse_pos):
      from openpilot.selfdrive.ui.bp.mici.widgets.fan_control_mici import open_fan_control
      open_fan_control()
      return
    if (name := self.shortcut_at(mouse_pos)) is not None:
      self._shortcut_actions[name]()
      return
    super()._handle_mouse_release(mouse_pos)

  def _render(self, _):
    super()._render(_)
    rect = self.rect
    self._fan_icon.set_position(rect.x + rect.width - HOME_PADDING - FAN_SIZE, rect.y + rect.height - (ROW_H + FAN_SIZE) / 2)
    self._fan_icon.render()
    if self._wake_start is not None:  # fades in with the alerts pill, the last of upstream's wake animation
      place = sum(1 for w in self._status_bar_layout.widgets if w.is_visible)
      self._fade_in(self._fan_icon.rect, self._wake_progress(WAKE_ICONS_START + place * WAKE_ICON_STAGGER, WAKE_ICON_DURATION))

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    if now - self._links_checked >= LINK_CHECK_S:
      self._links_checked = now
      active = active_links()
      for via, icon in self._link_icons.items():
        icon.set_visible(via in active)
      in_play = BIG_MODEL in self._shortcut_actions and jetlink_status.big_model_in_play(ui_state.chestnut_state)
      self._shortcut_icons[BIG_MODEL].set_visible(in_play)
