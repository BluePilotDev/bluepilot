"""BluePilot MICI: JetLink settings panel — the big-model link selector and the charge-phone toggle, offroad only.

Placed as its own sub-panel until the MICI menu redesign settles where it lives."""

import time
from collections.abc import Callable

from openpilot.bluepilot import jetlink_adapter
from openpilot.selfdrive.ui.bp.lib import jetlink_settings, jetlink_status
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigParamControlBP
from openpilot.selfdrive.ui.mici.widgets.button import GreyBigButton
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller


class JetlinkLinkSelect(NavScroller):
  """Off / USB / iOS as a list, like ConnectBackendSelectMici. Choosing one stores it once and goes back, so JetLink
  never sees an in-between mode. The current value, back and anything onroad write nothing.

  `on_done` gets the button index now stored (-1: a value the list does not offer). The UI's put is asynchronous, so
  the caller shows this rather than reading the param straight back."""

  def __init__(self, on_done: Callable[[int], None]):
    super().__init__()
    self._on_done = on_done
    # a swipe down: NavWidget has already popped the list
    self.set_back_callback(lambda: on_done(jetlink_settings.selected_index(ui_state.params)))
    for index, mode in enumerate(jetlink_adapter.SELECTABLE_MODES):
      button = BigButtonBP(jetlink_settings.LINK_LABELS[mode], "")
      button.set_click_callback(lambda i=index: self._select(i))
      self._scroller.add_widget(button)

  def _select(self, index: int):
    current = jetlink_settings.selected_index(ui_state.params)
    if index != current and not jetlink_settings.write_link(ui_state.params, index, ui_state.is_offroad()):
      index = current
    gui_app.pop_widget()
    self._on_done(index)


REBOOT_TO_APPLY = "reboot to apply the new link setting"


class JetlinkStatusCard(GreyBigButton):
  """The link's state: the chip as the title and its most important line under it (the card has room for about two
  short lines, so one line that wraps, not three cut off). Not tappable.

  The link setting takes effect at boot (launch_chffrplus.sh hands the port to JetLink then), and MICI's selector has
  no description to say so, so while the stored setting differs from the one this boot started with, the line says to
  reboot."""

  def __init__(self, pending: Callable[[], bool] | None = None):
    super().__init__("jetlink", "")
    self._reader = jetlink_status.StatusReader()
    self._pending = pending
    self._pending_now = False
    self._pending_at = -float('inf')
    self._shown: tuple[str, str] | None = None

  def _update_state(self):
    super()._update_state()
    status = self._reader.get()
    # a params read: at status()'s pace, not every frame
    if self._pending is not None and (now := time.monotonic()) - self._pending_at >= jetlink_status.STATUS_PERIOD_S:
      self._pending_at = now
      self._pending_now = self._pending()
    text = f"jetlink: {jetlink_status.chip(status).lower()}"
    value = REBOOT_TO_APPLY if self._pending_now else jetlink_status.headline(status)
    if (text, value) != self._shown:
      self._shown = (text, value)
      self.set_text(text)
      self.set_value(value)


class JetlinkLayoutMici(NavScroller):
  def __init__(self, back_callback: Callable[[], None] | None = None):
    super().__init__()
    if back_callback is not None:
      self.set_back_callback(back_callback)

    self.link = BigButtonBP("big model link", "")
    self.link.set_click_callback(lambda: gui_app.push_widget(JetlinkLinkSelect(on_done=self._show_link)))
    self.link.set_enabled(lambda: ui_state.is_offroad())
    self.charge_phone = BigParamControlBP("jetlink: charge phone", jetlink_settings.CHARGE_PHONE_PARAM)
    self.charge_phone.set_enabled(lambda: ui_state.is_offroad())

    # the link setting this boot started with: the UI starts after launch_chffrplus.sh has read it
    self._boot_link = jetlink_settings.read_link(ui_state.params)
    self.status = JetlinkStatusCard(pending=lambda: jetlink_settings.read_link(ui_state.params) != self._boot_link)

    self._scroller.add_widgets([
      self.link,
      self.status,
      self.charge_phone,
    ])
    ui_state.add_offroad_transition_callback(self._update_buttons)

  def _show_link(self, index: int) -> None:
    # a value the list does not offer shows Off, and is left alone until the user picks
    self.link.set_value(jetlink_settings.LINK_LABELS[jetlink_adapter.SELECTABLE_MODES[max(index, 0)]])

  def _update_buttons(self) -> None:
    self._show_link(jetlink_settings.selected_index(ui_state.params))
    self.charge_phone.refresh()

  def show_event(self):
    super().show_event()
    self._update_buttons()
