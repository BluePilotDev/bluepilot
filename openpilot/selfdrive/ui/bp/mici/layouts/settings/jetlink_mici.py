"""BluePilot MICI: JetLink settings panel — the big-model link selector and the charge-phone toggle, offroad only.

Placed as its own sub-panel until the MICI menu redesign settles where it lives."""

from collections.abc import Callable

from openpilot.bluepilot import jetlink_adapter
from openpilot.selfdrive.ui.bp.lib import jetlink_settings, jetlink_status, jetson_stats
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigParamControlBP
from openpilot.selfdrive.ui.mici.widgets.button import GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationCircleButton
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
    gui_app.pop_widget()
    if index != jetlink_settings.selected_index(ui_state.params) and jetlink_settings.asks_adb_off(ui_state.params, index):
      gui_app.push_widget(AdbOffConfirmPage(lambda: self._store(index, adb_off=True)))
    else:
      self._store(index)

  def _store(self, index: int, adb_off: bool = False):
    current = jetlink_settings.selected_index(ui_state.params)
    if index != current and not jetlink_settings.write_link(ui_state.params, index, ui_state.is_offroad(), adb_off):
      index = current
    self._on_done(index)


class AdbOffConfirmPage(NavScroller):
  """jetlink_settings.ADB_PROMPT, as upstream's AlphaLongConfirmPage asks: Yes is the slider, No is back."""

  def __init__(self, on_confirm: Callable[[], None]):
    super().__init__()
    self._scroller.add_widgets([
      GreyBigButton("big model link", jetlink_settings.ADB_PROMPT, gui_app.texture("icons_mici/setup/warning.png", 64, 64)),
      BigConfirmationCircleButton("turn off\nADB", gui_app.texture("icons_mici/adb_short.png", 64, 64),
                                  lambda: self.dismiss(on_confirm)),
    ])


def lock_adb(scroller, toggle) -> None:
  """Upstream's comma four ADB toggle (its developer panel's hook): locked while the link holds the USB port, with
  jetlink_settings.ADB_LOCKED on a card after it. It shows off."""
  toggle.set_enabled(lambda: ui_state.is_offroad() and not jetlink_settings.lock_adb(ui_state.params, toggle.set_checked))
  reason = GreyBigButton("adb", jetlink_settings.ADB_LOCKED)
  reason.set_visible(lambda: jetlink_settings.adb_locked(ui_state.params))
  scroller.add_widget(reason)
  items = scroller.items
  items.insert(items.index(toggle) + 1, items.pop())


class JetlinkStatusCard(GreyBigButton):
  """The link's state: the chip as the title and its most important line under it (the card has room for about two
  short lines, so one line that wraps, not three cut off). Not tappable."""

  def __init__(self):
    super().__init__("jetlink", "")
    self._reader = jetlink_status.StatusReader()
    self._shown: tuple[str, str] | None = None

  def _update_state(self):
    super()._update_state()
    status = self._reader.get()
    text = f"jetlink: {jetlink_status.chip(status).lower()}"
    value = jetlink_status.headline(status)
    if (text, value) != self._shown:
      self._shown = (text, value)
      self.set_text(text)
      self.set_value(value)


class JetsonStatsCard(GreyBigButton):
  """The Jetson's temperature and power as the title, GPU load or why there is no reading under it. Not tappable. Its
  reader asks for a parked sample only while this page is drawn."""

  def __init__(self):
    super().__init__("jetson", "")
    self._reader = jetson_stats.StatsReader()
    self._shown: tuple[str, str] | None = None

  def _update_state(self):
    super()._update_state()
    view = self._reader.get()
    text = jetson_stats.card_title(view)
    value = jetson_stats.headline(view)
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
    self.status = JetlinkStatusCard()
    self.jetson_stats = JetsonStatsCard()

    self._scroller.add_widgets([
      self.link,
      self.status,
      self.charge_phone,
      self.jetson_stats,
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
