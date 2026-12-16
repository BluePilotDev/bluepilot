import time
from collections.abc import Callable

import raylib_nb as rl

from openpilot.common import qrcode
from openpilot.bluepilot.system.bluetooth import bond, pairing, setup
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigToggleBP
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog, alert_dialog
from openpilot.system.ui.widgets.label import Label
from openpilot.system.ui.widgets.nav_widget import NavWidget
from openpilot.system.ui.widgets.scroller import NavScroller


class QRCode(Widget):
  def __init__(self, url: str, size: int = 300):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, size + 30, size + 30))
    self._url = url
    self._size = size
    self._texture = None

  def _render(self, rect):
    if self._texture is None:
      self._texture = qrcode.make_texture(self._url)
    size = min(rect.height, rect.width, self._size)
    qr = rl.Rectangle(rect.x + (rect.width - size) / 2, rect.y, size, size)
    src = rl.Rectangle(0, 0, self._texture.width, self._texture.height)
    rl.draw_texture_pro(self._texture, src, qr, rl.Vector2(0, 0), 0, rl.WHITE)

  def hide_event(self):
    if self._texture is not None:
      rl.unload_texture(self._texture)
      self._texture = None


# The comma four's Bluetooth row shows setup.status() on one line: its longer statuses, shortened to fit
# (ui_frames_child.draw_companion_bluetooth checks each fits)
SHORT_STATUS = {
  "Bluetooth needs sunnypilot AGNOS": "No AGNOS radio",
  "Could not start Bluetooth service": "Radio won't start",
  "Bluetooth radio did not come up": "Radio not starting",
  "Could not start Companion Bluetooth pairing": "Companion failed",
  "Off while the car is on. Pair a phone with the car off.": "Off while car is on",
  "Off while the car is on. Turn on Live View to keep it on.": "Off while car is on",
}


def short_status(status: str) -> str:
  return SHORT_STATUS.get(status, status)


def can_toggle_bluetooth() -> bool:
  return ui_state.is_offroad() and (setup.enabled() or setup.available())


def show_notice(message: str) -> None:
  gui_app.push_widget(alert_dialog(message) if gui_app.big_ui() else BigDialog(tr("Companion"), message))


def confirm_action(message: str, action: str, slide: str, callback: Callable[[], None]) -> None:
  dialog: Widget
  if gui_app.big_ui():
    def confirm(result: DialogResult) -> None:
      if result == DialogResult.CONFIRM:
        callback()
    dialog = ConfirmDialog(message, action, tr("Cancel"), callback=confirm)
  else:
    icon = gui_app.texture("icons_mici/settings/network/new/lock.png", 64, 64)
    dialog = BigConfirmationDialog(slide, icon, confirm_callback=callback)
  gui_app.push_widget(dialog)


def request_bluetooth(enabled: bool, refresh: Callable[[], None]) -> None:
  setup.request(enabled, ui_state.is_offroad())
  refresh()


def phones_full() -> bool:
  """As many phones are paired as the comma keeps: one has to be forgotten before another pairs."""
  return len(bond.listing()) >= bond.MAX_PHONES


def can_pair_phone() -> bool:
  return ui_state.is_offroad() and setup.pairing_available() and not phones_full()


def phone_label(phone: bond.Phone, index: int) -> str:
  return phone.name or tr("Phone {}").format(index + 1)


def start_pairing() -> pairing.Grant | None:
  if can_pair_phone():
    try:
      return pairing.open_window()
    except OSError:
      show_notice(tr("Unable to open Bluetooth pairing. Try again with the car off."))
  elif phones_full():
    show_notice(tr("{} phones are paired. Forget one to pair another.").format(bond.MAX_PHONES))
  return None


def can_forget_phone() -> bool:
  return ui_state.is_offroad() and bond.paired()


def forget_phone(phone_id: str, label: str, refresh: Callable[[], None]) -> None:
  """Forgets one paired phone; the others stay paired."""
  if not can_forget_phone():
    return

  def confirm() -> None:
    if can_forget_phone():
      try:
        bond.revoke(phone_id)
      except OSError:
        show_notice(tr("Unable to forget the paired phone."))
    refresh()

  confirm_action(tr("Forget {}? It has to pair again to connect.").format(label), tr("Forget"),
                 tr("Slide to forget\n{}").format(label), confirm)


class CompanionSetup(NavScroller):
  def __init__(self, intro: bool = False):
    super().__init__()
    self._intro = intro
    self._last_poll = 0.0
    self._bluetooth = BigToggleBP(tr("Bluetooth"), toggle_callback=self._toggle)
    self._pair_phone = BigButtonBP(tr("Pair phone"))
    self._pair_phone.set_click_callback(self._show_pairing)
    # One row for each phone the comma can keep; a row shows while a phone holds its place
    self._phones: list[bond.Phone] = []
    self._phone_rows = []
    for place in range(bond.MAX_PHONES):
      row = BigButtonBP(tr("Paired phone"), tr("Forget"))
      row.set_click_callback(lambda place=place: self._forget(place))
      row.set_visible(False)
      self._phone_rows.append(row)
    self._live = BigToggleBP(tr("Live view while driving"), toggle_callback=self._toggle_live)
    self._camera = BigToggleBP(tr("Cameras in live view"), toggle_callback=self._toggle_camera)
    self._scroller.add_widgets([self._bluetooth, self._pair_phone, *self._phone_rows, self._live, self._camera])
    if (url := setup.app_url()):
      store = BigButtonBP(tr("Get the BluePilot app"), tr("Scan the App Store code"))
      store.set_enabled(False)
      self._scroller.add_widgets([store, QRCode(url)])

  def _refresh(self):
    self._phones = bond.listing()
    full = len(self._phones) >= bond.MAX_PHONES
    self._pair_phone.set_enabled(can_pair_phone())
    pair_value = tr("Forget one first") if full else tr("{} of {} paired").format(len(self._phones), bond.MAX_PHONES)
    if pair_value != self._pair_phone.value:
      self._pair_phone.set_value(pair_value)
    can_forget = can_forget_phone()
    # A greyed-out Forget says why: the comma forgets a phone only with the car off
    forget_value = tr("Forget") if can_forget else tr("Car off to forget")
    for place, row in enumerate(self._phone_rows):
      phone = self._phones[place] if place < len(self._phones) else None
      row.set_visible(phone is not None)
      if phone is None:
        continue
      row.set_enabled(can_forget)
      if forget_value != row.value:
        row.set_value(forget_value)
      if (label := phone_label(phone, place)) != row.text:
        row.set_text(label)
    self._bluetooth.set_checked(setup.enabled())
    self._bluetooth.set_value(tr(short_status(setup.status())))
    self._bluetooth.set_enabled(can_toggle_bluetooth())
    parked = ui_state.is_offroad()
    self._live.set_checked(setup.live_preview_enabled())
    self._live.set_value(tr("Read-only, change with car off"))
    self._live.set_enabled(parked and setup.enabled())
    self._camera.set_checked(setup.camera_preview_enabled())
    self._camera.set_value(tr("Needs live view") if not setup.live_preview_enabled() else tr("Over Wi-Fi"))
    self._camera.set_enabled(parked and setup.live_preview_enabled())

  def show_event(self):
    super().show_event()
    self._refresh()

  def _render(self, rect):
    now = time.monotonic()
    if now - self._last_poll >= 1:
      self._last_poll = now
      self._refresh()
    self._scroller.render(rect)

  def _toggle(self, enabled):
    request_bluetooth(enabled, self._refresh)

  def _toggle_live(self, enabled):
    setup.set_live_preview(enabled, ui_state.is_offroad())
    self._refresh()

  def _toggle_camera(self, enabled):
    setup.set_camera_preview(enabled, ui_state.is_offroad())
    self._refresh()

  def _show_pairing(self):
    if grant := start_pairing():
      gui_app.push_widget(PhonePairing(grant))

  def _forget(self, place: int):
    if place < len(self._phones):
      phone = self._phones[place]
      forget_phone(phone.id, phone_label(phone, place), self._refresh)

  def hide_event(self):
    if self._intro:
      from openpilot.selfdrive.ui.bp.widgets.companion_intro import mark_shown
      mark_shown()
    super().hide_event()


class PhonePairing(NavWidget):
  def __init__(self, grant: pairing.Grant):
    super().__init__()
    self._grant = grant
    self._last_poll = 0.0
    self._instruction = self._child(Label(tr("Scan in the BluePilot Companion app"), 42, FontWeight.MEDIUM))
    self._qr = self._child(QRCode(grant.qr()))

  def _render(self, rect):
    now = time.monotonic()
    if now - self._last_poll >= 0.5:
      self._last_poll = now
      if pairing.active_grant() != self._grant:
        gui_app.pop_widget()
        return
    margin = 24
    split = rect.width * 0.52
    self._instruction.render(rl.Rectangle(rect.x + margin, rect.y + margin, split - 2 * margin, rect.height - 2 * margin))
    self._qr.render(rl.Rectangle(rect.x + split, rect.y + margin, rect.width - split - margin, rect.height - 2 * margin))

  def hide_event(self):
    pairing.close_window(self._grant)
    super().hide_event()


def open_companion_setup():
  gui_app.push_widget(CompanionSetup())
