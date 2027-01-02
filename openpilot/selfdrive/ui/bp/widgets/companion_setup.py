import time
from collections.abc import Callable

import raylib_nb as rl

from openpilot.common import qrcode
from openpilot.bluepilot.system.bluetooth import bond, first_boot, pair_code, pairing, setup
from openpilot.bluepilot.system.bluetooth.bpview_metered import PARAM as METERED_WIFI
from openpilot.selfdrive.ui.bp.lib import companion_status as status
from openpilot.selfdrive.ui.bp.lib.bpview_screen import HIDE_STATUS, KEEP_SCREEN, SCREEN_OFF, WARNINGS_ONLY
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigParamControlBP, BigToggleBP
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog, SettingDescriptionDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.selfdrive.ui.bp.widgets.confirm_dialog_bp import ConfirmDialogBP, alert_dialog_bp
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
    self._runs: list[tuple[int, int, int]] = []
    self._side = 0

  def _prepare_fallback(self):
    # A failed texture upload returns id 0. Use the same encoder and four-module border as make_texture,
    # caching horizontal runs so a blank square never replaces a pairing or sign-in code.
    data = self._url.encode()
    version = next(v for v in range(1, 21) if len(data) + (2 if v <= 9 else 3) <= qrcode._capacity(v))
    code = qrcode._Qr(version, data)
    self._side = code.size + 8
    for y, row in enumerate(code.modules, 4):
      start = None
      for x, dark in enumerate([*row, False], 4):
        if dark and start is None:
          start = x
        elif not dark and start is not None:
          self._runs.append((start, x, y))
          start = None

  def _render(self, rect):
    if self._texture is None:
      self._texture = qrcode.make_texture(self._url)
      if not self._texture.id:
        self._prepare_fallback()
    size = min(rect.height, rect.width, self._size)
    qr = rl.Rectangle(rect.x + (rect.width - size) / 2, rect.y, size, size)
    if not self._texture.id:
      rl.draw_rectangle_rec(qr, rl.WHITE)
      step = size / self._side
      xs = [round(qr.x + i * step) for i in range(self._side + 1)]
      ys = [round(qr.y + i * step) for i in range(self._side + 1)]
      for start, end, y in self._runs:
        rl.draw_rectangle(xs[start], ys[y], xs[end] - xs[start], ys[y + 1] - ys[y], rl.BLACK)
      return
    src = rl.Rectangle(0, 0, self._texture.width, self._texture.height)
    rl.draw_texture_pro(self._texture, src, qr, rl.Vector2(0, 0), 0, rl.WHITE)

  def hide_event(self):
    if self._texture is not None:
      if self._texture.id:
        rl.unload_texture(self._texture)
      self._texture = None
      self._runs.clear()


# The comma four's Bluetooth row shows setup.status() on one line: its longer statuses, shortened to fit
# (ui_frames_child.draw_companion_bluetooth checks each fits)
SHORT_STATUS = {
  "Bluetooth is on": "Ready",
  "Starting Bluetooth": "Starting",
  "Waiting for Companion": "Service not ready",
  "Bluetooth needs sunnypilot AGNOS": "No AGNOS radio",
  "Could not start Bluetooth service": "Radio won't start",
  "Bluetooth radio did not come up": "Radio not starting",
  "Could not start Companion Bluetooth pairing": "Companion failed",
  "Off while the car is on. Pair a phone with the car off.": "Off while car is on",
}


def short_status(status: str) -> str:
  return SHORT_STATUS.get(status, status)


def app_downloads() -> list[tuple[str, str, str]]:
  """The app's download codes, the two the first-boot page shows: platform, row title and what scanning does."""
  return [("ios", tr("iPhone / iPad app"), tr("Scan to join TestFlight")),
          ("android", tr("Android app"), tr("Scan to download APK"))]


def can_toggle_bluetooth() -> bool:
  return ui_state.is_offroad() and (setup.enabled() or setup.available())


def live_permissions() -> str:
  return tr("Paired phones can read driving data and logs, mirror the screen and change allowed driving settings. " +
            "They can add bookmarks and ask the comma to join a saved phone hotspot. " +
            "Cameras need separate permission. Turning off live view also clears camera access.")


def show_notice(message: str) -> None:
  gui_app.push_widget(alert_dialog_bp(message) if gui_app.big_ui() else BigDialog(tr("Companion"), message))


def confirm_action(message: str, action: str, slide: str, callback: Callable[[], None]) -> None:
  dialog: Widget
  if gui_app.big_ui():
    def confirm(result: DialogResult) -> None:
      if result == DialogResult.CONFIRM:
        callback()
    dialog = ConfirmDialogBP(message, action, tr("Cancel"), callback=confirm)
  else:
    icon = gui_app.texture("icons_mici/settings/network/new/lock.png", 64, 64)
    dialog = BigConfirmationDialog(slide, icon, confirm_callback=callback)
  gui_app.push_widget(dialog)


def request_bluetooth(enabled: bool, refresh: Callable[[], None]) -> None:
  setup.request(enabled, ui_state.is_offroad())
  refresh()


def request_live(enabled: bool, refresh: Callable[[], None]) -> None:
  def save() -> None:
    setup.set_live_preview(enabled, ui_state.is_offroad())
    refresh()

  if not enabled and setup.camera_preview_enabled():
    refresh()
    if ui_state.is_offroad():
      confirm_action(tr("Turning off live view also clears camera access for paired phones."), tr("Turn both off"),
                     tr("Slide to turn\noff live view\nand cameras"), save)
    return
  save()


def place_details() -> str:
  return tr("While parked, the comma sends approximate drive start and end locations to OpenStreetMap Nominatim for place names. " +
            "This includes saved drives. Coordinates are rounded to 0.01 degrees. Turning this off keeps names already saved.")


def request_drive_places(enabled: bool, refresh: Callable[[], None]) -> None:
  def save() -> None:
    try:
      setup.set_drive_places(enabled, ui_state.is_offroad())
    except OSError:
      show_notice(tr("Could not save the drive place names setting."))
    refresh()

  if not enabled:
    save()
    return
  refresh()  # leave the switch off until the user agrees
  if not ui_state.is_offroad():
    return
  if gui_app.big_ui():
    confirm_action(place_details(), tr("Allow lookups"), "", save)
  else:
    # On the four the slider alone cannot fit the disclosure. Put the action after the measured text cards.
    def allow() -> None:
      gui_app.pop_widget()
      save()

    page = SettingDescriptionDialog(tr("Drive place names"), place_details())
    action = BigButtonBP(tr("Allow lookups"), tr("Drive place names"))
    action.set_click_callback(allow)
    page._scroller.add_widget(action)
    gui_app.push_widget(page)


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
    self._app_rows = []
    for platform, title, instruction in app_downloads():
      row = BigButtonBP(title, tr("show the code"))
      url = first_boot.download_url(platform)
      row.set_click_callback(lambda url=url, instruction=instruction: gui_app.push_widget(AppDownload(url, instruction)))
      row.set_enabled(bool(url))
      self._app_rows.append(row)
    # One row for each phone the comma can keep; a row shows while a phone holds its place
    self._phones: list[bond.Phone] = []
    self._phone_rows = []
    for place in range(bond.MAX_PHONES):
      row = BigButtonBP(tr("Paired phone"), tr("Forget"))
      row.set_click_callback(lambda place=place: self._forget(place))
      row.set_visible(False)
      self._phone_rows.append(row)
    self._places = BigToggleBP(tr("Drive place names"), tr("Nominatim"), toggle_callback=lambda on: request_drive_places(on, self._refresh))
    self._places.set_long_press_callback(lambda: gui_app.push_widget(SettingDescriptionDialog(self._places.text, place_details())))
    self._live = BigToggleBP(tr("Live view while driving"), tr("Hold for details"), toggle_callback=self._toggle_live)
    self._live.set_long_press_callback(lambda: gui_app.push_widget(SettingDescriptionDialog(self._live.text, live_permissions())))
    self._camera = BigToggleBP(tr("Cameras in live view"), toggle_callback=self._toggle_camera)
    # This screen keeps its normal view while BP view shows the drive on the phone (bpview_screen.py); with that off...
    self._bpview_keep = BigParamControlBP(tr("Keep screen in BP view"), KEEP_SCREEN)
    # ...it goes dark while BP view shows the drive on the phone
    self._bpview_off = BigParamControlBP(tr("Screen off in BP view"), SCREEN_OFF)
    # ...and what its "BP view is on your phone" screen leaves out (the road view's _render_on_phone)
    self._bpview_status = BigParamControlBP(tr("Hide status in BP view"), HIDE_STATUS)
    self._bpview_warnings = BigParamControlBP(tr("Warnings only in BP view"), WARNINGS_ONLY)
    # The comma's Wi-Fi is metered while a drive has BP view streaming, and put back after (bpview_metered.py)
    self._bpview_metered = BigParamControlBP(tr("Metered Wi-Fi in BP view"), METERED_WIFI)
    # Who is connected now and how: shown, not pressed
    self._connected = BigButtonBP(tr("Connected now"))
    self._connected.set_enabled(False)
    # Remote access: the comma's own Tailscale node, while parked
    self._remote_state: status.Remote | None = None
    self._remote = BigToggleBP(tr("Remote access"), toggle_callback=self._toggle_remote)
    self._sign_in = BigButtonBP(tr("Sign in to Tailscale"), tr("show the code"))
    self._sign_in.set_click_callback(self._show_sign_in)
    self._sign_in.set_visible(False)
    self._remote_settings = BigToggleBP(tr("Remote\nSettings Changes"), toggle_callback=self._toggle_remote_settings)
    self._sign_out = BigButtonBP(tr("Sign out of Tailscale"))
    self._sign_out.set_click_callback(self._confirm_sign_out)
    self._scroller.add_widgets([self._bluetooth, self._pair_phone, *self._app_rows, self._connected, *self._phone_rows,
                                self._places, self._live, self._camera,
                                self._bpview_keep, self._bpview_off, self._bpview_status, self._bpview_warnings,
                                self._bpview_metered,
                                self._remote, self._sign_in, self._remote_settings, self._sign_out])
    if (url := setup.app_url()):
      store = BigButtonBP(tr("Get the BluePilot app"), tr("Scan the App Store code"))
      store.set_enabled(False)
      self._scroller.add_widgets([store, QRCode(url)])

  def _refresh(self):
    self._phones = bond.listing()
    full = len(self._phones) >= bond.MAX_PHONES
    self._pair_phone.set_enabled(can_pair_phone())
    can_forget = can_forget_phone()
    # A greyed-out Forget says why: the comma forgets a phone only with the car off
    forget_value = tr("Forget") if can_forget else tr("Car off to forget")
    live = status.connected(self._phones)  # the links each phone is on now, named as the 3X's page names them
    for place, row in enumerate(self._phone_rows):
      phone = self._phones[place] if place < len(self._phones) else None
      row.set_visible(phone is not None)
      if phone is None:
        continue
      row.set_enabled(can_forget)
      if forget_value != row.value:
        row.set_value(forget_value)
      label = phone_label(phone, place)
      if (vias := live.get(phone.id)):
        label = f"{label} ({' + '.join(vias)})"
      if label != row.text:
        row.set_text(label)
    self._bluetooth.set_checked(setup.enabled())
    radio = setup.status()
    self._bluetooth.set_value(tr(short_status(radio)))
    self._bluetooth.set_enabled(can_toggle_bluetooth())
    parked = ui_state.is_offroad()
    self._places.set_checked(setup.drive_places_enabled())
    self._places.set_enabled(parked)
    self._live.set_checked(setup.live_preview_enabled())
    self._live.set_enabled(parked and setup.enabled())
    self._camera.set_checked(setup.camera_preview_enabled())
    live_state, camera_state = setup.preview_status(radio, setup.live_preview_enabled(), setup.camera_preview_enabled())
    hint = tr("Hold for info") if live_state == "Off" else tr("Hold")
    self._live.set_value(tr("{} / {}").format(tr(live_state), hint))
    self._camera.set_value(tr(camera_state))
    self._camera.set_enabled(parked and setup.live_preview_enabled())
    keep_screen = ui_state.params.get_bool(KEEP_SCREEN)
    self._bpview_keep.set_checked(keep_screen)
    if (keep_value := tr("App is a second screen")) != self._bpview_keep.value:
      self._bpview_keep.set_value(keep_value)
    for control in (self._bpview_off, self._bpview_status, self._bpview_warnings):
      control.set_enabled(not keep_screen)
    self._bpview_off.set_checked(ui_state.params.get_bool(SCREEN_OFF))
    if (bpview_value := tr("Alerts light it")) != self._bpview_off.value:
      self._bpview_off.set_value(bpview_value)
    self._bpview_status.set_checked(ui_state.params.get_bool(HIDE_STATUS))
    if (status_value := tr("Driver monitor and ball")) != self._bpview_status.value:
      self._bpview_status.set_value(status_value)
    self._bpview_warnings.set_checked(ui_state.params.get_bool(WARNINGS_ONLY))
    if (warnings_value := tr("Info alerts on the phone only")) != self._bpview_warnings.value:
      self._bpview_warnings.set_value(warnings_value)
    self._bpview_metered.set_checked(ui_state.params.get_bool(METERED_WIFI))
    if (metered_value := tr("Video uploads wait")) != self._bpview_metered.value:
      self._bpview_metered.set_value(metered_value)
    if (summary := status.connected_summary(self._phones).lower()) != self._connected.value:
      self._connected.set_value(summary)
    # Remote access
    remote = self._remote_state = status.remote(ui_state.params)
    self._remote.set_checked(remote.enabled)
    # Connected: the comma's tailnet address, as the 3X's page shows it
    connected_at = remote.state == status.tailnet.CONNECTED and remote.address
    # Off and grayed: why, such as "pair a phone first"
    blocked = None if remote.enabled else status.remote_blocked(parked, setup.enabled())
    self._remote.set_value(remote.address if connected_at else blocked[0] if blocked else remote.short)
    self._remote.set_enabled(status.can_change_remote(parked, setup.enabled()) or (parked and remote.enabled))
    self._sign_in.set_visible(bool(remote.sign_in_url))
    # Count only visible cards, including any saved phones and sign-in choices.
    count = sum(bool(item.is_visible) for item in self._scroller.items)
    slots = tr("Forget one first") if full else tr("{}/{} paired").format(len(self._phones), bond.MAX_PHONES)
    self._pair_phone.set_value(tr("2/{}  |  {}").format(count, slots))
    self._sign_in.set_enabled(parked and bool(remote.sign_in_url))
    self._remote_settings.set_checked(remote.settings)
    self._remote_settings.set_value(tr("allowed") if remote.settings else tr("read only"))
    self._remote_settings.set_enabled(parked and (remote.enabled or remote.settings))
    can_sign_out = status.can_sign_out(ui_state.params, parked)
    self._sign_out.set_enabled(can_sign_out)
    sign_out_value = tr("leave your tailnet") if can_sign_out else tr("not signed in") if parked else tr("car off to sign out")
    if sign_out_value != self._sign_out.value:
      self._sign_out.set_value(sign_out_value)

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
    request_live(enabled, self._refresh)

  def _toggle_camera(self, enabled):
    setup.set_camera_preview(enabled, ui_state.is_offroad())
    self._refresh()

  def _toggle_remote(self, enabled):
    if ui_state.is_offroad():
      status.set_remote(ui_state.params, enabled)
    self._refresh()

  def _toggle_remote_settings(self, enabled):
    if ui_state.is_offroad():
      status.set_remote_settings(ui_state.params, enabled)
    self._refresh()

  def _confirm_sign_out(self):
    if not status.can_sign_out(ui_state.params, ui_state.is_offroad()):
      return

    def confirm() -> None:
      if ui_state.is_offroad():
        status.sign_out(ui_state.params)
      self._refresh()

    confirm_action(tr("Sign the comma out of Tailscale? It leaves your tailnet, and signing in again gives it a new address."),
                   tr("Sign out"), tr("Slide to sign out\nof Tailscale"), confirm)

  def _show_sign_in(self):
    if self._remote_state is not None and self._remote_state.sign_in_url and ui_state.is_offroad():
      gui_app.push_widget(TailscaleSignIn(self._remote_state.sign_in_url))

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
    self._instruction = self._child(Label("", 31, FontWeight.MEDIUM))
    self._value = self._child(Label("", 48, FontWeight.BOLD))
    self._hint = self._child(Label("", 28, FontWeight.MEDIUM))
    self._qr = self._child(QRCode(grant.qr()))

  def _render(self, rect):
    now = time.monotonic()
    if now - self._last_poll >= 0.5:
      self._last_poll = now
      if pairing.active_grant() != self._grant:
        gui_app.pop_widget()
        return
      code = pair_code.display(self._grant)
      self._instruction.set_font_size(28 if code == "locked" else 31)
      self._instruction.set_text(tr("Enter in app") if code else tr("Select in app"))
      self._value.set_text(code if code and code != "locked" else f"BP-{self._grant.tag()}")
      self._hint.set_text(tr("or scan QR"))
      if code == "locked":
        self._instruction.set_text(tr("Reopen Pair phone"))
      elif not pair_code.sodium():
        self._instruction.set_text(tr("Scan QR in app"))
        self._value.set_text("")
        self._hint.set_text("")
    margin = 24
    split = rect.width * 0.52
    mid = rect.y + rect.height / 2
    self._instruction.render(rl.Rectangle(rect.x + 8, mid - 83, split - 16, 46))
    self._value.render(rl.Rectangle(rect.x + 8, mid - 37, split - 16, 74))
    self._hint.render(rl.Rectangle(rect.x + 8, mid + 37, split - 16, 46))
    self._qr.render(rl.Rectangle(rect.x + split, rect.y + margin, rect.width - split - margin, rect.height - 2 * margin))

  def hide_event(self):
    pairing.close_window(self._grant)
    super().hide_event()


class TailscaleSignIn(NavWidget):
  """The Tailscale sign-in code, until the node is past signing in or the car starts."""

  def __init__(self, url: str):
    super().__init__()
    self._url = url
    self._last_poll = 0.0
    self._instruction = self._child(Label(tr("Scan with a phone signed in to your tailnet"), 42, FontWeight.MEDIUM))
    self._qr = self._child(QRCode(url))

  def _render(self, rect):
    now = time.monotonic()
    if now - self._last_poll >= 0.5:
      self._last_poll = now
      if not ui_state.is_offroad() or status.remote(ui_state.params).sign_in_url != self._url:
        gui_app.pop_widget()
        return
    margin = 24
    split = rect.width * 0.52
    self._instruction.render(rl.Rectangle(rect.x + margin, rect.y + margin, split - 2 * margin, rect.height - 2 * margin))
    self._qr.render(rl.Rectangle(rect.x + split, rect.y + margin, rect.width - split - margin, rect.height - 2 * margin))


class AppDownload(NavWidget):
  """A download code for the Companion app, to scan with the phone's camera."""

  def __init__(self, url: str, instruction: str):
    super().__init__()
    self._instruction = self._child(Label(instruction, 42, FontWeight.MEDIUM))
    self._qr = self._child(QRCode(url))

  def _render(self, rect):
    margin = 24
    split = rect.width * 0.52
    self._instruction.render(rl.Rectangle(rect.x + margin, rect.y + margin, split - 2 * margin, rect.height - 2 * margin))
    # a narrower margin than the text's: the Android link makes a dense code
    self._qr.render(rl.Rectangle(rect.x + split, rect.y + 18, rect.width - split - margin, rect.height - 36))


def open_companion_setup():
  gui_app.push_widget(CompanionSetup())
