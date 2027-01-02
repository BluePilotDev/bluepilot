"""The comma 3X's Companion settings panel: everything about the phone app in one place.

Top: a status card with three chips, for Bluetooth, the phones connected now and remote access. Left: three sections,
Phones (Bluetooth, pairing and each paired phone), While driving (live view and its cameras) and Remote access (the
comma's own Tailscale node, its sign-in, remote settings permission and sign out). Right: one card, the code being shown (a
pairing code, the Tailscale sign-in, an app download, or the App Store until a phone is paired), else who is connected now and how.
The same panel fills the first-boot intro page (companion_setup_tici), with Phones open."""
import time

import raylib_nb as rl

from bluepilot.ui.lib.colors import BPColors
from openpilot.bluepilot.system.bluetooth import bond, first_boot, pair_code, pairing, setup
from openpilot.selfdrive.ui.bp.lib import companion_status as status
from openpilot.bluepilot.system.bluetooth.bpview_metered import PARAM as METERED_WIFI
from openpilot.selfdrive.ui.bp.lib.bpview_screen import HIDE_STATUS, KEEP_SCREEN, SCREEN_OFF, WARNINGS_ONLY
from openpilot.selfdrive.ui.bp.lib.bp_icon import bp_icon
from openpilot.selfdrive.ui.bp.widgets.companion_setup import (
  QRCode, app_downloads, can_forget_phone, can_pair_phone, can_toggle_bluetooth, confirm_action, forget_phone, phone_label, request_bluetooth,
  live_permissions, place_details, request_drive_places, request_live, start_pairing,
)
from openpilot.selfdrive.ui.bp.widgets.section_header import CollapsibleSectionHeader, SectionScroller
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label
from openpilot.system.ui.widgets.list_view import button_item, toggle_item

POLL_INTERVAL = 0.5
GAP = 40
CARD_PAD = 40
STATUS_H = 250
CHIP_H = 60
CHIP_FONT = 40
CHIP_GAP = 20
CARD = rl.Color(255, 255, 255, 14)
CARD_EDGE = rl.Color(255, 255, 255, 28)
QR_MAX = 2000  # the white tile sets the code's size
LEFT_SHARE = 0.58
TONES = {status.GOOD: BPColors.GOOD, status.ACCENT: BPColors.ACCENT, status.WARNING: BPColors.WARNING,
         status.DANGER: BPColors.DANGER, status.OFF: BPColors.DISABLED}


def _card(rect: rl.Rectangle) -> None:
  rl.draw_rectangle_rounded(rect, 0.06, 16, CARD)
  rl.draw_rectangle_rounded_lines_ex(rect, 0.06, 16, 2, CARD_EDGE)


def _state() -> tuple[str, rl.Color]:
  """The Bluetooth chip: paired and on, on, setting up, or off."""
  bluetooth = setup.status()
  if bluetooth == "Bluetooth is on":
    count = len(bond.listing())
    if count > 1:
      return tr("{} phones paired").format(count), BPColors.GOOD
    return (tr("Phone paired"), BPColors.GOOD) if count else (tr("Ready to pair"), BPColors.ACCENT)
  if bluetooth == "Off" or bluetooth.startswith("Off while the car is on."):
    return tr("Bluetooth off"), BPColors.DISABLED
  if bluetooth == "Starting Bluetooth":
    return tr("Setting up"), BPColors.WARNING
  return tr("Unavailable"), BPColors.DANGER


def _chip(x: float, y: float, text: str, color: rl.Color, max_width: float) -> float:
  """A pill with a colored dot; returns its width. Text past max_width is cut with "...". The comma's fonts have no "…"
  or "·" glyph (they draw "?"), so the text on this page keeps to plain punctuation."""
  font = gui_app.font(FontWeight.MEDIUM)
  inner = max(0.0, max_width - 92)
  if measure_text_cached(font, text, CHIP_FONT).x > inner:
    while len(text) > 1 and measure_text_cached(font, text + "...", CHIP_FONT).x > inner:
      text = text[:-1]
    text += "..."
  size = measure_text_cached(font, text, CHIP_FONT)
  pill = rl.Rectangle(x, y, size.x + 92, CHIP_H)
  rl.draw_rectangle_rounded(pill, 1.0, 16, rl.Color(color.r, color.g, color.b, 40))
  rl.draw_circle(int(pill.x + 34), int(pill.y + CHIP_H / 2), 11, color)
  rl.draw_text_ex(font, text, rl.Vector2(pill.x + 62, pill.y + (CHIP_H - size.y) / 2), CHIP_FONT, 0, BPColors.WHITE)
  return pill.width


class CompanionPanel(Widget):
  def __init__(self, intro: bool = False):
    super().__init__()
    self._intro = intro
    self._last_poll = 0.0
    self._status = ""
    self._headline, self._color = "", BPColors.DISABLED
    self._grant: pairing.Grant | None = None
    self._code: str | None = None
    self._phones: list[bond.Phone] = []
    self._links: dict[str, list[str]] = {}
    self._remote_state = status.remote(ui_state.params, record={}, has_login=False)
    self._remote_blocked: tuple[str, str] | None = None  # why remote access can't be turned on now (status.remote_blocked)
    self._pair_qr: QRCode | None = None
    self._sign_in_qr: QRCode | None = None
    self._sign_in_url = ""
    self._app_qr: QRCode | None = None
    self._app_platform = ""

    # Phones
    self._bluetooth = toggle_item(tr("Bluetooth"), tr("Pair with the car off. Paired phones can reconnect while driving."),
                                  initial_state=setup.enabled(), callback=self._toggle)
    self._pair_phone = button_item(tr("Pair phone"), lambda: tr("New code") if self._grant else tr("Show code"),
                                   self._pair_description, callback=self._show_pairing)
    self._app_rows = []
    for platform, title, instruction in app_downloads():
      row = button_item(title, lambda platform=platform: tr("Hide code") if self._app_platform == platform else tr("Show code"),
                        instruction, callback=lambda platform=platform: self._show_app(platform))
      row.action_item.set_enabled(bool(first_boot.download_url(platform)))
      self._app_rows.append(row)
    # One row for each phone the comma can keep; a row shows while a phone holds its place
    self._phone_rows = [button_item(lambda place=place: self._phone_title(place), tr("Forget"),
                                    lambda place=place: self._phone_description(place),
                                    callback=lambda place=place: self._forget(place)) for place in range(bond.MAX_PHONES)]
    self._phones_header = CollapsibleSectionHeader(tr("Phones"), initially_expanded=True, icon=bp_icon("qr"))
    self._places = toggle_item(tr("Drive place names"), place_details(), initial_state=setup.drive_places_enabled(),
                               callback=lambda on: request_drive_places(on, self._refresh))
    self._phones_header.set_items([self._bluetooth, self._pair_phone, *self._app_rows, *self._phone_rows, self._places])
    for row in self._phone_rows:
      self._phones_header.set_item_visible(row, False)

    # While driving
    self._live = toggle_item(tr("Live view while driving"), live_permissions(),
                             initial_state=setup.live_preview_enabled(), callback=self._toggle_live)
    self._camera = toggle_item(tr("Cameras in live view"),
                               tr("Adds the cameras to the phone's live view while driving, over Wi-Fi."),
                               initial_state=setup.camera_preview_enabled(), callback=self._toggle_camera)
    self._driving_header = CollapsibleSectionHeader(tr("While driving"), icon=bp_icon("gauge"))
    self._driving_header.set_items([self._live, self._camera])

    # BP view: this screen while the phone shows the drive (bpview_screen.py)
    self._bpview_keep = toggle_item(tr("Keep this screen"),
                                    tr("This screen keeps its normal view while the app shows the drive, so the app is a " +
                                       "second screen. The settings below apply only with this off."),
                                    callback=lambda on: self._set_bpview(KEEP_SCREEN, on))
    self._bpview_off = toggle_item(tr("Screen off"),
                                   tr("This screen goes dark while the app shows the drive. Alerts light it. The normal view returns " +
                                      "when the app is hidden, including during picture in picture."),
                                   callback=lambda on: self._set_bpview(SCREEN_OFF, on))
    self._bpview_status = toggle_item(tr("Hide driver monitor and border"),
                                      tr("Leaves out the driver monitor icon and the status border. Driver monitoring " +
                                         "still runs, and its alerts still show."),
                                      callback=lambda on: self._set_bpview(HIDE_STATUS, on))
    self._bpview_warnings = toggle_item(tr("Warnings and critical alerts only"),
                                        tr("Leaves out info alerts, which the phone still shows. Driver monitoring " +
                                           "alerts always show here."),
                                        callback=lambda on: self._set_bpview(WARNINGS_ONLY, on))
    self._bpview_metered = toggle_item(tr("Metered Wi-Fi during BP view"),
                                       tr("While a drive has BP view streaming, the Wi-Fi this comma is on is metered: " +
                                          "video uploads and updates wait. It is put back after the drive."),
                                       callback=lambda on: self._set_bpview(METERED_WIFI, on))
    self._bpview_rows = ((self._bpview_keep, KEEP_SCREEN), (self._bpview_off, SCREEN_OFF), (self._bpview_status, HIDE_STATUS),
                         (self._bpview_warnings, WARNINGS_ONLY), (self._bpview_metered, METERED_WIFI))
    self._bpview_header = CollapsibleSectionHeader(tr("BP view"), icon=bp_icon("brightness"))
    self._bpview_header.set_items([row for row, _key in self._bpview_rows])

    # Remote access
    self._remote = toggle_item(tr("Remote access"), lambda: self._remote_blocked[1] if self._remote_blocked else self._remote_state.detail,
                               callback=self._toggle_remote)
    self._remote_sign_in = button_item(tr("Sign in to Tailscale"), lambda: tr("Hide code") if self._sign_in_qr else tr("Show code"),
                                       tr("Scan it with a phone signed in to the tailnet the comma should join."),
                                       callback=self._show_sign_in)
    permission = tr("A paired phone on your tailnet can change settings while parked. SSH, updates and repairs still require a nearby phone.")
    self._remote_settings = toggle_item(tr("Remote Settings Changes"), permission, callback=self._toggle_remote_settings)
    self._remote_sign_out = button_item(tr("Sign out of Tailscale"), tr("Sign out"),
                                        tr("Removes the comma from your tailnet. Signing in again gives it a new address."),
                                        callback=self._sign_out)
    self._remote_header = CollapsibleSectionHeader(tr("Remote access"), icon=bp_icon("connect_backend"))
    self._remote_header.set_items([self._remote, self._remote_sign_in, self._remote_settings, self._remote_sign_out])
    self._remote_header.set_item_visible(self._remote_sign_in, False)

    self._scroller = self._child(SectionScroller([
      self._phones_header, self._bluetooth, self._pair_phone, *self._app_rows, *self._phone_rows, self._places,
      self._driving_header, self._live, self._camera,
      self._bpview_header, self._bpview_keep, self._bpview_off, self._bpview_status, self._bpview_warnings,
      self._bpview_metered,
      self._remote_header, self._remote, self._remote_sign_in, self._remote_settings, self._remote_sign_out,
    ]))
    self._store_qr = QRCode(url, size=QR_MAX) if (url := setup.app_url()) else None

  def _refresh(self) -> None:
    self._last_poll = time.monotonic()
    params = ui_state.params
    parked = ui_state.is_offroad()
    radio = setup.status()
    self._status = tr(radio)
    self._headline, self._color = _state()
    self._phones = bond.listing()
    self._links = status.connected(self._phones)
    bluetooth = setup.enabled()

    # Phones
    self._bluetooth.action_item.set_state(bluetooth)
    self._places.action_item.set_state(setup.drive_places_enabled())
    self._places.action_item.set_enabled(parked)
    self._bluetooth.action_item.set_enabled(can_toggle_bluetooth())
    self._pair_phone.action_item.set_enabled(can_pair_phone())
    can_forget = can_forget_phone()
    for place, row in enumerate(self._phone_rows):
      self._phones_header.set_item_visible(row, place < len(self._phones))
      row.action_item.set_enabled(can_forget)
    connected = len(self._links)
    paired = tr("{} of {} paired").format(len(self._phones), bond.MAX_PHONES) if bluetooth else tr("Bluetooth off")
    self._phones_header.set_subtitle(f"{paired}, {tr('{} connected').format(connected)}" if connected else paired)

    # While driving
    self._live.action_item.set_state(setup.live_preview_enabled())
    self._live.action_item.set_enabled(parked and bluetooth)
    self._camera.action_item.set_state(setup.camera_preview_enabled())
    self._camera.action_item.set_enabled(parked and setup.live_preview_enabled())
    live = tr("Live view on") if setup.live_preview_enabled() else tr("Live view off")
    cameras = tr("cameras on") if setup.camera_preview_enabled() else tr("cameras off")
    effective, _ = setup.preview_status(radio, setup.live_preview_enabled(), setup.camera_preview_enabled())
    self._driving_header.set_subtitle((f"{live}, {cameras}" if setup.live_preview_enabled() else live)
                                      if radio == "Bluetooth is on" else tr("Inactive · {}").format(tr(effective)))

    # BP view
    for row, key in self._bpview_rows:
      row.action_item.set_state(params.get_bool(key))
    keep_screen = params.get_bool(KEEP_SCREEN)
    for row in (self._bpview_off, self._bpview_status, self._bpview_warnings):
      row.action_item.set_enabled(not keep_screen)
    self._bpview_header.set_subtitle(tr("Screen kept") if keep_screen else
                                     tr("Screen off") if params.get_bool(SCREEN_OFF) else tr("Screen on"))

    # Remote access
    remote = self._remote_state = status.remote(params)
    # Off and grayed: the line under the switch says why, such as "Pair a phone first."
    self._remote_blocked = None if remote.enabled else status.remote_blocked(parked, bluetooth)
    self._remote.action_item.set_state(remote.enabled)
    self._remote.action_item.set_enabled(status.can_change_remote(parked, bluetooth) or (parked and remote.enabled))
    self._remote_header.set_item_visible(self._remote_sign_in, bool(remote.sign_in_url))
    self._remote_sign_in.action_item.set_enabled(parked and bool(remote.sign_in_url))
    self._remote_settings.action_item.set_state(remote.settings)
    self._remote_settings.action_item.set_enabled(parked and (remote.enabled or remote.settings))
    self._remote_sign_out.action_item.set_enabled(status.can_sign_out(params, parked))
    self._remote_header.set_subtitle(remote.headline)
    if self._sign_in_qr is not None and (remote.sign_in_url != self._sign_in_url or not parked):
      self._close_sign_in()

    if self._grant is not None:
      if pairing.active_grant() != self._grant:
        self._close_pairing()
      else:
        self._code = pair_code.display(self._grant)

  def _pair_description(self) -> str:
    if len(self._phones) >= bond.MAX_PHONES:
      return tr("{} phones are paired. Forget one to pair another.").format(bond.MAX_PHONES)
    return tr("Choose this comma in the app or scan the QR. Up to {} phones can be paired.").format(bond.MAX_PHONES)

  def _phone_title(self, place: int) -> str:
    if place >= len(self._phones):
      return tr("Paired phone")
    label = phone_label(self._phones[place], place)
    vias = self._links.get(self._phones[place].id)
    return f"{label} ({' + '.join(vias)})" if vias else label

  def _phone_description(self, place: int) -> str:
    if place < len(self._phones) and (vias := self._links.get(self._phones[place].id)):
      return tr("Connected now over {}.").format(tr(" and ").join(vias))
    return tr("Not connected now. Forgetting it means it has to pair again to connect.")

  def _forget(self, place: int) -> None:
    if place < len(self._phones):
      phone = self._phones[place]
      forget_phone(phone.id, phone_label(phone, place), self._refresh)

  def show_event(self) -> None:
    super().show_event()
    self._phones_header.expand()  # the sections open closed, apart from Phones
    self._refresh()

  def _render(self, rect: rl.Rectangle) -> None:
    if time.monotonic() - self._last_poll >= POLL_INTERVAL:
      self._refresh()
    self._render_status(rl.Rectangle(rect.x, rect.y, rect.width, STATUS_H))
    body = rl.Rectangle(rect.x, rect.y + STATUS_H + 20, rect.width, rect.height - STATUS_H - 20)
    left_w = body.width * LEFT_SHARE
    self._scroller.render(rl.Rectangle(body.x, body.y, left_w, body.height))
    side = rl.Rectangle(body.x + left_w + GAP, body.y, body.width - left_w - GAP, body.height)
    if qr := self._qr_card():
      self._render_qr(side, *qr)
    else:
      self._render_connected(side)

  def _render_status(self, rect: rl.Rectangle) -> None:
    _card(rect)
    x, width = rect.x + CARD_PAD, rect.width - 2 * CARD_PAD
    gui_label(rl.Rectangle(x, rect.y + 30, width, 70), tr("BluePilot Companion"), font_size=64, font_weight=FontWeight.BOLD)
    intro = tr("Drives, logs and settings on your phone.")
    gui_label(rl.Rectangle(x, rect.y + 104, width, 50), intro, font_size=40, color=BPColors.TEXT_SECONDARY)
    # Chips: Bluetooth, the phones connected now, remote access
    remote = self._remote_state
    chips = [(self._headline, self._color),
             (status.connected_summary(self._phones), BPColors.GOOD if self._links else BPColors.DISABLED),
             (tr("Remote: {}").format(remote.headline), TONES[remote.tone])]
    cx, end = x, x + width
    for index, (text, color) in enumerate(chips):
      room = (end - cx - CHIP_GAP * (len(chips) - index - 1)) / (len(chips) - index)
      cx += _chip(cx, rect.y + 170, text, color, room) + CHIP_GAP

  def _qr_card(self) -> tuple[str, str, QRCode] | None:
    if self._pair_qr is not None and self._grant is not None:
      if not pair_code.sodium():
        return tr("Pair your phone"), tr("Scan in the Companion app"), self._pair_qr
      if self._code == "locked":
        return tr("Choose New code"), tr("Or scan the QR"), self._pair_qr
      if self._code:
        return self._code, tr("Enter in app or scan QR"), self._pair_qr
      return f"BP-{self._grant.tag()}", tr("Select in app or scan QR"), self._pair_qr
    if self._sign_in_qr is not None:
      return tr("Sign in to Tailscale"), tr("Scan with your phone"), self._sign_in_qr
    if self._app_qr is not None:
      _, title, instruction = next(app for app in app_downloads() if app[0] == self._app_platform)
      return title, instruction, self._app_qr
    if self._store_qr is not None and not self._phones:
      return tr("Get the app"), tr("Scan with your camera"), self._store_qr
    return None

  def _render_qr(self, rect: rl.Rectangle, title: str, caption: str, code: QRCode) -> None:
    _card(rect)
    width = rect.width - 2 * CARD_PAD
    gui_label(rl.Rectangle(rect.x + CARD_PAD, rect.y + 30, width, 64), title, font_size=52, font_weight=FontWeight.BOLD)
    gui_label(rl.Rectangle(rect.x + CARD_PAD, rect.y + 96, width, 50), caption, font_size=40, color=BPColors.TEXT_SECONDARY)
    size = min(width, rect.height - 190)
    # A white tile behind the code keeps it readable to a phone camera on the dark card
    tile = rl.Rectangle(rect.x + (rect.width - size) / 2, rect.y + 165, size, size)
    rl.draw_rectangle_rounded(tile, 0.05, 12, rl.WHITE)
    code.render(rl.Rectangle(tile.x + 18, tile.y + 18, size - 36, size - 36))

  def _render_connected(self, rect: rl.Rectangle) -> None:
    """Each paired phone, connected now or not, and where remote access stands."""
    _card(rect)
    x, width = rect.x + CARD_PAD, rect.width - 2 * CARD_PAD
    gui_label(rl.Rectangle(x, rect.y + 30, width, 64), tr("Connected now"), font_size=52, font_weight=FontWeight.BOLD)
    y = rect.y + 120
    if not self._phones:
      gui_label(rl.Rectangle(x, y, width, 52), tr("No phones paired."), font_size=40, color=BPColors.TEXT_SECONDARY)
      gui_label(rl.Rectangle(x, y + 56, width, 52), tr("Choose Pair phone."), font_size=40, color=BPColors.TEXT_SECONDARY)
    for place, phone in enumerate(self._phones):
      vias = self._links.get(phone.id)
      rl.draw_circle(int(x + 12), int(y + 32), 11, BPColors.GOOD if vias else BPColors.DISABLED)
      gui_label(rl.Rectangle(x + 40, y, width - 40, 56), phone_label(phone, place), font_size=44, font_weight=FontWeight.MEDIUM,
                elide_right=True)
      detail = " + ".join(vias) if vias else tr("Not connected")
      gui_label(rl.Rectangle(x + 40, y + 56, width - 40, 48), detail, font_size=38, color=BPColors.TEXT_SECONDARY, elide_right=True)
      y += 130
    # Remote access, at the foot of the card
    remote = self._remote_state
    foot = rl.Rectangle(x, rect.y + rect.height - CARD_PAD - 110, width, 110)
    rl.draw_line(int(foot.x), int(foot.y - 20), int(foot.x + foot.width), int(foot.y - 20), CARD_EDGE)
    rl.draw_circle(int(x + 12), int(foot.y + 32), 11, TONES[remote.tone])
    gui_label(rl.Rectangle(x + 40, foot.y, width - 40, 56), tr("Remote access"), font_size=44, font_weight=FontWeight.MEDIUM,
              elide_right=True)
    detail = remote.address if remote.state == status.tailnet.CONNECTED and remote.address else remote.headline
    gui_label(rl.Rectangle(x + 40, foot.y + 56, width - 40, 48), detail, font_size=38, color=BPColors.TEXT_SECONDARY, elide_right=True)

  def _toggle(self, enabled: bool) -> None:
    request_bluetooth(enabled, self._refresh)

  def _toggle_live(self, enabled: bool) -> None:
    request_live(enabled, self._refresh)

  def _toggle_camera(self, enabled: bool) -> None:
    setup.set_camera_preview(enabled, ui_state.is_offroad())
    self._refresh()

  def _set_bpview(self, key: str, on: bool) -> None:
    ui_state.params.put_bool(key, on)
    self._refresh()

  def _toggle_remote(self, enabled: bool) -> None:
    if ui_state.is_offroad():
      status.set_remote(ui_state.params, enabled)
    self._refresh()

  def _toggle_remote_settings(self, enabled: bool) -> None:
    if ui_state.is_offroad():
      status.set_remote_settings(ui_state.params, enabled)
    self._refresh()

  def _sign_out(self) -> None:
    if not status.can_sign_out(ui_state.params, ui_state.is_offroad()):
      return

    def confirm() -> None:
      if ui_state.is_offroad():
        status.sign_out(ui_state.params)
      self._close_sign_in()
      self._refresh()

    confirm_action(tr("Sign the comma out of Tailscale? It leaves your tailnet, and signing in again gives it a new address."),
                   tr("Sign out"), tr("Slide to sign out\nof Tailscale"), confirm)

  def _show_sign_in(self) -> None:
    if self._sign_in_qr is not None:
      self._close_sign_in()
      return
    url = self._remote_state.sign_in_url
    if url and ui_state.is_offroad():
      self._close_pairing()
      self._close_app()
      self._sign_in_url = url
      self._sign_in_qr = QRCode(url, size=QR_MAX)

  def _close_sign_in(self) -> None:
    if self._sign_in_qr is not None:
      self._sign_in_qr.hide_event()
      self._sign_in_qr = None
    self._sign_in_url = ""

  def _show_app(self, platform: str) -> None:
    shown = self._app_platform
    self._close_app()
    if shown != platform and (url := first_boot.download_url(platform)):
      self._close_pairing()
      self._close_sign_in()
      self._app_platform = platform
      self._app_qr = QRCode(url, size=QR_MAX)

  def _close_app(self) -> None:
    if self._app_qr is not None:
      self._app_qr.hide_event()
      self._app_qr = None
    self._app_platform = ""

  def _show_pairing(self) -> None:
    if grant := start_pairing():
      self._close_pairing()
      self._close_sign_in()
      self._close_app()
      self._grant = grant
      self._pair_qr = QRCode(grant.qr(), size=QR_MAX)

  def _close_pairing(self) -> None:
    if self._grant is not None:
      pairing.close_window(self._grant)
      self._grant = None
      self._code = None
    if self._pair_qr is not None:
      self._pair_qr.hide_event()
      self._pair_qr = None

  def hide_event(self) -> None:
    self._close_pairing()
    self._close_sign_in()
    self._close_app()
    if self._store_qr is not None:
      self._store_qr.hide_event()  # the texture is made again on the next show
    if self._intro:
      from openpilot.selfdrive.ui.bp.widgets.companion_intro import mark_shown
      mark_shown()
    super().hide_event()
