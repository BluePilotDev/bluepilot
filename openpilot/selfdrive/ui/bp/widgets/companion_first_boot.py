"""The choice, download and pairing pages shown before the native walkthrough."""
from collections.abc import Callable
from contextlib import suppress
from enum import Enum, auto
import time

import raylib_nb as rl

from bluepilot.system.bluetooth import bond, first_boot, pair_code, pairing, setup
from bluepilot.ui.lib.colors import BPColors
from openpilot.selfdrive.ui.bp.widgets.companion_setup import QRCode
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.button import Button, ButtonStyle
from openpilot.system.ui.widgets.label import gui_label

WORDMARK = "../../../bluepilot/assets/images/home_wordmark_mici.png"
APPLE_ICON = "icons_mici/settings/device/apple.png"
ANDROID_ICON = "../../../bluepilot/assets/offroad/icon_android.png"  # Android mark from Simple Icons (CC0).
BACKGROUND = rl.Color(15, 19, 27, 255)


class Page(Enum):
  CHOICE = auto()
  PLATFORM = auto()
  DOWNLOAD = auto()
  PAIRING = auto()
  PAIRED = auto()


class CompanionFirstBootBP(Widget):
  def __init__(self, on_finish: Callable[[bool], None]):
    super().__init__()
    self._on_finish = on_finish
    self._page = Page.CHOICE
    self._scale = min(gui_app.width / 536, gui_app.height / 240)
    self._compact = not gui_app.big_ui()
    self._download_qr_size = 204 if self._compact else 146
    self._platform = "ios"
    self._download_qr: QRCode | None = None
    self._pair_qr: QRCode | None = None
    self._grant: pairing.Grant | None = None
    self._pair_error = ""
    self._pair_code = ""
    self._supports_code = False
    self._phone_ids: set[str] = set()
    self._restore_radio = False
    self._poll_at = 0.0
    self._radio_deadline = 0.0

    self._wordmark = gui_app.texture(WORDMARK, round(232 * self._scale), round(39 * self._scale))
    self._use_companion = self._button(tr("Use Companion app"), self._show_download)
    self._use_companion.set_button_style(ButtonStyle.TRANSPARENT_WHITE_TEXT)
    self._use_comma = self._button(tr("Set up on this comma"), self._finish)
    apple_width, apple_height = (24, 28) if self._compact else (16, 19)
    android_size = round((31 if self._compact else 22) * self._scale)
    self._apple_icon = gui_app.texture(APPLE_ICON, round(apple_width * self._scale), round(apple_height * self._scale))
    self._android_icon = gui_app.texture(ANDROID_ICON, android_size, android_size)
    self._ios = self._button("", lambda: self._select_platform("ios"))
    self._android = self._button("", lambda: self._select_platform("android"))
    self._ios.set_button_style(ButtonStyle.TRANSPARENT_WHITE_TEXT)
    self._android.set_button_style(ButtonStyle.TRANSPARENT_WHITE_TEXT)
    self._pair = self._button(tr("Pair phone"), self._start_pair)
    self._pair.set_button_style(ButtonStyle.TRANSPARENT_WHITE_TEXT)
    self._back_to_platform = self._button(tr("Back"), self._show_platform)
    self._show_qr = self._button(tr("Device not found?"), self._show_pairing_qr)
    self._back_to_nearby = self._button(tr("Back to nearby pairing"), self._hide_pairing_qr)
    self._retry = self._button(tr("Try again"), self._start_pair, primary=True)
    self._continue = self._button(tr("Continue setup"), self._finish, primary=True)

  @property
  def covers_screen(self) -> bool:
    return True

  def _button(self, title: str, callback: Callable[[], None], *, primary: bool = False) -> Button:
    button = self._child(Button(title, callback, font_size=round((22 if self._compact else 18) * self._scale),
                                border_radius=round(10 * self._scale), text_padding=round(6 * self._scale),
                                button_style=ButtonStyle.PRIMARY if primary else ButtonStyle.NORMAL))
    button.set_touch_valid_callback(lambda: self.enabled)
    return button

  def _show_download(self) -> None:
    if self._compact:
      self._show_platform()
    else:
      self._select_platform(self._platform)

  def _clear_download_qr(self) -> None:
    if self._download_qr is not None:
      self._download_qr.hide_event()
      self._download_qr = None

  def _show_platform(self) -> None:
    self._clear_download_qr()
    self._page = Page.PLATFORM

  def _select_platform(self, platform: str) -> None:
    self._clear_download_qr()
    self._platform = platform
    self._page = Page.DOWNLOAD
    size = round(self._download_qr_size * self._scale)
    self._download_qr = QRCode(url, size=size) if (url := first_boot.download_url(platform)) else None

  def _vehicle_parked(self, now: float) -> bool:
    return ui_state.is_offroad() and not ui_state.ignition and first_boot.ignition_off(ui_state.sm, now)

  def _start_pair(self) -> None:
    self._page = Page.PAIRING
    self._pair_error = ""
    self._pair_code = ""
    now = time.monotonic()
    if not self._vehicle_parked(now):
      self._fail(tr("Turn the car off to pair."))
      return
    if len(phones := bond.listing()) >= bond.MAX_PHONES:
      self._fail(tr("Forget a phone before pairing another."))
      return

    try:
      self._phone_ids = {phone.id for phone in phones}
      self._restore_radio = not setup.enabled()
      first_boot.limit_until_trained()
      setup.request(True, parked=True)
      self._radio_deadline = now + 55
      self._poll_at = 0.0
      first_boot.refresh_parked(now)
    except OSError:
      self._fail(tr("Bluetooth could not start."))

  def _stop_pair(self, *, paired: bool = False) -> None:
    with suppress(OSError):
      first_boot.clear_parked()
    if self._grant is not None:
      with suppress(OSError):
        pairing.close_window(self._grant)
      self._grant = None
    self._hide_pairing_qr()
    if self._restore_radio and not paired and not bond.paired():
      with suppress(OSError):
        setup.request(False, parked=True)
    self._restore_radio = False

  def _show_pairing_qr(self) -> None:
    if self._grant is not None and self._pair_qr is None and time.monotonic() < self._grant.expires:
      self._pair_qr = QRCode(self._grant.qr(), size=round(194 * self._scale))

  def _hide_pairing_qr(self) -> None:
    if self._pair_qr is not None:
      self._pair_qr.hide_event()
      self._pair_qr = None

  def _fail(self, message: str) -> None:
    self._stop_pair()
    self._pair_error = message

  def hide_event(self) -> None:
    self._stop_pair(paired=self._page == Page.PAIRED)
    self._clear_download_qr()
    super().hide_event()

  def _finish(self) -> None:
    if gui_app.get_active_widget() is self:
      paired = self._page == Page.PAIRED
      gui_app.pop_widget()
      self._on_finish(paired)

  def _update_state(self) -> None:
    if ui_state.started:
      self._finish()
      return
    if self._page != Page.PAIRING or self._pair_error:
      return
    now = time.monotonic()
    if now < self._poll_at:
      return
    self._poll_at = now + 0.2

    if self._grant is not None and any(phone.id not in self._phone_ids for phone in bond.listing()):
      self._page = Page.PAIRED
      self._stop_pair(paired=True)
      return
    if not self._vehicle_parked(now):
      self._fail(tr("Turn the car off to pair."))
      return

    try:
      first_boot.refresh_parked(now)
      if self._grant is None:
        if now >= self._radio_deadline:
          self._fail(tr("Bluetooth could not start."))
        elif setup.pairing_available():
          self._grant = pairing.open_window(during_first_boot=True)
          self._supports_code = pair_code.sodium() is not None
      if self._grant is not None:
        self._pair_code = pair_code.display(self._grant) or ""
        if now >= self._grant.expires:
          self._fail(tr("Pairing ended. Try again."))
        elif not self._supports_code or self._pair_code == "locked":
          self._show_pairing_qr()
    except OSError:
      self._fail(tr("Bluetooth pairing is unavailable."))

  def _box(self, x: int, y: int, width: int, height: int) -> rl.Rectangle:
    s = self._scale
    return rl.Rectangle(self._rect.x + (self._rect.width - 536 * s) / 2 + x * s,
                        self._rect.y + (self._rect.height - 240 * s) / 2 + y * s, width * s, height * s)

  def _text(self, text: str, x: int, y: int, width: int, height: int, size: int, *, heading: bool = False,
            alignment: TextAlignment = TextAlignment.LEFT) -> None:
    gui_label(self._box(x, y, width, height), text, font_size=round(size * self._scale),
              font_weight=FontWeight.BOLD if heading else FontWeight.NORMAL, alignment=alignment,
              color=rl.WHITE if heading else rl.Color(182, 193, 209, 255))

  def _render(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rec(rect, BACKGROUND)
    if self._page == Page.CHOICE:
      self._draw_welcome(rect)
    elif self._page == Page.PLATFORM:
      self._draw_platform_picker()
    elif self._page == Page.DOWNLOAD:
      self._draw_download()
    elif self._page == Page.PAIRING:
      self._draw_pairing()
    else:
      self._text(tr("Phone paired"), 24, 42, 488, 48, 42 if self._compact else 34, heading=True)
      self._text(tr("Finish first-time setup on your comma."), 25, 103, 485, 30, 21 if self._compact else 18)
      self._continue.render(self._box(24, 152, 238, 59))

  def _draw_welcome(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_gradient_v(round(rect.x), round(rect.y), round(rect.width), round(rect.height),
                                 BPColors.darker(BPColors.ACCENT, 0.21), BACKGROUND)
    if self._compact:
      self._draw_wordmark(self._box(18, 38, 243, 41))
      self._text(tr("Welcome"), 18, 90, 251, 59, 48, heading=True)
      self._text(tr("Let's get started."), 20, 155, 242, 34, 22)
      self._draw_primary(self._use_companion, self._box(278, 39, 240, 72))
      self._use_comma.render(self._box(278, 127, 240, 72))
      return

    self._draw_wordmark(self._box(152, 23, 232, 39))
    self._text(tr("Welcome"), 24, 75, 488, 45, 36, heading=True, alignment=TextAlignment.CENTER)
    self._text(tr("Let's get your comma set up."), 24, 125, 488, 27, 17, alignment=TextAlignment.CENTER)
    self._draw_primary(self._use_companion, self._box(24, 173, 238, 48))
    self._use_comma.render(self._box(274, 173, 238, 48))

  def _draw_wordmark(self, rect: rl.Rectangle) -> None:
    source = rl.Rectangle(0, 0, self._wordmark.width, self._wordmark.height)
    rl.draw_texture_pro(self._wordmark, source, rect, rl.Vector2(0, 0), 0, rl.WHITE)

  def _draw_primary(self, button: Button, rect: rl.Rectangle) -> None:
    accent = BPColors.darker(BPColors.ACCENT, 0.58 if button.is_pressed else 0.74)
    rl.draw_rectangle_rounded(rect, 0.42, 12, accent)
    button.render(rect)

  def _draw_platform(self, button: Button, rect: rl.Rectangle, icon: rl.Texture, label: str, *, selected: bool) -> None:
    fill = rl.Color(26, 47, 73, 255) if selected or button.is_pressed else rl.Color(27, 32, 43, 255)
    border = BPColors.ACCENT if selected else rl.Color(61, 72, 91, 255)
    rl.draw_rectangle_rounded(rect, 0.42, 12, fill)
    rl.draw_rectangle_rounded_lines_ex(rect, 0.42, 12, self._scale, border)
    button.render(rect)
    padding = round((18 if self._compact else 8) * self._scale)
    icon_x = rect.x + padding
    rl.draw_texture_v(icon, rl.Vector2(icon_x, rect.y + (rect.height - icon.height) / 2), rl.WHITE)
    text_x = icon_x + icon.width + round((12 if self._compact else 7) * self._scale)
    text_rect = rl.Rectangle(text_x, rect.y, rect.x + rect.width - padding - text_x, rect.height)
    gui_label(text_rect, label, font_size=round((24 if self._compact else 15) * self._scale), font_weight=FontWeight.MEDIUM, color=rl.WHITE)

  def _draw_platform_picker(self) -> None:
    self._text(tr("Get Companion"), 20, 14, 496, 50, 39, heading=True)
    self._text(tr("Choose your phone or tablet."), 20, 67, 496, 27, 19)
    self._draw_platform(self._ios, self._box(20, 104, 242, 64), self._apple_icon, tr("iPhone / iPad"), selected=False)
    self._draw_platform(self._android, self._box(274, 104, 242, 64), self._android_icon, tr("Android"), selected=False)
    self._draw_primary(self._pair, self._box(20, 180, 242, 48))
    self._use_comma.render(self._box(274, 180, 242, 48))

  def _draw_compact_download(self) -> None:
    title = tr("TestFlight") if self._platform == "ios" else tr("Android APK")
    self._text(title, 20, 18, 264, 48, 35, heading=True)
    if self._download_qr is not None:
      self._text(tr("Scan with your phone camera."), 20, 70, 267, 32, 18)
      self._download_qr.render(self._box(298, 18, 218, self._download_qr_size))
    else:
      self._text(tr("Not available"), 298, 92, 218, 43, 25, heading=True, alignment=TextAlignment.CENTER)
    self._draw_primary(self._pair, self._box(20, 116, 253, 54))
    self._back_to_platform.render(self._box(20, 179, 253, 48))

  def _draw_download(self) -> None:
    if self._compact:
      self._draw_compact_download()
      return

    self._draw_wordmark(self._box(24, 17, 126, 21))
    self._text(tr("Get Companion"), 24, 44, 247, 39, 29, heading=True)
    self._draw_platform(self._ios, self._box(24, 90, 134, 43), self._apple_icon, tr("iPhone / iPad"), selected=self._platform == "ios")
    self._draw_platform(self._android, self._box(166, 90, 103, 43), self._android_icon, tr("Android"), selected=self._platform == "android")
    self._draw_primary(self._pair, self._box(24, 149, 245, 39))
    self._use_comma.render(self._box(24, 195, 245, 30))

    card = self._box(288, 15, 224, 210)
    rl.draw_rectangle_rounded(card, 0.17, 12, rl.Color(25, 32, 44, 255))
    rl.draw_rectangle_rounded_lines_ex(card, 0.17, 12, self._scale, rl.Color(51, 64, 83, 255))
    center = TextAlignment.CENTER
    title = tr("TestFlight") if self._platform == "ios" else tr("Android APK")
    self._text(title, 296, 22, 208, 28, 18, heading=True, alignment=center)
    if self._download_qr is None:
      self._text(tr("Not available"), 296, 93, 208, 43, 24, heading=True, alignment=center)
    else:
      self._download_qr.render(self._box(296, 52, 208, 146))
      hint = tr("Scan to join TestFlight") if self._platform == "ios" else tr("Scan to download APK")
      self._text(hint, 296, 198, 208, 23, 14, alignment=center)

  def _draw_pairing(self) -> None:
    action_height = 52 if self._compact else 44
    instruction_size = 19 if self._compact else 15
    self._text(tr("Pair your comma"), 24, 13, 275, 41, 34 if self._compact else 29, heading=True)
    if self._grant is None:
      self._text(self._pair_error or tr("Starting Bluetooth…"), 24, 65, 485, 36, 18)
      if self._pair_error:
        self._retry.render(self._box(24, 126, 238, 48))
    elif self._pair_qr is not None:
      if self._compact:
        self._text(tr("In Companion, choose"), 24, 65, 270, 26, instruction_size)
        self._text(tr("Scan pairing QR."), 24, 91, 270, 26, instruction_size)
      else:
        self._text(tr("Choose Scan pairing QR in Companion."), 24, 68, 277, 29, instruction_size)
      self._pair_qr.render(self._box(304, 18, 206, 188))
      self._text(tr("Pairing QR"), 304, 207, 206, 24, 16 if self._compact else 14, alignment=TextAlignment.CENTER)
      if self._supports_code and self._pair_code != "locked":
        self._back_to_nearby.render(self._box(24, 126, 258, action_height))
    else:
      if self._pair_code:
        instruction = tr("Enter the code in Companion.") if self._compact else tr("Enter the six digits in Companion.")
        self._text(instruction, 24, 68, 277, 29, instruction_size)
      else:
        instruction = tr("In Companion, choose") if self._compact else tr("Open the Companion app and choose")
        self._text(instruction, 24, 65, 277, 22, instruction_size)
        self._text(tr("Pair nearby Comma."), 24, 90 if self._compact else 87, 277, 22, instruction_size)
      code_x, code_width = (282, 237) if self._compact else (295, 217)
      self._text(tr("Pairing code") if self._pair_code else tr("Bluetooth name"), code_x, 57, code_width, 27,
                 18 if self._compact else 16, alignment=TextAlignment.CENTER)
      self._text(self._pair_code or f"BP-{self._grant.tag()}", code_x, 87, code_width, 57,
                 49 if self._compact else 37, heading=True, alignment=TextAlignment.CENTER)
      self._show_qr.render(self._box(24, 126, 258, action_height))
    self._use_comma.render(self._box(24, 181, 258, action_height))
