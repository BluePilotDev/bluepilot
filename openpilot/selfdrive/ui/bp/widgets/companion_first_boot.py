"""The choice, download and pairing pages shown before the native walkthrough."""
from collections.abc import Callable
from contextlib import suppress
from enum import Enum, auto
import time

import raylib_nb as rl

from bluepilot.system.bluetooth import bond, first_boot, pair_code, pairing, setup
from openpilot.selfdrive.ui.bp.widgets.companion_setup import QRCode
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.button import Button, ButtonStyle
from openpilot.system.ui.widgets.label import gui_label


class Page(Enum):
  CHOICE = auto()
  DOWNLOAD = auto()
  PAIRING = auto()
  PAIRED = auto()


class CompanionFirstBootBP(Widget):
  def __init__(self, on_finish: Callable[[bool], None]):
    super().__init__()
    self._on_finish = on_finish
    self._page = Page.CHOICE
    self._scale = min(gui_app.width / 536, gui_app.height / 240)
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

    self._use_companion = self._button(tr("Use Companion"), self._show_download, primary=True)
    self._use_comma = self._button(tr("Set up on this comma"), self._finish)
    self._ios = self._button(tr("iPhone"), lambda: self._select_platform("ios"))
    self._android = self._button(tr("Android"), lambda: self._select_platform("android"))
    self._pair = self._button(tr("Pair phone"), self._start_pair, primary=True)
    self._retry = self._button(tr("Try again"), self._start_pair, primary=True)
    self._continue = self._button(tr("Continue setup"), self._finish, primary=True)

  @property
  def covers_screen(self) -> bool:
    return True

  def _button(self, title: str, callback: Callable[[], None], *, primary: bool = False) -> Button:
    button = self._child(Button(title, callback, font_size=round(18 * self._scale),
                                border_radius=round(10 * self._scale), text_padding=round(6 * self._scale),
                                button_style=ButtonStyle.PRIMARY if primary else ButtonStyle.NORMAL))
    button.set_touch_valid_callback(lambda: self.enabled)
    return button

  def _show_download(self) -> None:
    self._page = Page.DOWNLOAD
    self._select_platform(self._platform)

  def _select_platform(self, platform: str) -> None:
    if self._download_qr is not None:
      self._download_qr.hide_event()
    self._platform = platform
    self._ios.set_button_style(ButtonStyle.PRIMARY if platform == "ios" else ButtonStyle.NORMAL)
    self._android.set_button_style(ButtonStyle.PRIMARY if platform == "android" else ButtonStyle.NORMAL)
    self._download_qr = QRCode(url, size=round(194 * self._scale)) if (url := first_boot.download_url(platform)) else None

  def _vehicle_parked(self, now: float) -> bool:
    return ui_state.is_offroad() and not ui_state.ignition and first_boot.ignition_off(ui_state.sm, now)

  def _start_pair(self) -> None:
    self._page = Page.PAIRING
    self._pair_error = ""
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
    if self._pair_qr is not None:
      self._pair_qr.hide_event()
      self._pair_qr = None
    if self._restore_radio and not paired and not bond.paired():
      with suppress(OSError):
        setup.request(False, parked=True)
    self._restore_radio = False

  def _fail(self, message: str) -> None:
    self._stop_pair()
    self._pair_error = message

  def hide_event(self) -> None:
    self._stop_pair(paired=self._page == Page.PAIRED)
    if self._download_qr is not None:
      self._download_qr.hide_event()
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
          self._pair_qr = QRCode(self._grant.qr(), size=round(194 * self._scale))
      if self._grant is not None:
        self._pair_code = pair_code.display(self._grant) or ""
        if now >= self._grant.expires or self._pair_code == "locked":
          self._fail(tr("Pairing ended. Try again."))
    except OSError:
      self._fail(tr("Bluetooth pairing is unavailable."))

  def _box(self, x: int, y: int, width: int, height: int) -> rl.Rectangle:
    s = self._scale
    return rl.Rectangle(self._rect.x + (self._rect.width - 536 * s) / 2 + x * s,
                        self._rect.y + (self._rect.height - 240 * s) / 2 + y * s, width * s, height * s)

  def _text(self, text: str, x: int, y: int, width: int, height: int, size: int, *, heading: bool = False) -> None:
    gui_label(self._box(x, y, width, height), text, font_size=round(size * self._scale),
              font_weight=FontWeight.BOLD if heading else FontWeight.NORMAL, alignment=TextAlignment.LEFT,
              color=rl.WHITE if heading else rl.Color(182, 193, 209, 255))

  def _render(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle_rec(rect, rl.Color(15, 19, 27, 255))
    if self._page == Page.CHOICE:
      self._text(tr("Set up your comma"), 24, 33, 488, 48, 34, heading=True)
      self._text(tr("Choose where to start setup."), 25, 93, 485, 27, 18)
      self._use_companion.render(self._box(24, 152, 238, 59))
      self._use_comma.render(self._box(274, 152, 238, 59))
    elif self._page == Page.DOWNLOAD:
      self._text(tr("Get Companion"), 24, 13, 270, 41, 29, heading=True)
      self._ios.render(self._box(24, 62, 116, 40))
      self._android.render(self._box(146, 62, 116, 40))
      message = tr("Scan with your phone camera.") if self._download_qr else tr("Download link unavailable.")
      self._text(message, 24, 108, 270, 29, 15)
      if self._download_qr is not None:
        self._download_qr.render(self._box(304, 18, 206, 204))
      self._pair.render(self._box(24, 147, 238, 38))
      self._use_comma.render(self._box(24, 192, 238, 36))
    elif self._page == Page.PAIRING:
      self._draw_pairing()
    else:
      self._text(tr("Phone paired"), 24, 42, 488, 48, 34, heading=True)
      self._text(tr("Finish first-time setup on your comma."), 25, 103, 485, 30, 18)
      self._continue.render(self._box(24, 152, 238, 59))

  def _draw_pairing(self) -> None:
    self._text(tr("Pair your comma"), 24, 13, 275, 41, 29, heading=True)
    if self._grant is not None and self._pair_qr is not None:
      self._pair_qr.render(self._box(304, 18, 206, 188))
      self._text(tr("Scan in Companion"), 327, 207, 180, 24, 14)
      if self._supports_code:
        self._text(tr("Enter this code in Companion") if self._pair_code else tr("Select this comma in Companion"),
                   24, 64, 271, 27, 15)
        self._text(self._pair_code or f"BP-{self._grant.tag()}", 24, 97, 272, 59, 41, heading=True)
      else:
        self._text(tr("Open the QR scanner in Companion."), 24, 78, 275, 34, 15)
    else:
      self._text(self._pair_error or tr("Starting Bluetooth…"), 24, 65, 485, 36, 18)
      if self._pair_error:
        self._retry.render(self._box(24, 126, 238, 48))
    self._use_comma.render(self._box(24, 181, 258, 44))
