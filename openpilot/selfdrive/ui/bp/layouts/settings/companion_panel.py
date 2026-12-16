"""The comma 3X's Companion settings panel: the phone app's status, Bluetooth, pairing and the app's QR codes.

Left: a status card and the controls. Right: one QR card, the pairing code while a pairing window is open, otherwise
the App Store code until a phone is paired. The same panel fills the first-boot intro page (companion_setup_tici)."""
import time

import raylib_nb as rl

from bluepilot.ui.lib.colors import BPColors
from openpilot.bluepilot.system.bluetooth import bond, pairing, setup
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.bp.widgets.companion_setup import (
  QRCode, can_forget_phone, can_pair_phone, can_toggle_bluetooth, forget_phone, phone_label, request_bluetooth, start_pairing,
)
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label
from openpilot.system.ui.widgets.list_view import button_item, toggle_item
from openpilot.system.ui.widgets.scroller_tici import Scroller

POLL_INTERVAL = 0.5
GAP = 40
CARD_PAD = 40
STATUS_H = 250
CARD = rl.Color(255, 255, 255, 14)
CARD_EDGE = rl.Color(255, 255, 255, 28)
QR_MAX = 2000  # the white tile sets the code's size


def _card(rect: rl.Rectangle) -> None:
  rl.draw_rectangle_rounded(rect, 0.06, 16, CARD)
  rl.draw_rectangle_rounded_lines_ex(rect, 0.06, 16, 2, CARD_EDGE)


def _state() -> tuple[str, rl.Color]:
  """The headline and its color: paired and on, on, setting up, or off."""
  status = setup.status()
  if status == "Bluetooth is on":
    count = len(bond.listing())
    if count > 1:
      return tr("{} phones paired").format(count), BPColors.GOOD
    return (tr("Phone paired"), BPColors.GOOD) if count else (tr("Ready to pair"), BPColors.ACCENT)
  if status == "Off" or status.startswith("Off while the car is on."):
    return tr("Bluetooth off"), BPColors.DISABLED
  if status == "Starting Bluetooth":
    return tr("Setting up"), BPColors.WARNING
  return tr("Unavailable"), BPColors.DANGER


class CompanionPanel(Widget):
  def __init__(self, intro: bool = False):
    super().__init__()
    self._intro = intro
    self._last_poll = 0.0
    self._status = ""
    self._headline, self._color = "", BPColors.DISABLED
    self._grant: pairing.Grant | None = None
    self._phones: list[bond.Phone] = []
    self._pair_qr: QRCode | None = None
    self._bluetooth = toggle_item(tr("Bluetooth"), tr("Pair with the car off. Paired phones can reconnect while driving."),
                                  initial_state=setup.enabled(), callback=self._toggle)
    self._pair_phone = button_item(tr("Pair phone"), lambda: tr("New code") if self._grant else tr("Show code"),
                                   self._pair_description, callback=self._show_pairing)
    # One row for each phone the comma can keep; a row shows while a phone holds its place
    self._phone_rows = [button_item(lambda place=place: self._phone_title(place), tr("Forget"),
                                    callback=lambda place=place: self._forget(place)) for place in range(bond.MAX_PHONES)]
    for row in self._phone_rows:
      row.set_visible(False)
    self._live = toggle_item(tr("Live view while driving"),
                             tr("Allows driving data, screen mirroring and onroad settings on a paired phone. Change with the car off."),
                             initial_state=setup.live_preview_enabled(), callback=self._toggle_live)
    self._camera = toggle_item(tr("Cameras in live view"),
                               tr("Adds the cameras to the phone's live view while driving, over Wi-Fi."),
                               initial_state=setup.camera_preview_enabled(), callback=self._toggle_camera)
    self._scroller = self._child(Scroller([self._bluetooth, self._pair_phone, *self._phone_rows, self._live, self._camera],
                                          spacing=0, line_separator=True))
    self._store_qr = QRCode(url, size=QR_MAX) if (url := setup.app_url()) else None

  def _refresh(self) -> None:
    self._last_poll = time.monotonic()
    self._status = tr(setup.status())
    self._headline, self._color = _state()
    self._phones = bond.listing()
    self._bluetooth.action_item.set_state(setup.enabled())
    self._bluetooth.action_item.set_enabled(can_toggle_bluetooth())
    self._pair_phone.action_item.set_enabled(can_pair_phone())
    can_forget = can_forget_phone()
    for place, row in enumerate(self._phone_rows):
      row.set_visible(place < len(self._phones))
      row.action_item.set_enabled(can_forget)
    parked = ui_state.is_offroad()
    self._live.action_item.set_state(setup.live_preview_enabled())
    self._live.action_item.set_enabled(parked and setup.enabled())
    self._camera.action_item.set_state(setup.camera_preview_enabled())
    self._camera.action_item.set_enabled(parked and setup.live_preview_enabled())
    if self._grant is not None and pairing.active_grant() != self._grant:
      self._close_pairing()

  def _pair_description(self) -> str:
    if len(self._phones) >= bond.MAX_PHONES:
      return tr("{} phones are paired. Forget one to pair another.").format(bond.MAX_PHONES)
    return tr("Shows a one-time code to scan in the app. Up to {} phones can be paired.").format(bond.MAX_PHONES)

  def _phone_title(self, place: int) -> str:
    return phone_label(self._phones[place], place) if place < len(self._phones) else tr("Paired phone")

  def _forget(self, place: int) -> None:
    if place < len(self._phones):
      phone = self._phones[place]
      forget_phone(phone.id, phone_label(phone, place), self._refresh)

  def show_event(self) -> None:
    super().show_event()
    self._refresh()

  def _render(self, rect: rl.Rectangle) -> None:
    if time.monotonic() - self._last_poll >= POLL_INTERVAL:
      self._refresh()
    qr = self._qr_card()
    left_w = rect.width * 0.58 if qr else rect.width
    left = rl.Rectangle(rect.x, rect.y, left_w, rect.height)
    self._render_status(rl.Rectangle(left.x, left.y, left.width, STATUS_H))
    self._scroller.render(rl.Rectangle(left.x, left.y + STATUS_H + 20, left.width, left.height - STATUS_H - 20))
    if qr:
      title, caption, code = qr
      self._render_qr(rl.Rectangle(rect.x + left_w + GAP, rect.y, rect.width - left_w - GAP, rect.height), title, caption, code)

  def _render_status(self, rect: rl.Rectangle) -> None:
    _card(rect)
    x, width = rect.x + CARD_PAD, rect.width - 2 * CARD_PAD
    gui_label(rl.Rectangle(x, rect.y + 30, width, 70), tr("BluePilot Companion"), font_size=64, font_weight=FontWeight.BOLD)
    intro = tr("Drives, logs and settings on your phone.")
    gui_label(rl.Rectangle(x, rect.y + 104, width, 50), intro, font_size=40, color=BPColors.TEXT_SECONDARY)
    # Status pill: a dot and the headline, then the service's own status in grey
    font = gui_app.font(FontWeight.MEDIUM)
    text = measure_text_cached(font, self._headline, 42)
    pill = rl.Rectangle(x, rect.y + 170, text.x + 92, 60)
    rl.draw_rectangle_rounded(pill, 1.0, 16, rl.Color(self._color.r, self._color.g, self._color.b, 40))
    rl.draw_circle(int(pill.x + 34), int(pill.y + pill.height / 2), 11, self._color)
    rl.draw_text_ex(font, self._headline, rl.Vector2(pill.x + 62, pill.y + (pill.height - text.y) / 2), 42, 0, BPColors.WHITE)
    if self._status and self._status != self._headline:
      gui_label(rl.Rectangle(pill.x + pill.width + 24, pill.y, width - pill.width - 24, pill.height), self._status,
                font_size=40, color=BPColors.TEXT_SECONDARY)

  def _qr_card(self) -> tuple[str, str, QRCode] | None:
    if self._pair_qr is not None:
      return tr("Pair your phone"), tr("Scan in the BluePilot Companion app"), self._pair_qr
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

  def _toggle(self, enabled: bool) -> None:
    request_bluetooth(enabled, self._refresh)

  def _toggle_live(self, enabled: bool) -> None:
    setup.set_live_preview(enabled, ui_state.is_offroad())
    self._refresh()

  def _toggle_camera(self, enabled: bool) -> None:
    setup.set_camera_preview(enabled, ui_state.is_offroad())
    self._refresh()

  def _show_pairing(self) -> None:
    if grant := start_pairing():
      self._close_pairing()
      self._grant = grant
      self._pair_qr = QRCode(grant.qr(), size=QR_MAX)

  def _close_pairing(self) -> None:
    if self._grant is not None:
      pairing.close_window(self._grant)
      self._grant = None
    if self._pair_qr is not None:
      self._pair_qr.hide_event()
      self._pair_qr = None

  def hide_event(self) -> None:
    self._close_pairing()
    if self._store_qr is not None:
      self._store_qr.hide_event()  # the texture is made again on the next show
    if self._intro:
      from openpilot.selfdrive.ui.bp.widgets.companion_intro import mark_shown
      mark_shown()
    super().hide_event()
