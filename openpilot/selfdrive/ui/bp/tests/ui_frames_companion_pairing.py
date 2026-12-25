"""Companion phone rows and pairing checks for the two device layouts."""
from contextlib import contextmanager
import time
from unittest import mock
from uuid import UUID

from openpilot.selfdrive.ui.bp.tests.test_ui_frames import COMPANION_PHONE_COUNTS


def draw_first_boot_pairing(layout, draw, attempt) -> None:
  from bluepilot.system.bluetooth import bond, first_boot, pair_code, pairing, setup
  from openpilot.selfdrive.ui.bp.widgets.companion_first_boot import CompanionFirstBootBP, Page
  from openpilot.system.ui.lib.application import gui_app

  def run():
    grant = pairing.Grant(UUID(int=1), bytes(32), time.monotonic() + 120, True)
    finished = mock.Mock()
    page = CompanionFirstBootBP(finished)
    downloads = {"ios": "https://example.org/companion", "android": ""}

    def check_touch_targets(*buttons):
      if not gui_app.big_ui() and any(button.rect.height < 48 * page._scale for button in buttons):
        raise AssertionError("The four's setup controls should have at least 48 pixels of height")

    with (mock.patch.object(first_boot, "download_url", side_effect=downloads.__getitem__),
          mock.patch.object(first_boot, "refresh_parked"), mock.patch.object(first_boot, "clear_parked"),
          mock.patch.object(first_boot, "limit_until_trained"), mock.patch.object(page, "_vehicle_parked", return_value=True) as parked,
          mock.patch.object(setup, "request"), mock.patch.object(setup, "enabled", return_value=True),
          mock.patch.object(setup, "pairing_available", return_value=True), mock.patch.object(pairing, "open_window", return_value=grant) as window,
          mock.patch.object(pairing, "close_window") as close, mock.patch.object(bond, "listing", return_value=[]) as listing,
          mock.patch.object(pair_code, "display", return_value=None) as code,
          mock.patch.object(pair_code, "sodium", return_value=True) as sodium):
      gui_app.push_widget(page)
      try:
        draw(page, 1)
        check_touch_targets(page._use_companion, page._use_comma)
        window.assert_not_called()
        page._show_download()
        draw(page, 1)
        check_touch_targets(page._ios, page._android, page._pair, page._use_comma)
        if not gui_app.big_ui():
          if page._page != Page.PLATFORM or page._download_qr is not None:
            raise AssertionError("The four should offer platform selection before making a download QR")
          page._select_platform("ios")
          draw(page, 1)
          check_touch_targets(page._pair, page._back_to_platform)
          if page._page != Page.DOWNLOAD or page._download_qr is None or page._download_qr._size < 200 * page._scale:
            raise AssertionError("The four should show a full-height QR on its own download page")
          page._show_platform()
          draw(page, 1)
          if page._page != Page.PLATFORM or page._download_qr is not None:
            raise AssertionError("Back should return to the platform picker and clear the QR")
        page._select_platform("android")
        draw(page, 1)
        if page._download_qr is not None:
          raise AssertionError("An unavailable Android APK should have no QR")
        downloads["android"] = "https://example.org/companion.apk"
        page._select_platform("android")
        draw(page, 1)
        if page._download_qr is None:
          raise AssertionError("The configured Android APK should have a QR")
        window.assert_not_called()
        page._start_pair()
        draw(page, 1)
        window.assert_called_once_with(during_first_boot=True)
        check_touch_targets(page._show_qr, page._use_comma)
        if page._pair_qr is not None:
          raise AssertionError("Nearby discovery should open without a pairing QR")
        page._show_pairing_qr()
        draw(page, 1)
        check_touch_targets(page._back_to_nearby, page._use_comma)
        if page._pair_qr is None:
          raise AssertionError("The device-not-found action should show the pairing QR")
        page._hide_pairing_qr()
        code.return_value = "001234"
        page._poll_at = 0
        draw(page, 1)
        if page._pair_code != "001234" or page._pair_qr is not None:
          raise AssertionError("The nearby flow should show the requested digits without a QR")
        code.return_value = "locked"
        page._poll_at = 0
        draw(page, 1)
        if page._pair_qr is None or page._grant != grant:
          raise AssertionError("A code lockout should show the QR for the existing window")
        parked.return_value = False
        page._poll_at = 0
        draw(page, 1)
        close.assert_called_once_with(grant)
        if not page._pair_error:
          raise AssertionError("An ignition change did not stop pairing")
        parked.return_value = True
        code.return_value = None
        sodium.return_value = None
        page._start_pair()
        draw(page, 1)
        if page._pair_qr is None:
          raise AssertionError("The QR should be available when nearby pairing is unsupported")
        listing.return_value = [bond.Phone("a" * 16, "", 1.0)]
        page._poll_at = 0
        draw(page, 1)
        if page._page != Page.PAIRED:
          raise AssertionError("The device did not acknowledge the new phone")
        page._finish()
        finished.assert_called_once_with(True)

        fallback = CompanionFirstBootBP(finished)
        gui_app.push_widget(fallback)
        draw(fallback, 1)
        fallback._finish()
        finished.assert_called_with(False)
      finally:
        gui_app.pop_widgets_to(layout, instant=True)

  attempt("companion/first boot", run)


def draw_companion_pairing(family, layout, draw, attempt, snap) -> None:
  from openpilot.bluepilot.system.bluetooth import pair_code, pairing
  from openpilot.system.ui.lib.application import gui_app

  grant = pairing.Grant(UUID(int=1), bytes(32), 120)
  for state, code in (("select", None), ("digits", "001234"), ("locked", "locked")):
    def run(state=state, code=code):
      with (ready_radio([]), mock.patch.object(pairing, "active_grant", return_value=grant) as active, mock.patch.object(pairing, "close_window") as close,
            mock.patch.object(pair_code, "sodium", return_value=True), mock.patch.object(pair_code, "display", return_value=code)):
        if family == "tici":
          from openpilot.selfdrive.ui.bp.layouts.settings import companion_panel
          page = companion_panel.CompanionPanel()
          with mock.patch.object(companion_panel, "start_pairing", return_value=grant):
            page._show_pairing()
          page._refresh()
          draw(page, 3, last_frame=lambda: snap(f"pair phone {state}"))
          card = page._qr_card()
          if card is None:
            raise AssertionError("Pair phone card missing")
          title = card[0]
          active.return_value = None
          page._refresh()
          if page._grant is not None:
            raise AssertionError("Expired pairing code still visible")
          if state == "digits":
            draw(page, 3, last_frame=lambda: snap("pair phone expired"))
          expected = "Choose New code" if code == "locked" else code or f"BP-{grant.tag()}"
        else:
          from openpilot.selfdrive.ui.bp.widgets.companion_setup import PhonePairing
          page = PhonePairing(grant)
          gui_app.push_widget(page)
          try:
            draw(page, 20, last_frame=lambda: snap(f"pair phone {state}"))
            title = page._value._text
            if state == "locked":
              if page._instruction._text != "Reopen Pair phone" or len(page._instruction._text_size) != 1:
                raise AssertionError("The retry instruction must name the Pair phone card and fit on one line")
              if page._hint._text != "or scan QR":
                raise AssertionError("The QR fallback must stay visible after code lockout")
            active.return_value = None
            page._last_poll = 0
            draw(page, 1)
          finally:
            gui_app.pop_widgets_to(layout, instant=True)
          expected = code if state == "digits" else f"BP-{grant.tag()}"
        close.assert_called_with(grant)
        if title != expected:
          raise AssertionError(f"Pair phone displayed {title} instead of {expected}")
    attempt(f"companion/pairing, {state}", run)


@contextmanager
def ready_radio(phones):
  """Use the real status and pairing predicates against a parked, registered adapter."""
  from openpilot.bluepilot.system.bluetooth import bond, links, setup
  from openpilot.selfdrive.ui.ui_state import ui_state

  with (mock.patch.object(setup, "enabled", return_value=True), mock.patch.object(setup, "available", return_value=True),
        mock.patch.object(setup, "ADAPTER") as adapter, mock.patch.object(setup, "radio_ready", return_value=True),
        mock.patch.object(setup, "read", return_value=""), mock.patch.object(setup, "app_url", return_value=None),
        mock.patch.object(bond, "listing", return_value=phones), mock.patch.object(bond, "paired", return_value=bool(phones)),
        mock.patch.object(links, "read", return_value=[]), mock.patch.object(ui_state, "is_offroad", return_value=True)):
    adapter.exists.return_value = True
    if setup.status() != "Bluetooth is on" or not setup.pairing_available():
      raise AssertionError("Pairing fixture needs a ready Bluetooth adapter")
    yield


def draw_companion_phones(family, layout, draw, attempt, snap=lambda name: None) -> None:
  """The Companion page with zero to bond.MAX_PHONES phones paired: a row with its own Forget for each, named or
  numbered, and Pair phone off once the comma keeps no more."""
  import raylib_nb as rl
  from openpilot.bluepilot.system.bluetooth import bond
  from openpilot.system.ui.lib.application import gui_app

  named = [bond.Phone("a" * 16, "Sam's iPhone", 1.0), bond.Phone("b" * 16, "", 2.0), bond.Phone("c" * 16, "Pat's Pixel", 3.0)]
  for count in COMPANION_PHONE_COUNTS:
    def run(count=count):
      phones = named[:count]
      with ready_radio(phones):
        if family == "tici":
          from openpilot.selfdrive.ui.bp.layouts.settings.companion_panel import CompanionPanel
          panel = CompanionPanel()
          with mock.patch.object(rl, "draw_text_ex", wraps=rl.draw_text_ex) as text:
            draw(panel, 3, last_frame=lambda: snap(f"companion {count} phones"))
          if not count and not any(call.args[1] == "Choose Pair phone." for call in text.call_args_list):
            raise AssertionError("Missing or clipped instruction for the first phone")
          rows, pair_enabled = panel._phone_rows, panel._pair_phone.action_item.enabled
          titles = [panel._phone_title(place) for place in range(count)]
        else:
          from openpilot.selfdrive.ui.bp.widgets.companion_setup import CompanionSetup
          page = CompanionSetup()
          gui_app.push_widget(page)
          try:
            draw(page, 20)  # past the push animation
            if not count and page._pair_phone.rect.x >= page._connected.rect.x:
              raise AssertionError("Pair phone should follow Bluetooth, before the inactive connection summary")
            # The rows sit to the right of Bluetooth and Pair phone: scroll to the first phone for the picture
            row = page._phone_rows[0] if phones else page._pair_phone
            page._scroller.scroll_to(row.rect.x - page._scroller.rect.x)
            draw(page, 3, last_frame=lambda: snap(f"companion {count} phones"))
            rows, pair_enabled = page._phone_rows, page._pair_phone.enabled
            titles = [row.text for row in rows[:count]]
          finally:
            gui_app.pop_widgets_to(layout, instant=True)
        shown = [row.is_visible for row in rows]
        if shown != [place < count for place in range(bond.MAX_PHONES)]:
          raise AssertionError(f"{count} phones paired, rows shown {shown}")
        if titles != [phone.name or f"Phone {place + 1}" for place, phone in enumerate(phones)]:
          raise AssertionError(f"phone rows titled {titles}")
        if pair_enabled != (count < bond.MAX_PHONES):
          raise AssertionError(f"Pair phone enabled={pair_enabled} with {count} phones paired")
    attempt(f"companion/phones, {count}", run)


def check_pairing_qr(layout, draw):
  import raylib_nb as rl
  from openpilot.common import qrcode
  from openpilot.bluepilot.system.bluetooth import pairing
  from openpilot.selfdrive.ui.bp.widgets.companion_setup import PhonePairing
  from openpilot.system.ui.lib.application import gui_app

  grant = pairing.Grant(UUID(int=1), bytes(32), 120)
  with mock.patch.object(pairing, "active_grant", return_value=grant), mock.patch.object(pairing, "close_window"):
    page = PhonePairing(grant)
    gui_app.push_widget(page)

    def check_pixels():
      # Sample the code itself after presentation. The instruction and margins must not count.
      screen = rl.cpu.screen()[::-1, :, :3]
      rect = page._qr.rect
      scale = screen.shape[1] / gui_app.width
      size = round(min(rect.width, rect.height) * scale)
      x = round((rect.x + rect.width / 2) * scale - size / 2)
      y = round(rect.y * scale)
      code = screen[y:y + size, x:x + size]
      if not size or code.shape[:2] != (size, size) or qrcode.decode(code[:, :, 0].copy()) != grant.qr():
        raise AssertionError("The displayed pairing code could not be read back")

    try:
      draw(page, 20)
      check_pixels()
      # Texture allocation can fail after other pages have been drawn. Exercise that case even on a fresh renderer.
      page._qr.hide_event()
      with mock.patch.object(qrcode, "make_texture", return_value=mock.Mock(id=0, width=0, height=0)) as load:
        draw(page, 2)
        check_pixels()
        load.assert_called_once_with(grant.qr())
    finally:
      gui_app.pop_widgets_to(layout, instant=True)
