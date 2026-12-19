"""Check the rendered pairing square on the comma four, independently of its instruction label."""
from unittest import mock
from uuid import UUID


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
