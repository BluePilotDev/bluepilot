"""
BluePilot: the Remote Support settings panel (comma 3X). Starts and ends a remote support session and shows its link,
who it joined and the time left. The session itself is bluepilot/system/remote_support; this panel only sets
BPRemoteSupport and draws the session's record.
"""
import time

import pyray as rl

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common import qrcode
from openpilot.bluepilot.system.remote_support import session as rs
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget, DialogResult
from openpilot.system.ui.widgets.button import Button, ButtonStyle
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.widgets.label import gui_label

PADDING = 50
QR_SIZE = 440
BUTTON_W, BUTTON_H = 560, 150
REFRESH_S = 0.5

WHITE = rl.Color(255, 255, 255, 255)
LIGHT_GRAY = rl.Color(190, 190, 190, 255)
GRAY = rl.Color(140, 140, 140, 255)
BLUE = rl.Color(33, 150, 243, 255)
GREEN = rl.Color(76, 175, 80, 255)
AMBER = rl.Color(255, 193, 7, 255)
RED = rl.Color(229, 115, 115, 255)

END_REASONS = {
  'user': lambda: tr("You ended the last session."),
  'drive': lambda: tr("The last session ended when the car started driving."),
  'time': lambda: tr("The last session ended after 8 hours."),
  'stopped': lambda: tr("The last session ended when BluePilot stopped."),
}


def draw_wrapped(x: float, y: float, width: float, text: str, size: int, color: rl.Color,
                 weight: FontWeight = FontWeight.NORMAL, line_gap: float = 1.25) -> float:
  """Draw text wrapped to `width` from (x, y); returns the y below it."""
  font = gui_app.font(weight)
  for line in wrap_text(font, text, size, int(width)):
    gui_label(rl.Rectangle(x, y, width, size * line_gap), line, size, color, weight, elide_right=False)
    y += size * line_gap
  return y


class RemoteSupportPanel(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._requested = False
    self._record: dict = {}
    self._last_read = 0.0
    self._qr_texture: rl.Texture | None = None
    self._qr_url = ''
    self._start_button = Button(lambda: tr("Start Remote Support"), self._confirm_start, button_style=ButtonStyle.PRIMARY)
    self._end_button = Button(lambda: tr("End Session"), self._end, button_style=ButtonStyle.DANGER)

  # ---- state ----

  def _refresh(self, force: bool = False) -> None:
    now = time.monotonic()
    if not force and now - self._last_read < REFRESH_S:
      return
    self._last_read = now
    self._requested = self._params.get_bool(rs.PARAM)
    self._record = rs.read_record()

  def _state(self) -> str:
    """What to draw: 'onroad', 'idle', or a session state. An active record without the request is a session that
    is ending or whose process died: it is over as far as the user is concerned."""
    if ui_state.started:
      return 'onroad'
    state = self._record.get('state')
    if self._requested:
      if rs.is_stale(self._record):
        return 'stalled'
      return state if state in rs.ACTIVE_STATES else rs.STARTING
    return 'idle'

  def _confirm_start(self) -> None:
    title = tr("Start remote support?")
    if rs.REPORT_DSN:
      body = tr("This sends a login link and this device's ID to BluePilot support. The developer who approves it " +
                "can log in to this device with full access until the session ends.")
    else:
      body = tr("You will get a link to send to the developer helping you. Whoever approves it can log in to this " +
                "device with full access until the session ends.")
    text = f"<h1>{title}</h1><p>{body}</p>"
    gui_app.push_widget(ConfirmDialog(text, tr("Start"), rich=True, callback=self._on_start_confirmed))

  def _on_start_confirmed(self, result: DialogResult) -> None:
    if result != DialogResult.CONFIRM or ui_state.started:
      return
    try:
      rs.record_path().unlink(missing_ok=True)
    except OSError:
      pass
    self._params.put_bool(rs.PARAM, True)
    cloudlog.info('bp_remote_support: started by the user')
    self._refresh(force=True)

  def _end(self) -> None:
    self._params.put_bool(rs.PARAM, False)
    cloudlog.info('bp_remote_support: ended by the user')
    self._refresh(force=True)

  def _qr(self, url: str) -> "rl.Texture | None":  # quoted: pyray's Texture is a function, not a type
    if url != self._qr_url:
      self._free_qr()
      self._qr_url = url
      try:
        self._qr_texture = qrcode.make_texture(url) if url else None
      except Exception:
        cloudlog.exception('bp_remote_support: QR code failed')
        self._qr_texture = None
    return self._qr_texture

  def _free_qr(self) -> None:
    if self._qr_texture is not None and self._qr_texture.id != 0:
      rl.unload_texture(self._qr_texture)
    self._qr_texture = None

  def show_event(self):
    super().show_event()
    self._refresh(force=True)

  def __del__(self):
    self._free_qr()

  # ---- drawing ----

  def _button(self, button: Button, x: float, y: float) -> float:
    button.render(rl.Rectangle(x, y, BUTTON_W, BUTTON_H))
    return y + BUTTON_H

  def _render(self, rect: rl.Rectangle):
    self._refresh()
    x, w = rect.x + PADDING, rect.width - 2 * PADDING
    y = rect.y + 40

    gui_label(rl.Rectangle(x, y, w, 70), tr("Remote Support"), 64, WHITE, FontWeight.BOLD)
    y += 95
    y = draw_wrapped(x, y, w, tr("Lets a BluePilot developer log in to this device to help you, for example to read a " +
                                 "vehicle module or collect logs. It ends when you tap End, drive, restart, or after " +
                                 "8 hours."), 40, LIGHT_GRAY)
    y += 40

    state = self._state()
    if state == 'onroad':
      draw_wrapped(x, y, w, tr("Available while parked."), 46, AMBER, FontWeight.MEDIUM)
    elif state == 'idle':
      self._render_idle(x, y, w)
    elif state == rs.WAITING and self._record.get('auth_url'):
      self._render_waiting(rect, x, y, w)
    elif state == rs.CONNECTED:
      self._render_connected(x, y, w)
    elif state == 'stalled':
      y = draw_wrapped(x, y, w, tr("The session stopped unexpectedly. Tap End, then start a new one."), 42, RED) + 40
      self._button(self._end_button, x, y)
    else:
      if state == rs.PREPARING:
        text = tr("Getting Tailscale ready... {percent}%").format(percent=int(100 * (self._record.get('progress') or 0)))
      else:
        text = tr("Starting...")
      y = draw_wrapped(x, y, w, text, 46, WHITE, FontWeight.MEDIUM) + 40
      self._button(self._end_button, x, y)

  def _render_idle(self, x: float, y: float, w: float) -> None:
    last = self._record.get('state')
    if last == rs.ERROR:
      y = draw_wrapped(x, y, w, tr("The last session failed: {error}").format(error=self._record.get('error', '')), 40, RED)
      y += 30
    elif last == rs.ENDED and self._record.get('reason') in END_REASONS:
      y = draw_wrapped(x, y, w, END_REASONS[self._record['reason']](), 40, GRAY) + 30
    elif rs.is_stale(self._record):
      # the process died before it could write how the session ended (the stalled screen, then End); a fresh active
      # record here is a normal End still tearing down, which writes its reason within a few seconds
      y = draw_wrapped(x, y, w, tr("The last session stopped unexpectedly."), 40, GRAY) + 30
    self._button(self._start_button, x, y)

  def _render_waiting(self, rect: rl.Rectangle, x: float, y: float, w: float) -> None:
    report = self._record.get('report')
    remaining = rs.format_remaining(rs.remaining_s(self._record))
    if report in (rs.REPORT_SENDING, rs.REPORT_SENT):
      # the link went (or is going) straight to BluePilot support: nothing for the user to pass on
      if report == rs.REPORT_SENDING:
        text = tr("Sending the login link to BluePilot support...")
      else:
        text = tr("The login link was sent to BluePilot support. Waiting for a developer to approve it.")
      y = draw_wrapped(x, y, w, text, 46, WHITE, FontWeight.MEDIUM) + 30
      y = draw_wrapped(x, y, w, tr("If they ask, this device is {name}.").format(name=self._record.get('hostname', '')),
                       40, LIGHT_GRAY) + 20
      y = draw_wrapped(x, y, w, tr("Ends in {time}.").format(time=remaining), 40, GRAY) + 40
      self._button(self._end_button, x, y)
      return

    url = self._record['auth_url']
    texture = self._qr(url)
    if texture is not None:
      src = rl.Rectangle(0, 0, texture.width, texture.height)
      rl.draw_texture_pro(texture, src, rl.Rectangle(x, y, QR_SIZE, QR_SIZE), rl.Vector2(0, 0), 0, rl.WHITE)
    tx, tw = x + QR_SIZE + 50, w - QR_SIZE - 50
    ty = y
    if report == rs.REPORT_FAILED:
      ty = draw_wrapped(tx, ty, tw, tr("Couldn't send the link to BluePilot support."), 38, RED) + 15
    ty = draw_wrapped(tx, ty, tw, tr("Send this link, or a photo of the code, to the developer helping you. Don't " +
                                     "open it yourself:"), 42, WHITE, FontWeight.MEDIUM) + 20
    ty = draw_wrapped(tx, ty, tw, url.removeprefix('https://'), 42, BLUE, FontWeight.MEDIUM) + 25
    ty = draw_wrapped(tx, ty, tw, tr("Anyone who approves it can log in to this device until the session ends. " +
                                     "Only send it to someone you trust."), 36, AMBER)
    ty = draw_wrapped(tx, ty + 20, tw, tr("Waiting for approval. Ends in {time}.").format(time=remaining), 36, GRAY)
    self._button(self._end_button, x, max(y + QR_SIZE, ty) + 40)

  def _render_connected(self, x: float, y: float, w: float) -> None:
    rl.draw_circle(int(x + 14), int(y + 28), 14, GREEN)
    gui_label(rl.Rectangle(x + 45, y, w - 45, 56), tr("Connected"), 52, GREEN, FontWeight.BOLD)
    y += 85
    sessions = int(self._record.get('ssh_sessions') or 0)
    rows = [
      (tr("Joined"), self._record.get('tailnet') or '-'),
      (tr("Device name"), self._record.get('hostname') or '-'),
      (tr("Logged in now"), tr("Nobody") if sessions == 0 else str(sessions)),
      (tr("Ends in"), rs.format_remaining(rs.remaining_s(self._record))),
    ]
    for label, value in rows:
      gui_label(rl.Rectangle(x, y, 380, 56), label, 42, GRAY)
      gui_label(rl.Rectangle(x + 380, y, w - 380, 56), value, 42, WHITE, FontWeight.MEDIUM)
      y += 66
    self._button(self._end_button, x, y + 40)
