"""BluePilot: the comma four's Remote Support page, as the comma 3X's panel (layouts/settings/remote_support_panel.py),
on the same session (bluepilot/system/remote_support). It only sets BPRemoteSupport and draws the session's record.

The comma four draws a row of big buttons, each a title over a one-line value, so every state here has a few short
lower-case words. A session starts with a slider that says what it gives, and ends with one tap. The login link goes
to BluePilot support by itself; where it couldn't, the page shows the link and a QR code for the user to pass on.
"""
import time

import raylib_nb as rl

from openpilot.common import qrcode
from openpilot.common.swaglog import cloudlog
from openpilot.bluepilot.system.remote_support import session as rs
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import Label
from openpilot.system.ui.widgets.nav_widget import NavWidget
from openpilot.system.ui.widgets.scroller import NavScroller

LOCK_ICON = "icons_mici/settings/network/new/lock.png"
REFRESH_S = 0.5
ONROAD, IDLE, STALLED = "onroad", "idle", "stalled"

ENDED = {"user": "ended by you", "drive": "ended by a drive", "time": "ended after 8 h", "stopped": "ended at restart"}


def screen_state(started: bool, requested: bool, record: dict, now: float | None = None) -> str:
  """What to draw: onroad, idle, stalled or a session state. An active record without the request is a session that is
  ending or whose process died: it is over as far as the user is concerned (as the comma 3X's panel)."""
  if started:
    return ONROAD
  if not requested:
    return IDLE
  if rs.is_stale(record, now):
    return STALLED
  state = record.get("state")
  return state if state in rs.ACTIVE_STATES else rs.STARTING


def link_by_hand(record: dict) -> bool:
  """Waiting for approval with a link the user has to pass on: it couldn't be sent, or this build sends none."""
  return bool(record.get("auth_url")) and record.get("report") not in (rs.REPORT_SENDING, rs.REPORT_SENT)


def status_value(state: str, record: dict, now: float | None = None) -> str:
  """The session in a few words, for the page's first button and the settings entry."""
  if state == ONROAD:
    return tr("parked only")
  if state == STALLED:
    return tr("stopped early")
  if state == rs.PREPARING:
    return tr("downloading {}%").format(int(100 * (record.get("progress") or 0)))
  if state == rs.STARTING:
    return tr("starting...")
  if state == rs.WAITING:
    if not record.get("auth_url"):
      return tr("starting...")
    if record.get("report") == rs.REPORT_SENDING:
      return tr("sending link...")
    return tr("send the link") if link_by_hand(record) else tr("awaiting approval")
  if state == rs.CONNECTED:
    return tr("connected {}").format(rs.format_remaining(rs.remaining_s(record, now)))
  last = record.get("state")
  if last == rs.ERROR:
    return tr("last one failed")
  if last == rs.ENDED and record.get("reason") in ENDED:
    return tr(ENDED[record["reason"]])
  if rs.is_stale(record, now):
    return tr("stopped early")
  return tr("off")


def logged_in(record: dict) -> str:
  sessions = int(record.get("ssh_sessions") or 0)
  if sessions == 0:
    return tr("nobody")
  return tr("1 developer") if sessions == 1 else tr("{} developers").format(sessions)


def rows(state: str, record: dict) -> list[tuple[str, str, bool]]:
  """The information buttons after the status, as (title, value, title scrolls). A long title (a link, a device name,
  a failure's reason) scrolls; a value stays on one line."""
  name = record.get("hostname") or ""
  if state == IDLE:
    out = []
    if record.get("state") == rs.ERROR and record.get("error"):
      out.append((str(record["error"]), tr("why it failed"), True))
    return out + [(tr("developer gets full access"), tr("until it ends"), False),
                  (tr("ends by itself"), tr("drive, restart, 8 h"), False)]
  if state == rs.WAITING and record.get("auth_url"):
    if link_by_hand(record):
      out = []
      if record.get("report") == rs.REPORT_FAILED:
        out.append((tr("couldn't send the link"), tr("send it yourself"), False))
      return out + [(record["auth_url"].removeprefix("https://"), tr("send to developer"), True),
                    (tr("only to someone you trust"), tr("don't open it"), False)]
    return [(name, tr("this device"), True)] if name else []
  if state == rs.CONNECTED:
    out = [(tr("logged in now"), logged_in(record), False)]
    if record.get("tailnet"):
      out.append((str(record["tailnet"]), tr("joined"), True))
    if name:
      out.append((name, tr("this device"), True))
    return out
  return []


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


class LinkCode(NavWidget):
  """The login link as a QR code, for a photo to send to the developer."""

  def __init__(self, url: str):
    super().__init__()
    self._instruction = self._child(Label(tr("Send a photo of this code to the developer helping you. Don't scan it " +
                                             "yourself."), 38, FontWeight.MEDIUM))
    self._qr = self._child(QRCode(url))

  def _render(self, rect):
    margin = 24
    split = rect.width * 0.52
    self._instruction.render(rl.Rectangle(rect.x + margin, rect.y + margin, split - 2 * margin, rect.height - 2 * margin))
    self._qr.render(rl.Rectangle(rect.x + split, rect.y + margin, rect.width - split - margin, rect.height - 2 * margin))


class RemoteSupportMici(NavScroller):
  """The status, then start (a slider) or end, then what the state has to say."""

  def __init__(self):
    super().__init__()
    self._requested = False
    self._record: dict = {}
    self._read_at = 0.0
    self._shown: tuple = ()
    self._started = lambda: ui_state.started  # the frame cases give their own
    self._status = BigButton(tr("remote support"), "")
    self._start = BigButton(tr("start session"), tr("slide to confirm"))
    self._start.set_click_callback(self._confirm_start)
    self._end = BigButton(tr("end session"), "")
    self._end.set_click_callback(self._end_session)
    self._code = BigButton(tr("show code"), tr("for a photo"))
    self._code.set_click_callback(self._show_code)

  # ---- state ----

  def _refresh(self, force: bool = False) -> None:
    now = time.monotonic()
    if not force and now - self._read_at < REFRESH_S:
      return
    self._read_at = now
    self._requested = ui_state.params.get_bool(rs.PARAM)
    self._record = rs.read_record()

  @property
  def state(self) -> str:
    return screen_state(self._started(), self._requested, self._record)

  def _confirm_start(self) -> None:
    gui_app.push_widget(BigConfirmationDialog(tr("give full access"), gui_app.texture(LOCK_ICON, 64, 64), self._start_session))

  def _start_session(self) -> None:
    if self._started():
      return
    try:
      rs.record_path().unlink(missing_ok=True)
    except OSError:
      pass
    ui_state.params.put_bool(rs.PARAM, True)
    cloudlog.info("bp_remote_support: started by the user")
    self._refresh(force=True)

  def _end_session(self) -> None:
    ui_state.params.put_bool(rs.PARAM, False)
    cloudlog.info("bp_remote_support: ended by the user")
    self._refresh(force=True)

  def _show_code(self) -> None:
    if url := self._record.get("auth_url"):
      gui_app.push_widget(LinkCode(url))

  def show_event(self):
    super().show_event()
    self._refresh(force=True)

  # ---- drawing ----

  def buttons(self) -> list[BigButton]:
    """The page's buttons for the state: the status, the action, then the information rows."""
    state = self.state
    out = [self._status]
    if state == IDLE:
      out.append(self._start)
    elif state != ONROAD:
      out.append(self._end)
    info = rows(state, self._record)
    out += [BigButton(title, value, scroll=scroll) for title, value, scroll in info]
    if state == rs.WAITING and link_by_hand(self._record):
      out.append(self._code)
    return out

  def _update_state(self):
    super()._update_state()
    if not self.is_visible:
      return
    self._refresh()
    state = self.state
    shown = (state, tuple(rows(state, self._record)), link_by_hand(self._record))
    if shown != self._shown:
      self._shown = shown
      self._scroller._items.clear()
      self._scroller.add_widgets(self.buttons())
    value = status_value(state, self._record)
    if self._status.get_value() != value:
      self._status.set_value(value)


def entry_value() -> str:
  """The settings entry's value: the session in a few words, without opening the page."""
  record = rs.read_record()
  return status_value(screen_state(ui_state.started, ui_state.params.get_bool(rs.PARAM), record), record)
