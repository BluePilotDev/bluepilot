"""BluePilot: the comma four's Remote Support page in each state, for ui_frames_child.py. A module of its own keeps the
child under the large-file limit. Imported by the child after raylib is set up.
"""

LINK = "https://login.tailscale.com/a/1a2b3c4d5e6f"
NAME = "bp-support-c03ca86d6583d536"


def mici_one_line(button, what: str) -> None:
  """A comma four button's value on one line, as tall as a one-word value: a wrapped value shrinks the button's title."""
  width, value = button._subtitle_width_hint(), button.get_value()
  if width <= 0:
    raise AssertionError(f"{what} not drawn")
  height = button._sub_label.get_content_height(width)
  button._sub_label.set_text("Off")
  try:
    if height > button._sub_label.get_content_height(width):
      raise AssertionError(f"{what} {value!r} wraps")
  finally:
    button._sub_label.set_text(value)


def draw_mici_remote_support(layout, draw, attempt) -> None:
  """The page with the session in each state: its status, the action it offers and its rows, every value on one line;
  then the slider that starts a session setting the request, and the QR page of a link that wasn't sent."""
  from unittest import mock
  from openpilot.bluepilot.system.remote_support import session as rs
  from openpilot.selfdrive.ui.bp.mici.layouts.settings import remote_support_mici as rm
  from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app
  import time
  real_push = gui_app.push_widget

  now = time.time()  # noqa: TID251  # the record's times are wall time

  def rec(state, **fields):
    return {"state": state, "heartbeat": now + 3600, "deadline": now + 7 * 3600 + 42 * 60, "hostname": NAME, **fields}

  states = {  # requested, driving, the record, the status, the titles after it
    "off": (False, False, {}, "off", ["start session", "developer gets full access", "ends by itself"]),
    "last one failed": (False, False, rec(rs.ERROR, error="Couldn't download Tailscale: no internet"), "last one failed",
                        ["start session", "Couldn't download Tailscale: no internet", "developer gets full access",
                         "ends by itself"]),
    "driving": (True, True, rec(rs.CONNECTED), "parked only", []),
    "downloading": (True, False, rec(rs.PREPARING, progress=0.4), "downloading 40%", ["end session"]),
    "link sent": (True, False, rec(rs.WAITING, auth_url=LINK, report=rs.REPORT_SENT), "awaiting approval",
                  ["end session", NAME]),
    "link by hand": (True, False, rec(rs.WAITING, auth_url=LINK, report=rs.REPORT_FAILED), "send the link",
                     ["end session", "couldn't send the link", LINK.removeprefix("https://"), "only to someone you trust",
                      "show code"]),
    "connected": (True, False, rec(rs.CONNECTED, tailnet="example.ts.net", ssh_sessions=1), "connected 7h 42m",
                  ["end session", "logged in now", "example.ts.net", NAME]),
    "stopped early": (True, False, rec(rs.CONNECTED, heartbeat=now - 3600), "stopped early", ["end session"]),
  }

  def opened(requested, started, record):
    page = rm.RemoteSupportMici()
    page._refresh = lambda force=False: None  # ty: ignore[invalid-assignment]  # the case's record, not the device's
    page._requested, page._record = requested, record
    ui_state.started = started
    real_push(page)
    return page

  for case, (requested, started, record, status, titles) in states.items():
    def run(case=case, requested=requested, started=started, record=record, status=status, titles=titles):
      page = opened(requested, started, record)
      try:
        draw(page, 20)  # past the push animation
        buttons = list(page._scroller._items)
        if buttons[0].get_value() != status:
          raise AssertionError(f"status reads {buttons[0].get_value()!r}, want {status!r}")
        if [b.text for b in buttons[1:]] != titles:
          raise AssertionError(f"buttons {[b.text for b in buttons[1:]]}, want {titles}")
        for button in buttons:
          if button.get_value():
            mici_one_line(button, button.text)
      finally:
        ui_state.started = False
        gui_app.pop_widgets_to(layout, instant=True)
    attempt(f"settings/remote support mici, {case}", run)

  def start_slider():
    page = opened(False, False, {})
    pushed: list = []
    try:
      draw(page, 20)
      with mock.patch.object(ui_state.params, "put_bool") as put, mock.patch.object(rs, "record_path"):
        gui_app.push_widget = pushed.append  # ty: ignore[invalid-assignment]
        page._start._handle_mouse_release(None)
        gui_app.push_widget = real_push  # ty: ignore[invalid-assignment]
        if len(pushed) != 1 or not isinstance(pushed[0], BigConfirmationDialog):
          raise AssertionError(f"start session opened {pushed}")
        if put.called:
          raise AssertionError("the request was set before the slider")
        real_push(pushed[0])
        draw(pushed[0], 20)
        pushed[0]._confirm_callback()
        put.assert_called_once_with(rs.PARAM, True)
    finally:
      gui_app.push_widget = real_push  # ty: ignore[invalid-assignment]
      gui_app.pop_widgets_to(layout, instant=True)
  attempt("settings/remote support mici, start slider", start_slider)

  def link_code():
    page = opened(True, False, rec(rs.WAITING, auth_url=LINK))
    pushed: list = []
    try:
      draw(page, 20)
      gui_app.push_widget = pushed.append  # ty: ignore[invalid-assignment]
      page._code._handle_mouse_release(None)
      gui_app.push_widget = real_push  # ty: ignore[invalid-assignment]
      if len(pushed) != 1 or not isinstance(pushed[0], rm.LinkCode):
        raise AssertionError(f"show code opened {pushed}")
      real_push(pushed[0])
      draw(pushed[0], 20)
    finally:
      gui_app.push_widget = real_push  # ty: ignore[invalid-assignment]
      gui_app.pop_widgets_to(layout, instant=True)
  attempt("settings/remote support mici, code", link_code)
