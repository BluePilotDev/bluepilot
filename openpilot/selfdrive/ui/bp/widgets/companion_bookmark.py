"""BluePilot: BP view's bookmark button on the paired phone presses this screen's bookmark (phone_bookmark.py).

The main layout registers its own bookmark handler, so a phone's bookmark is published by the UI's one publisher and
goes the same way as a tap on the comma's flag or a swipe. Only while onroad: a bookmark marks a moment of a drive.
"""
from openpilot.bluepilot.system.bluetooth.phone_bookmark import Watch
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app


def register_phone_bookmarks(bookmark) -> None:
  watch = Watch()

  def tick():
    if watch.poll() and ui_state.started:
      bookmark()

  gui_app.add_nav_stack_tick(tick)
