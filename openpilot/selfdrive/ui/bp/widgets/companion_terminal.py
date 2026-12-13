"""Show parked Bluetooth terminal approval on both comma displays."""
import time

import raylib_nb as rl

from openpilot.bluepilot.system.bluetooth import terminal
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.button import Button
from openpilot.system.ui.widgets.label import Label


class TerminalApproval(Widget):
  def __init__(self, token):
    super().__init__()
    self.token = token
    scale = min(gui_app.width / 536, gui_app.height / 240)
    # With more than one phone paired, the driver sees which one asks
    phone = terminal.requesting_phone()
    title = tr("Allow {} a Bluetooth terminal?").format(phone) if phone else tr("Allow Bluetooth terminal?")
    self.title = Label(title, round(22 * scale), FontWeight.BOLD)
    self.buttons = [
      Button(tr("Deny"), lambda: self._answer("deny"), font_size=round(16 * scale)),
      Button(tr("Allow once"), lambda: self._answer("once"), font_size=round(16 * scale)),
      Button(tr("Always allow this phone"), lambda: self._answer("always"), font_size=round(16 * scale)),
    ]

  @property
  def covers_screen(self):
    return True

  def _answer(self, decision):
    if ui_state.is_offroad():
      try:
        terminal.answer(self.token, decision)
      except OSError:
        pass  # The request will expire if the approval could not be saved.
    if gui_app.get_active_widget() is self:
      gui_app.pop_widget()

  def _render(self, rect):
    rl.draw_rectangle_rec(rect, rl.Color(16, 20, 27, 255))
    x, width = rect.x + rect.width * 0.12, rect.width * 0.76
    self.title.render(rl.Rectangle(x, rect.y + rect.height * 0.06, width, rect.height * 0.2))
    for index, button in enumerate(self.buttons):
      if gui_app.get_active_widget() is not self:
        return
      button.render(rl.Rectangle(x, rect.y + rect.height * (0.29 + index * 0.21), width, rect.height * 0.17))


def register_terminal_prompt():
  last_check = 0.0
  dialog = None

  def tick():
    nonlocal last_check, dialog
    now = time.monotonic()
    if now - last_check < 0.25:
      return
    last_check = now
    token = terminal.pending_request() if ui_state.is_offroad() else None
    if dialog is not None and gui_app.widget_in_stack(dialog):
      if token != dialog.token and gui_app.get_active_widget() is dialog:
        gui_app.pop_widget()
      return
    if token is not None:
      dialog = TerminalApproval(token)
      gui_app.push_widget(dialog)

  gui_app.add_nav_stack_tick(tick)
