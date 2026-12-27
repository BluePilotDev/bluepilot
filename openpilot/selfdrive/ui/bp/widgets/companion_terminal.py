"""Show parked Bluetooth terminal approval on both comma displays.

The comma 3X draws its own full-screen dialog. The comma four's 536x240 screen gets its own kind of screen: a row of big
buttons, swiped through sideways, where swiping the screen down denies."""
import time

import raylib_nb as rl

from openpilot.bluepilot.system.bluetooth import terminal
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import SCREEN_TOUCH, FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.button import Button
from openpilot.system.ui.widgets.label import Label


class TerminalApproval(Widget):
  def __init__(self, token, writable):
    super().__init__()
    self.token = token
    scale = min(gui_app.width / 536, gui_app.height / 240)
    # With more than one phone paired, the driver sees which one asks
    phone = terminal.requesting_phone()
    if writable:
      self.title = Label(tr("Full shell for {}?").format(phone or tr("paired phone")), round(20 * scale), FontWeight.BOLD, elide_right=True)
      self.buttons = [
        Label(tr("Commands can delete files or break BluePilot."), round(15 * scale)),
        Button(tr("Deny"), lambda: self._answer("deny"), font_size=round(16 * scale)),
        Button(tr("Accept risk and allow once"), lambda: self._answer("write_once"), font_size=round(16 * scale)),
      ]
      return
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


def _mici_approval(token, writable):
  from openpilot.selfdrive.ui.mici.widgets.button import BigButton, GreyBigButton
  from openpilot.system.ui.widgets.scroller import NavScroller

  class TerminalApprovalMici(NavScroller):
    def __init__(self):
      super().__init__()
      self.token = token
      self._answered = False
      # Swiping the screen down closes it: the phone is denied.
      self.set_back_callback(lambda: self._save("deny"))
      phone = terminal.requesting_phone()
      if writable:
        self._scroller.add_widgets([
          GreyBigButton(tr("full shell once"), phone or tr("paired phone"), gui_app.texture("icons_mici/settings/developer/ssh.png", 56, 64)),
          self._button(tr("deny"), "", "icons_mici/setup/cancel.png", "deny"),
          self._button(tr("accept risk"), tr("can erase files"), "icons_mici/setup/driver_monitoring/dm_check.png", "write_once"),
        ])
        return
      self._scroller.add_widgets([
        GreyBigButton(tr("bluetooth terminal"), tr("allow {} a shell?").format(phone) if phone else tr("allow your phone a shell?"),
                      gui_app.texture("icons_mici/settings/developer/ssh.png", 56, 64)),
        self._button(tr("deny"), "", "icons_mici/setup/cancel.png", "deny"),
        self._button(tr("allow once"), "", "icons_mici/setup/driver_monitoring/dm_check.png", "once"),
        self._button(tr("always allow"), tr("this phone"), "icons_mici/setup/driver_monitoring/dm_check.png", "always"),
      ])

    def _button(self, text, value, icon, decision):
      button = BigButton(text, value, gui_app.texture(icon, 64, 64))
      button.set_click_callback(lambda: self._choose(decision))
      return button

    def _save(self, decision):
      if self._answered:
        return
      self._answered = True
      if ui_state.is_offroad():
        try:
          terminal.answer(self.token, decision)
        except OSError:
          pass  # The request will expire if the approval could not be saved.

    def _choose(self, decision):
      self._save(decision)
      self.dismiss()

  return TerminalApprovalMici()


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
    if dialog is not None:
      dialog = None
      if SCREEN_TOUCH is not None:
        SCREEN_TOUCH.local_only = False
    if token is not None:
      writable = terminal.requests_writes(token)
      if writable:
        # Mirror events for this frame were already read before the navigation tick.
        gui_app.mouse_events.clear()
        if SCREEN_TOUCH is not None:
          SCREEN_TOUCH.local_only = True
      dialog = TerminalApproval(token, writable) if gui_app.big_ui() else _mici_approval(token, writable)
      gui_app.push_widget(dialog)

  gui_app.add_nav_stack_tick(tick)
