"""Ask the driver, on both comma displays, before a paired phone changes the comma's Wi-Fi (bluepilot/system/bluetooth/wifi.py).

The comma 3X draws its own full-screen dialog. The comma four's 536x240 screen gets a row of big buttons, swiped through
sideways, where swiping the screen down declines, as the terminal's approval does (companion_terminal.py)."""
import time
from bisect import bisect_right

import raylib_nb as rl

from openpilot.bluepilot.system.bluetooth import wifi
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, TextAlignmentVertical, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.button import Button
from openpilot.system.ui.widgets.label import UnifiedLabel


def _fit(text, weight, size, width, height, *, center=False):
  """Lay out the request once. SSIDs may contain repeated spaces or differ only at the last byte."""
  font = gui_app.font(weight)
  label = UnifiedLabel(text, size, weight, alignment=TextAlignment.CENTER if center else TextAlignment.LEFT,
                       alignment_vertical=TextAlignmentVertical.MIDDLE, wrap_text=False, elide=False)
  while size > 0:
    lines = []
    for part in text.split("\n"):
      while part:
        # Prefer a word boundary. A single wide name may need more than one line.
        def measure(end, part=part, size=size):
          return measure_text_cached(font, part[:end], size).x

        end = max(1, bisect_right(range(1, len(part) + 1), width, key=measure))
        if end < len(part):
          space = part.rfind(" ", 0, end)
          if space >= 0:
            end = space + 1
        lines.append(part[:end])
        part = part[end:]
    label.set_font_size(size)
    label.set_text("\n".join(lines))
    if label.get_content_height(width) <= height:
      break
    size -= 1
  return label


def question(request) -> str:
  """What the phone asks, in one sentence, naming the phone when more than one is paired."""
  phone = wifi.requesting_phone(request)
  ssid = request["ssid"]
  if request["action"] == "connect":
    return (tr("Allow {} to connect the comma to “{}”?").format(phone, ssid) if phone else
            tr("Connect the comma to “{}”?").format(ssid))
  if request["action"] == "forget":
    return tr("Allow {} to forget “{}”?").format(phone, ssid) if phone else tr("Forget “{}” on the comma?").format(ssid)
  return (tr("Allow {} to reorder the saved Wi-Fi networks?").format(phone) if phone else
          tr("Reorder the comma's saved Wi-Fi networks?"))


def _save(key, decision):
  if ui_state.is_offroad():
    try:
      wifi.answer(key, decision)
    except OSError:
      pass  # The request expires if the answer could not be saved.


class WifiApproval(Widget):
  def __init__(self, request):
    super().__init__()
    self.token = request["key"]
    scale = min(gui_app.width / 536, gui_app.height / 240)
    width = int(gui_app.width * 0.76)
    self.title = _fit(question(request), FontWeight.BOLD, round(22 * scale), width, gui_app.height * 0.30, center=True)
    self.detail = _fit(tr("Your phone asked for this over Bluetooth. Nothing changes unless you allow it."),
                       FontWeight.NORMAL, round(14 * scale), width, gui_app.height * 0.12, center=True)
    self.buttons = [
      Button(tr("Decline"), lambda: self._answer("deny"), font_size=round(16 * scale)),
      Button(tr("Allow"), lambda: self._answer("allow"), font_size=round(16 * scale)),
    ]

  @property
  def covers_screen(self):
    return True

  def _answer(self, decision):
    _save(self.token, decision)
    if gui_app.get_active_widget() is self:
      gui_app.pop_widget()

  def _render(self, rect):
    rl.draw_rectangle_rec(rect, rl.Color(16, 20, 27, 255))
    x, width = rect.x + rect.width * 0.12, rect.width * 0.76
    self.title.render(rl.Rectangle(x, rect.y + rect.height * 0.04, width, rect.height * 0.30))
    self.detail.render(rl.Rectangle(x, rect.y + rect.height * 0.36, width, rect.height * 0.12))
    for index, button in enumerate(self.buttons):
      if gui_app.get_active_widget() is not self:
        return
      button.render(rl.Rectangle(x, rect.y + rect.height * (0.52 + index * 0.22), width, rect.height * 0.18))


def _mici_approval(request):
  from openpilot.selfdrive.ui.mici.widgets.button import BigButton, GreyBigButton
  from openpilot.system.ui.widgets.scroller import NavScroller

  class WifiQuestion(GreyBigButton):
    def __init__(self, title, value):
      super().__init__(title, value, gui_app.texture("icons_mici/settings/network/wifi_strength_full.png", 64, 56))
      width = self._title_width_hint()
      self._label = _fit(title, FontWeight.BOLD, 36, width, 48)
      available = self.rect.height - 2 * self.LABEL_VERTICAL_PADDING - self._label.get_content_height(width)
      self._sub_label = _fit(value, FontWeight.DISPLAY_REGULAR, 36, self._subtitle_width_hint(), available)
      self._label.set_alignment_vertical(TextAlignmentVertical.TOP)
      self._sub_label.set_alignment_vertical(TextAlignmentVertical.BOTTOM)

  class WifiApprovalMici(NavScroller):
    def __init__(self):
      super().__init__()
      self.token = request["key"]
      self._answered = False
      # Swiping the screen down closes it: the change is declined.
      self.set_back_callback(lambda: self._save("deny"))
      phone = wifi.requesting_phone(request)
      action = {"connect": tr("connect to"), "forget": tr("forget")}.get(request["action"])
      value = f"{action}\n{request['ssid']}?" if action else tr("reorder saved networks?")
      self._scroller.add_widgets([
        WifiQuestion(tr("{} wi-fi").format(phone) if phone else tr("phone wi-fi"), value),
        self._button(tr("decline"), "icons_mici/setup/cancel.png", "deny"),
        self._button(tr("allow"), "icons_mici/setup/driver_monitoring/dm_check.png", "allow"),
      ])

    def _button(self, text, icon, decision):
      button = BigButton(text, "", gui_app.texture(icon, 64, 64))
      button.set_click_callback(lambda: self._choose(decision))
      return button

    def _save(self, decision):
      if self._answered:
        return
      self._answered = True
      _save(self.token, decision)

    def _choose(self, decision):
      self._save(decision)
      self.dismiss()

  return WifiApprovalMici()


def register_wifi_prompt():
  last_check = 0.0
  dialog = None

  def tick():
    nonlocal last_check, dialog
    now = time.monotonic()
    if now - last_check < 0.25:
      return
    last_check = now
    request = wifi.pending_request() if ui_state.is_offroad() else None
    key = request["key"] if request is not None else None
    if dialog is not None and gui_app.widget_in_stack(dialog):
      if key != dialog.token and gui_app.get_active_widget() is dialog:
        gui_app.pop_widget()
      return
    if request is not None:
      dialog = WifiApproval(request) if gui_app.big_ui() else _mici_approval(request)
      gui_app.push_widget(dialog)

  gui_app.add_nav_stack_tick(tick)
