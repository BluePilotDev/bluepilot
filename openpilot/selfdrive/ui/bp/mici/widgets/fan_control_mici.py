"""The comma four's fan control: a page with the fan slider (bp/widgets/fan_slider.py), opened by a tap on the fan at
the right end of the home row (bp/mici/layouts/home.py). Swipe down to close it, as any page.

The page says what the fan does now and what the slider is set to. The slider sits along the bottom, under the area a
swipe down starts in, and a drag on it never starts one. The page closes itself when the car starts or stops.
"""
import raylib_nb as rl

from openpilot.bluepilot.system.hardware import fan_speed
from openpilot.selfdrive.ui.bp.widgets.fan_slider import FanReadout, FanSlider, value_text
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets.nav_widget import NavWidget

SIDE = 20
TITLE_FONT = 40
READOUT_FONT = 28
VALUE_FONT = 52
SLIDER_H = 80  # the touch area, the bottom third of the 240 px screen
TRACK_H = 16
KNOB_R = 28
TEXT = rl.Color(236, 236, 236, 255)
QUIET_TEXT = rl.Color(160, 162, 168, 255)


class FanControlMici(NavWidget):
  def __init__(self):
    super().__init__()
    self._slider = self._child(FanSlider(TRACK_H, KNOB_R, self._save))
    self._started = False

  def show_event(self) -> None:
    super().show_event()
    self._slider.set_value(fan_speed.read(ui_state.params))
    self._started = ui_state.started

  def _save(self, percent: int) -> None:
    fan_speed.write(ui_state.params, percent)

  def _back_enabled(self) -> bool:
    # the slider handles its press before the page does, so a drag on it is known here
    return not self._slider.dragging

  def _update_state(self) -> None:
    super()._update_state()
    if ui_state.started != self._started and gui_app.get_active_widget() is self:
      self._started = ui_state.started
      self.dismiss()

  def _render(self, rect: rl.Rectangle) -> None:
    left, right = rect.x + SIDE, rect.x + rect.width - SIDE
    bold, medium = gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.MEDIUM)

    top = rect.y + 18
    rl.draw_text_ex(bold, tr("Fan"), rl.Vector2(left, top), TITLE_FONT, 0, TEXT)
    readout = FanReadout.text()
    size = measure_text_cached(medium, readout, READOUT_FONT)
    rl.draw_text_ex(medium, readout, rl.Vector2(right - size.x, top + (TITLE_FONT - size.y) / 2), READOUT_FONT, 0, QUIET_TEXT)

    rl.draw_text_ex(bold, value_text(self._slider.value), rl.Vector2(left, top + TITLE_FONT + 16), VALUE_FONT, 0, TEXT)

    self._slider.render(rl.Rectangle(left, rect.y + rect.height - SLIDER_H - 4, right - left, SLIDER_H))


_page: FanControlMici | None = None


def open_fan_control() -> None:
  global _page
  if _page is None:
    _page = FanControlMici()
  if not gui_app.widget_in_stack(_page):
    gui_app.push_widget(_page)
