"""The fan slider both devices open from their fan icon: the comma 3X's sidebar (fan_control_tici.py) and the comma
four's home row (mici/widgets/fan_control_mici.py).

It sets the least speed the fan runs at (bluepilot/system/hardware/fan_speed.py). The left end is Auto: the fan follows
the temperature alone. Anywhere else the fan runs at least that fast, and still faster when the comma is hot. The value
is saved when the finger lifts, so a drag writes the param once.
"""
from collections.abc import Callable

import raylib_nb as rl

from openpilot.bluepilot.system.hardware import fan_speed
from openpilot.cereal import messaging
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import MouseEvent
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget

BLUE = rl.Color(79, 170, 250, 255)  # the logo blue, as confirm_dialog_bp's buttons
TRACK = rl.Color(62, 64, 69, 255)
KNOB = rl.Color(242, 242, 242, 255)
KNOB_DOWN = rl.Color(196, 198, 202, 255)


def value_text(percent: int) -> str:
  """What the slider is set to, in words: Auto at the left end, else the least speed."""
  return tr("Auto") if percent <= 0 else tr("At least {}%").format(percent)


class FanReadout:
  """What the fan does now: the speed hardwared asks for (deviceState) and the panda's tachometer (peripheralState,
  which the UI's own SubMaster doesn't carry). One subscriber for both dialogs, made on first use."""
  _sm: messaging.SubMaster | None = None

  @classmethod
  def text(cls) -> str:
    if cls._sm is None:
      cls._sm = messaging.SubMaster(["peripheralState"])
    cls._sm.update(0)
    desired = int(ui_state.sm["deviceState"].fanSpeedPercentDesired)
    rpm = int(cls._sm["peripheralState"].fanSpeedRpm) if cls._sm.alive["peripheralState"] else None
    now = tr("Now {}%").format(desired)
    return now if rpm is None else f"{now}, {rpm} rpm"


class FanSlider(Widget):
  """A horizontal slider from 0 (Auto) to 100 percent on fan_speed.STEP steps. Its rect is the touch area; the track
  runs through its middle, inset by the knob's radius so the knob stays inside at both ends. A press anywhere on it
  moves the knob there; the value goes to on_change when the finger lifts, wherever it lifts."""

  def __init__(self, track_h: float, knob_r: float, on_change: Callable[[int], None]):
    super().__init__()
    self._track_h = track_h
    self._knob_r = knob_r
    self._on_change = on_change
    self.value = 0
    self.dragging = False

  def set_value(self, percent: float) -> None:
    if not self.dragging:
      self.value = fan_speed.clamp(percent)

  def show_event(self) -> None:
    super().show_event()
    self.dragging = False

  def _ends(self) -> tuple[float, float]:
    """The knob center's x at 0 and at 100."""
    return self._rect.x + self._knob_r, self._rect.x + self._rect.width - self._knob_r

  def value_at(self, x: float) -> int:
    lo, hi = self._ends()
    return fan_speed.clamp((x - lo) / max(hi - lo, 1.0) * 100)

  def _handle_mouse_event(self, mouse_event: MouseEvent) -> None:
    # Widget sends a press only when it lands in the rect; moves and the release come wherever the finger is
    if mouse_event.left_pressed:
      self.dragging = True
    if not self.dragging:
      return
    self.value = self.value_at(mouse_event.pos.x)
    if mouse_event.left_released:
      self.dragging = False
      self._on_change(self.value)

  def _render(self, rect: rl.Rectangle) -> None:
    lo, hi = self._ends()
    cy = rect.y + rect.height / 2
    track = rl.Rectangle(lo - self._track_h / 2, cy - self._track_h / 2, hi - lo + self._track_h, self._track_h)
    rl.draw_rectangle_rounded(track, 1.0, 16, TRACK)
    x = lo + (hi - lo) * self.value / 100
    if self.value > 0:
      rl.draw_rectangle_rounded(rl.Rectangle(track.x, track.y, x - track.x, self._track_h), 1.0, 16, BLUE)
    rl.draw_circle_v(rl.Vector2(x, cy), self._knob_r, KNOB_DOWN if self.dragging else KNOB)
