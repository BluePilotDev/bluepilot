"""BluePilot: a status icon shown until openpilot has calculated the steering delay (lagd's lateralDelay)."""
import time

import raylib_nb as rl
from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.selfdrive.locationd.lagd import MIN_VEGO
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app

ICON = "../../../bluepilot/assets/images/live_delay.png"
ASPECT = 270 / 387  # of the icon's picture
PARAM = "BPShowLiveDelayIndicator"  # the onroad icon only; the offroad one always shows
CHECK_S = 1.0

IDLE = rl.Color(255, 255, 255, 200)   # too slow to collect samples
ACTIVE = rl.Color(60, 220, 120, 235)  # above MIN_VEGO, estimating
BACKDROP = rl.Color(0, 0, 0, 90)
PAD = 6


def icon_size(width: int) -> tuple[int, int]:
  return width, round(width * ASPECT)


class SavedDelayStatus:
  """For offroad, where lagd doesn't run: whether the saved estimate is still missing, read once a second."""

  def __init__(self):
    self._params = Params()
    self._checked = -CHECK_S
    self._pending = True

  def pending(self) -> bool:
    now = time.monotonic()
    if now - self._checked >= CHECK_S:
      self._checked = now
      self._pending = self._read()
    return self._pending

  def _read(self) -> bool:
    data = self._params.get("LiveDelay")
    if not data:
      return True
    try:
      return messaging.log_from_bytes(data, log.Event).lateralDelay.status != log.LateralDelay.Status.estimated
    except Exception:
      return True


class LiveDelayIndicator:
  """The onroad icon, off unless PARAM is on."""

  def __init__(self, width: int):
    self.width, self.height = icon_size(width)
    self._texture = gui_app.texture(ICON, self.width, self.height)
    self._params = Params()
    self._checked = -CHECK_S
    self._enabled = False

  def render(self, x: float, y: float) -> None:
    now = time.monotonic()
    if now - self._checked >= CHECK_S:
      self._checked = now
      self._enabled = self._params.get_bool(PARAM)
    if not self._enabled:
      return
    sm = ui_state.sm
    if not sm.valid['lateralDelay'] or sm['lateralDelay'].status == log.LateralDelay.Status.estimated:
      return
    rl.draw_rectangle_rounded(rl.Rectangle(x - PAD, y - PAD, self.width + 2 * PAD, self.height + 2 * PAD), 0.3, 10, BACKDROP)
    rl.draw_texture_v(self._texture, rl.Vector2(int(x), int(y)), ACTIVE if sm['carState'].vEgo >= MIN_VEGO else IDLE)
