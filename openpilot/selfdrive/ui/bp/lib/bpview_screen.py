"""BluePilot: what the comma's own screen shows while BP view shows the drive on the paired phone.

Four display settings, each off by default, that hold only while the phone acknowledges showing BP view.
The normal view returns in PiP, on display receipt timeout or when the presentation marker expires:

- BPViewKeepScreen: the comma keeps its normal onroad view, so the phone is a second screen rather than this one's
  replacement. The three below then have no effect (replaces_screen).

- BPViewScreenOff: the backlight off. An alert this screen still shows lights it (DeviceSP.set_onroad_brightness).
- BPViewHideStatus: the "BP view is on your phone" screen leaves out the driver monitor icon and the engagement status:
  the 3X's border, the comma four's confidence ball.
- BPViewWarningsOnly: that screen leaves out info alerts (normal status); the phone still shows them.

The same on the comma 3X and the comma four: each road view draws the screen (_render_on_phone) in its own size.

Driver monitoring is not touched. Its alerts show whatever the settings, and so do the UI's own alerts (selfdriveState
missing, waiting to start), which never reach the phone. Sounds play from soundd either way.

The "BP view is on your phone" message stands still for a whole drive on an OLED panel, so it drifts (message_drift),
as the phone's own BP view shifts its still parts (the Companion's pixelShift.ts).
"""
import time
from collections.abc import Callable

import raylib_nb as rl

from openpilot.bluepilot.system.bluetooth.bpview_streaming import bp_view_presenting
from openpilot.cereal import log
from openpilot.common.params import Params

KEEP_SCREEN = "BPViewKeepScreen"
SCREEN_OFF = "BPViewScreenOff"
HIDE_STATUS = "BPViewHideStatus"
WARNINGS_ONLY = "BPViewWarningsOnly"
# The screen's message, on both devices; each road view sizes it
ON_PHONE_CHECK_FRAMES = 10  # how often a road view looks at the stream's marker
ON_PHONE_TITLE = "BP view is on your phone"
ON_PHONE_DETAIL = "Alerts still show here"
ON_PHONE_DETAIL_WARNINGS = "Warnings still show here"
ON_PHONE_BACKGROUND = rl.Color(0, 0, 0, 255)
ON_PHONE_TITLE_COLOR = rl.Color(255, 255, 255, 80)
ON_PHONE_DETAIL_COLOR = rl.Color(255, 255, 255, 50)
# How often the brightness hook looks at the stream's marker (one file read) and the settings
STREAM_CHECK_SECONDS = 0.5
PARAMS_CHECK_SECONDS = 1.
# Events whose alerts show while info alerts are hidden: driver monitoring's, at every status
DRIVER_MONITOR_EVENTS = ("driverDistracted", "driverUnresponsive", "tooDistracted")
# The message's drift: every DRIFT_SECONDS it moves a step to the next place on a 5 x 5 grid, at most DRIFT_RANGE
# steps from the middle, walking the grid back and forth so each move is one step. A step is wider than the title's
# strokes, so no pixel of the message stays lit for long: DRIFT_STEP for 64 px type on the 3X's 2160 x 1080 screen,
# DRIFT_STEP_FOUR for the comma four's 32 px on 536 x 240.
DRIFT_RANGE = 2
DRIFT_STEP = 24
DRIFT_STEP_FOUR = 12
DRIFT_SECONDS = 60.
_DRIFT_PLACES = tuple(
  (x, row - DRIFT_RANGE)
  for row in range(2 * DRIFT_RANGE + 1)
  for x in (range(DRIFT_RANGE, -DRIFT_RANGE - 1, -1) if row % 2 else range(-DRIFT_RANGE, DRIFT_RANGE + 1))
)


def message_drift(seconds: float, step: int = DRIFT_STEP) -> tuple[int, int]:
  """The message's offset in pixels at a time in seconds (monotonic): there and back along the grid, from the middle."""
  count = len(_DRIFT_PLACES)
  period = 2 * (count - 1)
  index = (int(seconds // DRIFT_SECONDS) + count // 2) % period
  x, y = _DRIFT_PLACES[index if index < count else period - index]
  return x * step, y * step


def replaces_screen(presenting: bool, keep_screen: bool) -> bool:
  """Whether BP view's screen takes the place of the comma's own: the phone shows the drive and BPViewKeepScreen is off."""
  return presenting and not keep_screen


def shows_alert(alert, warnings_only: bool) -> bool:
  """Whether this screen draws an alert (onroad/alert_renderer.py's Alert). With warnings_only, an info alert is left
  out unless it is driver monitoring's or the UI's own (no alert type: it never came from selfdriveState)."""
  if alert is None:
    return False
  if not warnings_only or alert.status != log.SelfdriveState.AlertStatus.normal:
    return True
  return not alert.alert_type or alert.alert_type.startswith(DRIVER_MONITOR_EVENTS)


class BpViewScreen:
  """The brightness hook's view of the settings and the stream, each read on a timer, never in the per-frame path."""

  def __init__(self, params: Params | None = None, streaming: Callable[[], bool] = bp_view_presenting,
               clock: Callable[[], float] = time.monotonic):
    self._params = params
    self._streaming_check = streaming
    self._clock = clock
    self._next_stream = self._next_params = 0.
    self._streaming = self._keep_screen = self._screen_off = self._warnings_only = False

  def _update(self) -> None:
    now = self._clock()
    if now >= self._next_stream:
      self._next_stream = now + STREAM_CHECK_SECONDS
      self._streaming = self._streaming_check()
    if now >= self._next_params:
      self._next_params = now + PARAMS_CHECK_SECONDS
      if self._params is None:
        self._params = Params()
      self._keep_screen = self._params.get_bool(KEEP_SCREEN)
      self._screen_off = self._params.get_bool(SCREEN_OFF)
      self._warnings_only = self._params.get_bool(WARNINGS_ONLY)

  def dark(self, alert_now: Callable[[], object]) -> bool | None:
    """None when the screen-off setting doesn't hold (no foreground BP view, the comma keeps its screen, or the setting
    off). Otherwise True for a dark screen, False under an alert this screen shows. alert_now gives the alert the screen
    would draw now."""
    self._update()
    if not (replaces_screen(self._streaming, self._keep_screen) and self._screen_off):
      return None
    return not shows_alert(alert_now(), self._warnings_only)


bpview_screen = BpViewScreen()
