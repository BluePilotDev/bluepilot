"""
BluePilot MICI lateral debug panel.

Shows a live steering angle trend: carControl.actuators.steeringAngleDeg (desired)
vs carState.steeringAngleDeg (actual). Reuses the TICI TimeSeriesGraph infrastructure.

Swipe left/right moves between the steering angle graph and the acceleration graph (desired
longitudinalPlan.accels[0] vs measured carState.aEgo).

Navigation: pushed via gui_app.push_widget(). Tap anywhere on screen to pop back.
The main layout's standstill/timeout transitions also pop this widget automatically.
"""
import time
import raylib_nb as rl
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.selfdrive.ui.ui_state import device, ui_state
from bluepilot.ui.widgets.debug.debug_colors import DebugColors
from bluepilot.ui.widgets.debug.debug_graph import TimeSeriesGraph, GraphConfig, GraphSeries
from bluepilot.ui.widgets.debug.angle_factor_adjuster import AngleFactorAdjuster

_ADJUSTER_WIDTH = 110
_ADJUSTER_MARGIN_TOP = 5
_ADJUSTER_MARGIN_RIGHT = 5

# Hold the interactive timeout at 5 minutes while the debug screen is visible so
# the onroad-inactivity timeout doesn't dismiss the screen mid-observation.
_DEBUG_TIMEOUT_S = 300

# Match TICI debug panel update rate
_DATA_PUSH_INTERVAL = 0.05  # 20 Hz
_MAX_DATA_POINTS = 100
_SWIPE_MIN_PX = 60  # horizontal travel that counts as a page swipe rather than a tap


class LateralDebugMici(Widget):
  """
  Full-screen lateral steering angle trend for MICI.
  Two series: Desired (carControl.actuators.steeringAngleDeg) and
  Actual (carState.steeringAngleDeg). Tap anywhere to dismiss.
  """

  def __init__(self, back_callback):
    super().__init__()
    # Any tap on this widget pops back to the menu, except taps on the angle-factor adjuster
    self._back_callback = back_callback
    self._adjuster = self._child(AngleFactorAdjuster(compact=True))
    self._adjuster_rect = rl.Rectangle(0, 0, 0, 0)

    self._graph = TimeSeriesGraph(
      config=GraphConfig(
        title="Steering Angle",
        y_unit="°",
        max_data_points=_MAX_DATA_POINTS,
        min_scale=5.0,
        # Same 0.4x shrink applied to the legend text below.
        title_font_size=21,
        axis_font_size=16,
        # Lift the Desired/Actual legend clear of the "tap to close" hint below the graph,
        # while staying below the x-axis time labels.
        legend_y_offset=-20,
        # MICI's screen is smaller than TICI's -- half-size beads so they don't overwhelm the line.
        marker_radius=4.5,
      ),
      series=[
        GraphSeries("Desired", DebugColors.DESIRED_GREEN, fill_alpha=25),
        GraphSeries("Actual",  DebugColors.ACTUAL_YELLOW,  fill_alpha=25, beaded=True),
      ]
    )
    self._accel_graph = TimeSeriesGraph(
      config=GraphConfig(
        title="Acceleration (m/s²)",
        y_unit="",
        max_data_points=_MAX_DATA_POINTS,
        min_scale=1.0,
        title_font_size=21,
        axis_font_size=16,
        legend_y_offset=-20,
        marker_radius=4.5,
      ),
      series=[
        GraphSeries("Desired", DebugColors.DESIRED_GREEN, fill_alpha=25),
        GraphSeries("Actual", DebugColors.ACTUAL_YELLOW, fill_alpha=25, beaded=True),
      ]
    )
    self._graphs = [self._graph, self._accel_graph]
    self._page = 0
    self._press_pos: tuple[float, float] | None = None
    self._swiped = False
    self._last_push_time = 0.0

  def show_event(self):
    super().show_event()
    device.set_override_interactive_timeout(_DEBUG_TIMEOUT_S)

  def hide_event(self):
    super().hide_event()
    device.set_override_interactive_timeout(None)

  def _update_state(self):
    sm = ui_state.sm
    if sm is None:
      return
    now = time.monotonic()
    if now - self._last_push_time < _DATA_PUSH_INTERVAL:
      return
    desired = 0.0
    actual = 0.0
    desired_accel = 0.0
    actual_accel = 0.0
    try:
      if sm.valid.get('carControl', False):
        desired = sm['carControl'].actuators.steeringAngleDeg
      if sm.valid.get('carState', False):
        actual = sm['carState'].steeringAngleDeg
      if sm.valid.get('carState', False):
        actual_accel = sm['carState'].aEgo
      if sm.valid.get('longitudinalPlan', False):
        accels = list(sm['longitudinalPlan'].accels)
        if accels:
          desired_accel = accels[0]
      self._graph.push_data([desired, actual])
      self._accel_graph.push_data([desired_accel, actual_accel])
      self._last_push_time = now
    except (KeyError, AttributeError, ValueError):
      pass

  def _handle_mouse_event(self, mouse_event):
    super()._handle_mouse_event(mouse_event)
    if mouse_event.left_pressed:
      self._press_pos = (mouse_event.pos.x, mouse_event.pos.y)
      self._swiped = False
    elif mouse_event.left_released and self._press_pos is not None:
      dx = mouse_event.pos.x - self._press_pos[0]
      dy = mouse_event.pos.y - self._press_pos[1]
      if abs(dx) >= _SWIPE_MIN_PX and abs(dx) > abs(dy):
        self._page = max(0, min(len(self._graphs) - 1, self._page + (1 if dx < 0 else -1)))
        self._swiped = True
      self._press_pos = None

  def _handle_mouse_release(self, mouse_pos):
    if self._swiped:
      self._swiped = False
      return
    if self._page == 0 and rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), self._adjuster_rect):
      return
    self._back_callback()

  def _render(self, rect: rl.Rectangle):
    # Solid background so camera feed doesn't bleed through
    rl.draw_rectangle(int(rect.x), int(rect.y), int(rect.width), int(rect.height),
                      rl.Color(15, 15, 20, 255))

    # Graph fills the whole screen — title, axes, legend are all drawn inside.
    # The legend is lifted via legend_y_offset so it doesn't overlap "tap to close" below.
    self._graphs[self._page].render(rect)

    # Page dots at the bottom right, the active one filled
    for i in range(len(self._graphs)):
      cx = rect.x + rect.width - 24 - (len(self._graphs) - 1 - i) * 18
      cy = rect.y + rect.height - 26
      if i == self._page:
        rl.draw_circle(int(cx), int(cy), 6, rl.Color(200, 200, 200, 220))
      else:
        rl.draw_circle(int(cx), int(cy), 6, rl.Color(80, 80, 80, 200))

    if self._page != 0:
      return

    # Angle-factor adjuster overlaps the graph's right edge (angle mode only)
    adjuster_w = _ADJUSTER_WIDTH if self._adjuster.is_visible else 0
    self._adjuster_rect = rl.Rectangle(rect.x + rect.width - adjuster_w - _ADJUSTER_MARGIN_RIGHT,
                                       rect.y + _ADJUSTER_MARGIN_TOP,
                                       adjuster_w, rect.height - _ADJUSTER_MARGIN_TOP)
    self._adjuster.render(self._adjuster_rect)

    # Small dismiss hint at bottom-left, outside graph legend area
    font = gui_app.font(FontWeight.NORMAL)
    rl.draw_text_ex(font, "tap to close",
                    rl.Vector2(rect.x + 20, rect.y + rect.height - 40),
                    30, 0, rl.Color(110, 110, 110, 180))
