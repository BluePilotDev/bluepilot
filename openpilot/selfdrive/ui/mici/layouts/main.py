import time
import raylib_nb as rl
import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.ui.mici.layouts.home import MiciHomeLayout
from openpilot.selfdrive.ui.mici.layouts.settings.settings import SettingsLayout
from openpilot.selfdrive.ui.mici.layouts.offroad_alerts import MiciOffroadAlerts
from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import AugmentedRoadView
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.selfdrive.ui.mici.layouts.onboarding import OnboardingWindow
from openpilot.selfdrive.ui.body.layouts.onroad import BodyLayout
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller import Scroller
from openpilot.system.ui.lib.application import gui_app

if gui_app.sunnypilot_ui():
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.settings import SettingsLayoutSP as SettingsLayout
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.home import MiciHomeLayoutSP as MiciHomeLayout

# BluePilot: home layout (BluePilot label), offroad alerts (BluePilot's version in the update alert) and onroad view
# (blindspot, complication, brake coloring, power flow),
# after the sunnypilot imports so BluePilot's win
from openpilot.common.bluepilot import is_bluepilot
if is_bluepilot():
  from openpilot.selfdrive.ui.bp.mici.layouts.home import BpMiciHomeLayout as MiciHomeLayout
  from openpilot.selfdrive.ui.bp.mici.layouts.offroad_alerts_bp import MiciOffroadAlertsBP as MiciOffroadAlerts
  from openpilot.selfdrive.ui.bp.mici.onroad.augmented_road_view_bp import MiciAugmentedRoadViewBP as AugmentedRoadView

ONROAD_DELAY = 2.5  # seconds
GREET_IGNITION_OFF_TIME = 60 * 60  # greet again when the car turns on after being off this long


class MiciMainLayout(Scroller):
  def __init__(self):
    super().__init__(snap_items=True, spacing=0, pad=0, scroll_indicator=False, edge_shadows=False)

    self._pm = messaging.PubMaster(['bookmarkButton', 'userBookmark'])

    self._prev_onroad = False
    self._prev_standstill = False
    self._onroad_time_delay: float | None = None
    self._prev_ignition = False
    self._ignition_off_time = time.monotonic()  # home already greets on boot

    # Initialize widgets
    self._home_layout = MiciHomeLayout()
    self._alerts_layout = MiciOffroadAlerts()
    self._settings_layout = SettingsLayout()
    self._car_onroad_layout = AugmentedRoadView(bookmark_callback=self._on_bookmark_clicked)
    self._body_onroad_layout = BodyLayout()

    # Initialize widget rects
    for widget in (self._home_layout, self._alerts_layout, self._settings_layout,
                   self._car_onroad_layout, self._body_onroad_layout):
      # TODO: set parent rect and use it if never passed rect from render (like in Scroller)
      widget.set_rect(rl.Rectangle(0, 0, gui_app.width, gui_app.height))

    self._scroller.add_widgets([
      self._home_layout,
      self._car_onroad_layout,
      self._body_onroad_layout,
    ])
    # BluePilot: the Driving Models page (TICI's home card), right of home, offroad and only with a big model in play
    # (the page decides); tapping it opens the Models settings panel, and if it goes while in view home is shown; if it
    # comes or goes while a page past it is in view (the parked preview), that page stays in view. Added like the others
    # (add_widget wraps its touch callback), then moved from the end to just after home, the first page.
    if is_bluepilot():
      from openpilot.selfdrive.ui.bp.mici.layouts.driving_models_page import DrivingModelsPageMici, keep_page_in_view
      self._models_page = DrivingModelsPageMici()
      self._models_page.set_rect(rl.Rectangle(0, 0, gui_app.width, gui_app.height))
      self._models_page.set_hidden_callback(lambda: self._scroll_to(self._home_layout))
      self._models_page.set_order_callback(lambda joined: keep_page_in_view(self._scroller, self._home_layout, joined))
      models_panel = getattr(self._settings_layout, 'models_panel', None)
      if models_panel is not None:
        self._models_page.set_click_callback(lambda: gui_app.push_widget(models_panel))
      self._scroller.add_widget(self._models_page)
      pages = self._scroller.items
      pages.insert(pages.index(self._home_layout) + 1, pages.pop())
      # the home row's BluePilot, Companion and Big Model shortcuts, as the comma 3X sidebar has them, open these panels;
      # the home's update sheet opens the Software panel
      from openpilot.selfdrive.ui.bp.mici.layouts.home import BpMiciHomeLayout
      if isinstance(self._home_layout, BpMiciHomeLayout):
        self._home_layout.set_shortcut_panels(getattr(self._settings_layout, 'bluepilot_panel', None),
                                              getattr(self._settings_layout, 'software_panel', None))
      # the update alert backs the GitHub SSH key up before an install that flashes AGNOS
      from openpilot.selfdrive.ui.bp.mici.layouts.settings.utilities_mici import guard_update_alert
      guard_update_alert(self._alerts_layout)
    # End BluePilot
    self._scroller.set_reset_scroll_at_show(False)

    # Disable scrolling when onroad is interacting with bookmark
    self._scroller.set_scrolling_enabled(lambda: not self._car_onroad_layout.is_swiping_left())

    # Set callbacks
    self._setup_callbacks()

    gui_app.add_nav_stack_tick(self._handle_transitions)
    gui_app.push_widget(self)
    # BluePilot: receive parked Companion terminal and Wi-Fi approval requests anywhere in the UI, and BP view's bookmark
    # button, which presses this screen's own bookmark (only the UI may publish bookmarks).
    if is_bluepilot():
      from openpilot.selfdrive.ui.bp.widgets.companion_terminal import register_terminal_prompt
      from openpilot.selfdrive.ui.bp.widgets.companion_wifi import register_wifi_prompt
      from openpilot.selfdrive.ui.bp.widgets.companion_bookmark import register_phone_bookmarks
      register_terminal_prompt()
      register_wifi_prompt()
      register_phone_bookmarks(self._on_bookmark_clicked)
    # End BluePilot
    # BluePilot: the F-150 Lightning DC charge screen covers the UI while a DC charge session runs
    if is_bluepilot():
      from openpilot.selfdrive.ui.bp.widgets.dc_charge_screen import register_dc_charge_screen
      register_dc_charge_screen()
    # End BluePilot

    # Start onboarding if terms or training not completed, make sure to push after self
    # BluePilot: offer first-boot pairing, then open the legacy intro after onboarding if still needed
    from openpilot.selfdrive.ui.bp.widgets.companion_intro import push_companion_intro_mici, push_first_boot
    companion_intro = push_companion_intro_mici if is_bluepilot() else None
    self._onboarding_window = OnboardingWindow(lambda: gui_app.pop_widgets_to(self, companion_intro))
    if not self._onboarding_window.completed:
      if not is_bluepilot() or not push_first_boot(self._onboarding_window):
        gui_app.push_widget(self._onboarding_window)
    elif companion_intro is not None:
      companion_intro()
    # End BluePilot

    # initialize correct onroad layout
    self._on_body_changed()

  @property
  def _onroad_layout(self) -> Widget:
    # For scroll_to
    return self._body_onroad_layout if ui_state.is_body else self._car_onroad_layout

  def _setup_callbacks(self):
    self._alerts_layout.set_pairing_callback(self._settings_layout.show_pairing)
    self._home_layout.set_callbacks(
      on_settings=lambda: gui_app.push_widget(self._settings_layout),
      on_alerts=lambda: gui_app.push_widget(self._alerts_layout),
      alert_count_callback=self._alerts_layout.active_alerts,
      alert_icon_callback=self._alerts_layout.highest_severity_icon,
    )
    for layout in (self._car_onroad_layout, self._body_onroad_layout):
      layout.set_click_callback(lambda: self._scroll_to(self._home_layout))

    device.add_interactive_timeout_callback(self._on_interactive_timeout)
    ui_state.add_on_body_changed_callbacks(self._on_body_changed)

  def _scroll_to(self, layout: Widget):
    layout_x = int(layout.rect.x)
    self._scroller.scroll_to(layout_x, smooth=True)

  def _handle_transitions(self):
    # greet when getting in the car after it's been off for a while
    if ui_state.ignition != self._prev_ignition:
      self._prev_ignition = ui_state.ignition
      if not ui_state.ignition:
        self._ignition_off_time = time.monotonic()
      elif time.monotonic() - self._ignition_off_time > GREET_IGNITION_OFF_TIME:
        self._home_layout.play_wake_animation()

    # Don't pop if onboarding
    if gui_app.widget_in_stack(self._onboarding_window):
      return

    if ui_state.started != self._prev_onroad:
      self._prev_onroad = ui_state.started

      # onroad: after delay, pop nav stack and scroll to onroad
      # offroad: immediately scroll to home, but don't pop nav stack (can stay in settings)
      if ui_state.started:
        self._onroad_time_delay = rl.get_time()
      else:
        self._onroad_time_delay = None
        self._scroll_to(self._home_layout)

    # FIXME: these two pops can interrupt user interacting in the settings
    if self._onroad_time_delay is not None and rl.get_time() - self._onroad_time_delay >= ONROAD_DELAY:
      gui_app.pop_widgets_to(self, lambda: self._scroll_to(self._onroad_layout))
      self._onroad_time_delay = None

    # When car leaves standstill, pop nav stack and scroll to onroad
    CS = ui_state.sm["carState"]
    if not CS.standstill and self._prev_standstill:
      gui_app.pop_widgets_to(self, lambda: self._scroll_to(self._onroad_layout))
    self._prev_standstill = CS.standstill

  def _on_interactive_timeout(self):
    # Don't pop if onboarding
    if gui_app.widget_in_stack(self._onboarding_window):
      return

    if ui_state.started:
      # Don't pop if at standstill
      if not ui_state.sm["carState"].standstill:
        gui_app.pop_widgets_to(self, lambda: self._scroll_to(self._onroad_layout))
    else:
      # Screen turns off on timeout offroad, so pop immediately without animation
      gui_app.pop_widgets_to(self, instant=True)
      self._scroll_to(self._home_layout)

  def _on_bookmark_clicked(self):
    for service in ('bookmarkButton', 'userBookmark'):
      msg = messaging.new_message(service, valid=True)
      self._pm.send(service, msg)

  def _on_body_changed(self):
    self._car_onroad_layout.set_visible(not ui_state.is_body)
    self._body_onroad_layout.set_visible(bool(ui_state.is_body))
