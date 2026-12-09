"""BluePilot MICI: Vehicle settings panel — vehicle picker, cluster UI, 12V battery limit."""

from collections.abc import Callable

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigParamControlBP
from openpilot.selfdrive.ui.bp.mici.widgets.floatbutton import BigParamFloatControl
from openpilot.selfdrive.ui.bp.mici.widgets.vehicle_select_mici import (VEHICLE_ICON, VEHICLE_ICON_SIZE, VehicleMakeSelectMici,
                                                                         load_car_platforms, vehicle_status_text)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller


class VehicleLayoutMici(NavScroller):
  def __init__(self, back_callback: Callable[[], None] | None = None):
    super().__init__()
    if back_callback is not None:
      self.set_back_callback(back_callback)
    self._params = Params()

    # Vehicle picker: forces the platform (CarPlatformBundle) when fingerprinting gets it wrong or can't tell, as the
    # comma 3X's Vehicle panel does. card.py reads it at car start, so a change made while driving applies offroad.
    self._platforms: dict = {}
    try:
      self._platforms = load_car_platforms()
    except (OSError, ValueError) as e:
      cloudlog.error(f"MICI vehicle: could not load the car list: {e}")
    self._has_manual_vehicle = False
    self.select_vehicle_btn = BigButtonBP(tr("select vehicle"), "", VEHICLE_ICON, icon_size=VEHICLE_ICON_SIZE)
    self.select_vehicle_btn.set_click_callback(self._select_vehicle)
    self.select_vehicle_btn.set_enabled(lambda: bool(self._platforms))
    self.clear_vehicle_btn = BigButtonBP(tr("clear vehicle"), tr("back to auto fingerprint"), VEHICLE_ICON,
                                         icon_size=VEHICLE_ICON_SIZE)
    self.clear_vehicle_btn.set_click_callback(self._clear_vehicle)
    self.clear_vehicle_btn.set_visible(lambda: self._has_manual_vehicle)

    self.show_hands_free_ui = BigParamControlBP("Show BlueCruise UI on Cluster", "send_hands_free_cluster_msg")
    # Init-time param (read once at car init, mirrored into panda safety); takes effect after restart.
    # FORD_EDGE_MK2's pinion sensor only reports a relative angle -- the safety/control
    # layers already no-op this toggle there, so grey it out too (see values_ext.py
    # FORD_PINION_GEOMETRY_INDEX).
    self.steer_angle_curvature = BigParamControlBP("Use Pinion Yaw Sensor", "FordPrefSteerAngleCurvature")
    self.steer_angle_curvature.set_enabled(self._pinion_yaw_sensor_supported)
    self.vbatt_pause_charging = BigParamFloatControl("12V Battery Limit", "vbatt_pause_charging", min=11.0, max=14.0, step=0.1)

    self._scroller.add_widgets([
      self.select_vehicle_btn,
      self.clear_vehicle_btn,
      self.show_hands_free_ui,
      self.steer_angle_curvature,
      self.vbatt_pause_charging,
    ])

    self._refresh_toggles = (
      ("send_hands_free_cluster_msg", self.show_hands_free_ui),
      ("FordPrefSteerAngleCurvature", self.steer_angle_curvature),
    )

    ui_state.add_offroad_transition_callback(self._update_toggles)

  @staticmethod
  def _pinion_yaw_sensor_supported() -> bool:
    return ui_state.CP is None or ui_state.CP.carFingerprint != "FORD_EDGE_MK2"

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
    self._refresh_vehicle()

  def _refresh_vehicle(self):
    self._has_manual_vehicle = bool(ui_state.params.get("CarPlatformBundle"))
    self.select_vehicle_btn.set_value(vehicle_status_text())

  def _select_vehicle(self):
    if self._platforms:
      gui_app.push_widget(VehicleMakeSelectMici(self._platforms, on_stack_done=self._refresh_vehicle))

  def _clear_vehicle(self):
    ui_state.params.remove("CarPlatformBundle")
    cloudlog.info("MICI vehicle: cleared CarPlatformBundle")
    self._refresh_vehicle()
