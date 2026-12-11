"""BluePilot MICI: Vehicle settings panel — vehicle picker, cluster UI, lane changes on the cluster, car GPS, 12V battery limit."""

from collections.abc import Callable

from openpilot.bluepilot.system.car_gps_bp import car_gps_supported
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.bp.lib.vehicle_support import cluster_display_supported
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigParamControlBP
from openpilot.selfdrive.ui.bp.mici.widgets.floatbutton import BigParamFloatControl
from openpilot.selfdrive.ui.bp.mici.widgets.vehicle_select_mici import (VEHICLE_ICON, VEHICLE_ICON_SIZE, VehicleMakeSelectMici,
                                                                         load_car_platforms, vehicle_status_text)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.bluepilot.selfdrive.car.ford_lateral_support import tuning_grayed
from openpilot.selfdrive.ui.bp.mici.layouts.settings.lateral_mici import show_restart_notice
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
    self.lane_change_cluster = BigParamControlBP("Show Lane Changes on Cluster", "BPLaneChangeCluster")
    self._cluster_supported = True
    self.show_hands_free_ui.set_enabled(lambda: self._cluster_supported)
    self.lane_change_cluster.set_enabled(lambda: self._cluster_supported and self.show_hands_free_ui._checked)
    # Init-time param (read once at car init, mirrored into panda safety); takes effect after restart.
    # FORD_EDGE_MK2's pinion sensor only reports a relative angle -- the safety/control
    # layers already no-op this toggle there, so grey it out too (see values_ext.py
    # FORD_PINION_GEOMETRY_INDEX).
    self.steer_angle_curvature = BigParamControlBP("Use Pinion Yaw Sensor", "FordPrefSteerAngleCurvature",
                                                   toggle_callback=lambda _: show_restart_notice("FordPrefSteerAngleCurvature"))
    # grayed out while Database Tuning (firmware control) steers the car too: it measures on the brake module's yaw rate.
    # Read at car start: changed offroad only, the reason as the value onroad
    self.steer_angle_curvature.set_enabled(lambda: self._pinion_yaw_sensor_supported() and not tuning_grayed(ui_state.params)
                                           and ui_state.is_offroad())
    # Read every few seconds by ubloxd/qcomgpsd, so it applies without a restart
    self.car_gps = BigParamControlBP("Use Car GPS", "BPCarGps")
    self.car_gps.set_enabled(lambda: car_gps_supported(ui_state.CP))
    self.vbatt_pause_charging = BigParamFloatControl("12V Battery Limit", "vbatt_pause_charging", min=11.0, max=14.0, step=0.1)

    self._scroller.add_widgets([
      self.select_vehicle_btn,
      self.clear_vehicle_btn,
      self.show_hands_free_ui,
      self.lane_change_cluster,
      self.steer_angle_curvature,
      self.car_gps,
      self.vbatt_pause_charging,
    ])

    self._refresh_toggles = (
      ("send_hands_free_cluster_msg", self.show_hands_free_ui),
      ("BPLaneChangeCluster", self.lane_change_cluster),
      ("FordPrefSteerAngleCurvature", self.steer_angle_curvature),
      ("BPCarGps", self.car_gps),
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
    self._cluster_supported = cluster_display_supported(ui_state.CP)
    note = "" if self._cluster_supported else tr("not supported on this vehicle")
    self.show_hands_free_ui.set_value(note)
    self.lane_change_cluster.set_value(note)
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
    self.steer_angle_curvature.set_value("" if ui_state.is_offroad() else "Offroad only")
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
