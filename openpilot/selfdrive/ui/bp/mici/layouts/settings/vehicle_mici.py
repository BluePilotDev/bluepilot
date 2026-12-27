"""BluePilot MICI: Vehicle settings panel — vehicle picker, pinion yaw sensor, car GPS, DC charge screen, 12V battery limit, Report Firmware
Status (Fords only). The cluster's BlueCruise display is on the BlueCruise Emulation panel (bluecruise_mici.py)."""

import threading
from collections.abc import Callable

from openpilot.bluepilot.system.car_gps_bp import car_gps_supported
from openpilot.bluepilot.system.fw_status import report as fw_status_report
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.bp.lib.vehicle_support import (cabin_brightness_supported, canfd_radar_supported, dc_charge_supported,
                                                            wheel_alerts_supported)
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigMultiParamToggleBP, BigParamControlBP
from openpilot.selfdrive.ui.bp.mici.widgets.floatbutton import BigParamFloatControl
from openpilot.selfdrive.ui.bp.mici.widgets.vehicle_select_mici import (VEHICLE_ICON, VEHICLE_ICON_SIZE, VehicleMakeSelectMici,
                                                                         load_car_platforms, vehicle_status_text)
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog, SettingDescriptionDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.bluepilot.selfdrive.car.ford_lateral_support import tuning_grayed
from openpilot.selfdrive.ui.bp.mici.layouts.settings.lateral_mici import show_restart_notice
from openpilot.system.ui.widgets.scroller import NavScroller

FW_REPORT_ICON = "icons_mici/settings/device/info.png"
# What a report holds, the comma 3X button's confirmation text; here it opens on a long press, as setting descriptions do.
FW_REPORT_DETAILS = ("Sends this car's steering module part numbers, the other modules' software numbers, the fingerprint, " +
                     "the first 12 characters of the VIN (not the serial number) and this device's dongle ID to the " +
                     "BluePilot developers, to check them against BluePilot's firmware tuning tables. The car must have " +
                     "been on since the device started.")
FW_REPORT_HINT = "hold to see what's sent"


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
    # At night the screen follows the dash dimmer (bp/lib/cabin_brightness.py)
    self.cabin_brightness = BigParamControlBP("Match Dash Brightness", "BPCabinBrightness")
    self.cabin_brightness.set_enabled(lambda: cabin_brightness_supported(ui_state.CP))
    # The steering wheel shakes for openpilot's alerts (opendbc wheel_alert_ext.py)
    self.wheel_alerts = BigParamControlBP("Shake Wheel for Alerts", "send_wheel_vibration_alerts")
    self._wheel_alerts_supported = True
    self.wheel_alerts.set_enabled(lambda: self._wheel_alerts_supported)
    # The dash's hands-on-wheel chime for openpilot's critical alerts (opendbc hud_ext.py)
    self.alert_chime = BigParamControlBP("Dash Chime for Alerts", "send_cluster_alert_chime")
    self.alert_chime.set_enabled(lambda: self._wheel_alerts_supported)
    # F-150 Lightning only: the charge screen while it DC charges in Park (bluepilot/selfdrive/dc_charge). "can + obd" also
    # reads the charge module over the OBD-II port (optional comma power), with BluePilot offroad for the charge
    self.dc_charge_screen = BigMultiParamToggleBP("DC Charge Screen", "BPDcChargeMode", ["off", "can", "can + obd"])
    self.dc_charge_screen.set_enabled(lambda: dc_charge_supported(ui_state.CP))
    # Ford Radar Leads: the CAN FD front radar's own leads (opendbc radar_canfd.py). Read at car start: changed offroad
    # only; grayed with a note on a car that can't use it (vehicle_support.py)
    self.canfd_radar_leads = BigParamControlBP("Ford Radar Leads", "FordPrefCanFdRadarLeads")
    self._radar_supported = True
    self.canfd_radar_leads.set_enabled(lambda: self._radar_supported and ui_state.is_offroad())
    self.vbatt_pause_charging = BigParamFloatControl("12V Battery Limit", "vbatt_pause_charging", min=11.0, max=14.0, step=0.1)

    # Report Firmware Status: the steering module's part numbers to the BluePilot developers (fw_status/report.py), the
    # comma 4 twin of the comma 3X button. Fords only; the send runs on its own thread and its outcome opens a dialog.
    self._fw_report_thread: threading.Thread | None = None
    self._fw_report_result: tuple[bool, str] | None = None
    self.fw_report_btn = BigButtonBP(tr("Report Firmware Status"), tr(FW_REPORT_HINT))
    self.fw_report_btn.set_click_callback(self._report_fw_status)
    self.fw_report_btn.set_long_press_callback(
      lambda: gui_app.push_widget(SettingDescriptionDialog(tr("Report Firmware Status"), tr(FW_REPORT_DETAILS))))
    self.fw_report_btn.set_enabled(lambda: self._fw_report_thread is None)
    self.fw_report_btn.set_visible(self._is_ford)

    self._scroller.add_widgets([
      self.select_vehicle_btn,
      self.clear_vehicle_btn,
      self.steer_angle_curvature,
      self.car_gps,
      self.cabin_brightness,
      self.wheel_alerts,
      self.alert_chime,
      self.dc_charge_screen,
      self.canfd_radar_leads,
      self.vbatt_pause_charging,
      self.fw_report_btn,
    ])

    self._refresh_toggles = (
      ("FordPrefSteerAngleCurvature", self.steer_angle_curvature),
      ("BPCarGps", self.car_gps),
      ("BPCabinBrightness", self.cabin_brightness),
      ("send_wheel_vibration_alerts", self.wheel_alerts),
      ("send_cluster_alert_chime", self.alert_chime),
      ("FordPrefCanFdRadarLeads", self.canfd_radar_leads),
    )

    ui_state.add_offroad_transition_callback(self._update_toggles)

  @staticmethod
  def _pinion_yaw_sensor_supported() -> bool:
    return ui_state.CP is None or ui_state.CP.carFingerprint != "FORD_EDGE_MK2"

  @staticmethod
  def _is_ford() -> bool:
    return ui_state.CP is not None and str(ui_state.CP.brand) == "ford"

  def show_event(self):
    super().show_event()
    self._update_toggles()
    if self._fw_report_thread is None:  # back to what it sends, after a past send's "sent" / "not sent"
      self.fw_report_btn.set_value(tr(FW_REPORT_HINT))

  def _update_toggles(self):
    ui_state.update_params()
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
    self.dc_charge_screen._load_value()
    self.steer_angle_curvature.set_value("" if ui_state.is_offroad() else "Offroad only")
    self._wheel_alerts_supported = wheel_alerts_supported(ui_state.CP)
    for item in (self.wheel_alerts, self.alert_chime):
      item.set_value("" if self._wheel_alerts_supported else tr("not supported on this vehicle"))
    self._radar_supported = canfd_radar_supported(ui_state.CP)
    if not self._radar_supported:
      self.canfd_radar_leads.set_value(tr("not supported on this vehicle"))
    else:
      self.canfd_radar_leads.set_value("" if ui_state.is_offroad() else "Offroad only")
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

  def _report_fw_status(self):
    """Confirm, then send on a thread; _update_state opens the outcome's dialog."""
    if self._fw_report_thread is not None:
      return

    def run():
      self._fw_report_result = fw_status_report.report_now()

    def start():
      if self._fw_report_thread is None:
        self._fw_report_result = None
        self.fw_report_btn.set_value(tr("sending..."))
        self._fw_report_thread = threading.Thread(target=run, name="bp_fw_status_report", daemon=True)
        self._fw_report_thread.start()

    # What's sent opens on a long press (FW_REPORT_DETAILS); the slider only has room for a short phrase.
    gui_app.push_widget(BigConfirmationDialog(f"{tr('slide to send')}\n{tr('firmware status')}",
                                              gui_app.texture(FW_REPORT_ICON, 64, 64), confirm_callback=start))

  def _check_fw_report_done(self):
    """On the UI thread: when the send has finished, show what happened."""
    thread = self._fw_report_thread
    if thread is None or thread.is_alive():
      return
    self._fw_report_thread = None
    ok, message = self._fw_report_result or (False, "Not sent: the report stopped unexpectedly.")
    self.fw_report_btn.set_value(tr("sent") if ok else tr("not sent"))
    if ok:
      gui_app.push_widget(BigDialog(tr("sent"), tr("thank you!")))
    else:
      gui_app.push_widget(SettingDescriptionDialog(tr("not sent"), message))

  def _update_state(self):
    super()._update_state()
    self._check_fw_report_done()
