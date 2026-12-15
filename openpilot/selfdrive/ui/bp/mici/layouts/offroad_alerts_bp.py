"""The comma four's offroad alerts with the comma 3X's Excessive Actuation acknowledge.

selfdrived sets Offroad_ExcessiveActuation after a drive with excessive actuation, and hardwared keeps the device
offroad while it is set. The comma 3X clears it with an "Acknowledge Excessive Actuation" button
(selfdrive/ui/widgets/offroad_alerts.py); the comma four had no way to clear it. Here a tap on that alert opens a
slide-to-confirm dialog, and the slide removes the param, as the 3X button does.
"""
from openpilot.selfdrive.ui.mici.layouts.offroad_alerts import MiciOffroadAlerts
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr

EXCESSIVE_ACTUATION = "Offroad_ExcessiveActuation"


class MiciOffroadAlertsBP(MiciOffroadAlerts):
  def __init__(self):
    super().__init__()
    # set after upstream's own wiring, so this tap action is the one the alert keeps
    for item in self.alert_items:
      if item.alert_data.key == EXCESSIVE_ACTUATION:
        item.set_click_callback(self._confirm_acknowledge)

  def _confirm_acknowledge(self):
    icon = gui_app.texture("icons_mici/offroad_alerts/red_warning.png", 64, 64)
    gui_app.push_widget(BigConfirmationDialog(tr("slide to\nacknowledge"), icon, self._acknowledge, red=True))

  def _acknowledge(self):
    self.params.remove(EXCESSIVE_ACTUATION)
    # discard any pending background poll that could re-show the alert before the next 5 s read
    self._pending_params = None
    # hide it now rather than at the next 5 s refresh
    for item in self.alert_items:
      if item.alert_data.key == EXCESSIVE_ACTUATION:
        item.alert_data.text = ""
        item.alert_data.visible = False
        item.update_alert_data(item.alert_data)

  def _refresh(self, pending_params: dict) -> int:
    # tell the driver the alert can be tapped: the 3X shows a button, the comma four only the card
    alert = pending_params.get(EXCESSIVE_ACTUATION)
    if alert and alert.get("text"):
      alert = {**alert, "text": alert["text"] + " " + tr("Tap to acknowledge.")}
      pending_params = {**pending_params, EXCESSIVE_ACTUATION: alert}
    return super()._refresh(pending_params)
