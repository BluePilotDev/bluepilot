"""BluePilot: the comma four's offroad alerts with BluePilot's version in the update alert. Upstream's says "sunnypilot
<version> (<date>) is ready to install" from updated's description, whose version is sunnypilot's, and points at comma's
blog for the notes. This one names the new build's BluePilot version (its BPVERSION, update_notes.new_bp_version)."""
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import update_notes
from openpilot.selfdrive.ui.mici.layouts.offroad_alerts import MiciOffroadAlerts

UPDATE_ALERT = "UpdateAvailable"


def update_text(description: str, bp_version: str) -> str:
  """The update alert's text for updated's new description and the new build's BluePilot version."""
  _, _, _, date = hc.version_parts(description)
  name = f"BluePilot {bp_version}" if bp_version else "A new BluePilot build"
  when = f" ({date})" if date else ""
  return f"Update available. {name}{when} is ready to install. Tap to update."


class MiciOffroadAlertsBP(MiciOffroadAlerts):
  def _refresh(self, pending_params: dict) -> int:
    count = super()._refresh(pending_params)
    alert = next((a for a in self.sorted_alerts if a.key == UPDATE_ALERT), None)
    if alert is not None and alert.visible:
      description = pending_params.get("UpdaterNewDescription") or ""
      alert.text = update_text(description, update_notes.new_bp_version(description))
    return count
