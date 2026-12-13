"""BluePilot: comma 3X Models settings panel with the Ford Steer Delay by Speed (BPSpeedDelay) toggle."""
from openpilot.bluepilot.selfdrive.modeld.speed_delay import supports_speed_delay
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.models import ModelsLayout
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp


class ModelsLayoutBP(ModelsLayout):
  """ModelsLayout with the Ford-visible Steer Delay by Speed toggle beside the delay controls."""

  def _initialize_items(self):
    super()._initialize_items()
    self.speed_delay_toggle = toggle_item_sp(
      tr("Steer Delay by Speed"),
      tr("Use a speed-dependent steering delay on Ford vehicles (verified stock curve or " +
         "hybrid highway-anchor fallback) in place of a single fixed or live delay. " +
         "Takes effect on the next drive."),
      param="BPSpeedDelay",
    )
    self.items.insert(self.items.index(self.camera_offset), self.speed_delay_toggle)

  def _update_lagd_description(self, lagd_toggle: bool):
    super()._update_lagd_description(lagd_toggle)
    if (ui_state.CP is not None and ui_state.params.get_bool("BPSpeedDelay") and
        supports_speed_delay(ui_state.CP.carFingerprint, ui_state.CP.brand)):
      desc = self.lagd_toggle.description
      desc += f"<br>{tr('Steer Delay by Speed is on: the delay follows vehicle speed in place of this one.')}"
      self.lagd_toggle.set_description(desc)

  def _update_state(self):
    super()._update_state()
    self.speed_delay_toggle.set_visible(
      ui_state.CP is not None and supports_speed_delay(ui_state.CP.carFingerprint, ui_state.CP.brand)
    )
    self.speed_delay_toggle.action_item.set_state(ui_state.params.get_bool("BPSpeedDelay"))
