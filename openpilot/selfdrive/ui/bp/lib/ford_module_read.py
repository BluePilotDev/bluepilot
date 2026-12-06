from openpilot.bluepilot.system.ford_reads import runner
from openpilot.selfdrive.ui.ui_state import ui_state


def blocker() -> str | None:
  brand = str(ui_state.CP.brand) if ui_state.CP is not None else ""
  services = ["carState", "selfdriveState", "selfdriveStateSP", "pandaStates"]
  ready = ui_state.sm.all_alive(services) and ui_state.sm.all_valid(services)
  return runner.blocker(brand, ready, ui_state.started, ui_state.engaged, ui_state.sm["carState"])
