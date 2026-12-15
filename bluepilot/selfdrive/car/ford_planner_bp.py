"""Use live stock ACC inputs and only consider targets the car can follow."""
from openpilot.cereal import custom

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource


def make_ford_planner_sp(CP, CP_SP) -> "FordPlannerSPHelper | None":
  """Return a FordPlannerSPHelper for Ford vehicles only; None for all other brands."""
  if getattr(CP, "brand", "") != "ford":
    return None
  return FordPlannerSPHelper(CP, CP_SP)


class FordPlannerSPHelper:
  """Ford-only LongitudinalPlannerSP helper: raw stock-ACC inputs and runtime SCC-V/M gating."""

  def __init__(self, CP, CP_SP):
    self.openpilot_longitudinal = bool(CP.openpilotLongitudinalControl)
    self.scc_available = bool(CP.openpilotLongitudinalControl or not CP_SP.pcmCruiseSpeed)

  def resolve_inputs(self, CS, v_ego: float, a_ego: float) -> tuple[float, float]:
    """Use live car speed/accel under stock ACC where openpilot's v_desired_filter can drift."""
    if not self.openpilot_longitudinal:
      return getattr(CS, "vEgo", v_ego), getattr(CS, "aEgo", a_ego)
    return v_ego, a_ego

  def filter_targets(self, targets: dict) -> None:
    """Drop SCC-V/M candidates when neither openpilot longitudinal nor ICBM can actuate them."""
    if not self.scc_available:
      targets.pop(LongitudinalPlanSource.sccVision, None)
      targets.pop(LongitudinalPlanSource.sccMap, None)
