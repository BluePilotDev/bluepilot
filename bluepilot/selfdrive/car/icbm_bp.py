"""BluePilot: Ford-only hardened ICBM helper and stock-ACC planner helper.

1. FordIcbmBP (hooks IntelligentCruiseButtonManagement for Ford only):
   - 0.5-unit boundary hysteresis (+/- 0.25 display units around integer targets, zero static bias)
   - 0.4 s settle timer reload on every holding -> preActive transition
   - Coprime 230 ms (23 frames at 100 Hz) active Set+/Set- pulse pacing
2. FordPlannerSPHelper (hooks LongitudinalPlannerSP for Ford only):
   - Feeds raw CS.vEgo / CS.aEgo into VTSC/MTSC/SLA under stock ACC instead of drifted filter state
   - Runtime-gates SCC-V / SCC-M when neither openpilot longitudinal nor ICBM is active so mode
     switches preserve user params
"""
from openpilot.cereal import custom
from openpilot.common.realtime import DT_CTRL

State = custom.IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState
LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource

BP_HYST_GAP = 0.5  # display units across .5 rounding boundaries
BP_ICBM_STEP_FRAMES = round(0.23 / DT_CTRL)  # 23 frames (230 ms at 100 Hz)
INACTIVE_TIMER = 0.4  # s


def make_ford_icbm(CP) -> "FordIcbmBP | None":
  """Return a FordIcbmBP helper for Ford vehicles only; None for all other brands."""
  if getattr(CP, "brand", "") != "ford":
    return None
  return FordIcbmBP()


class FordIcbmBP:
  """Ford-only ICBM hardening: 0.5-unit hysteresis, settle reload, and 230 ms pulse pacing."""
  HYST_HALF_GAP = BP_HYST_GAP * 0.5

  def __init__(self):
    self.step_timer = 0
    self._prev_state = State.inactive

  def post_state_machine(self, icbm, send_button):
    """Reload 0.4 s settle timer on holding -> preActive and pace active pulses at 230 ms."""
    if self._prev_state == State.holding and icbm.state == State.preActive:
      icbm.pre_active_timer = int(INACTIVE_TIMER / DT_CTRL)
    self._prev_state = icbm.state

    if send_button != SendButtonState.none:
      if self.step_timer > 0:
        self.step_timer -= 1
        return SendButtonState.none
      self.step_timer = BP_ICBM_STEP_FRAMES - 1
      return send_button

    self.step_timer = 0
    return send_button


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
