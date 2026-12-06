"""BluePilot (bp-full): openpilot's lane change on the cluster's BlueCruise lane-change display (CAN FD, 0x4D6).

Decoded from a stock BlueCruise F-150: LaneChgStat_D_Dsply is 4 ready, 5/6 left/right pending, 7/8 left/right
changing, then 0 for ~50 ms before ready. While openpilot steers the camera sends 0 (nothing shown). The panda
blocks the camera's frame, so it is relayed: unchanged, or with openpilot's lane change while it steers.
"""
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.values import CarControllerParams, FordFlags
from opendbc.sunnypilot.car.ford.bluepilot.published import published_bool

# Safety param bit (ford.h): the panda blocks the camera's 0x4D6 only with it, so with it off the camera's own
# frames reach the cluster and BluePilot sends nothing. Set at car init, so the settings take effect after a restart.
FORD_SAFETY_BP_LANE_CHANGE_UI = 0x4000

# setting: its default when the host doesn't publish it (a missing setting is off); used only with send_hands_free_cluster_msg
LANE_CHANGE_PARAMS = {
  "BPLaneChangeCluster": False,
}
# the car-init settings behind the safety bit
STARTUP_PARAMS = {"send_hands_free_cluster_msg": False, **LANE_CHANGE_PARAMS}

# openpilot's desire_helper.LANE_CHANGE_SPEED_MIN. Its other gates (auto lane change off, blinker pause) aren't
# published to car code, so ready means openpilot is steering fast enough, not that a lane change is allowed.
LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS

# cereal log.LaneChangeState / log.LaneChangeDirection
PRE_LANE_CHANGE = 1
CHANGING_STATES = (2, 3)        # laneChangeStarting, laneChangeFinishing
LEFT, RIGHT = 1, 2

# LaneChgStat_D_Dsply
OFF = 0
READY = 4
PENDING = {LEFT: 5, RIGHT: 6}
CHANGING = {LEFT: 7, RIGHT: 8}
CLEAR_FRAMES = 5                # 100 Hz frames of 0 after a change, as stock


def apply_lane_change_safety_param(CP, params_dict: dict) -> None:
  """Called from setup_interfaces at car init: the safety bit, on a CAN FD Ford with both settings on."""
  if CP.brand != "ford" or not CP.flags & FordFlags.CANFD:
    return
  if all(params_dict.get(key, default) in (True, 1, b"1", "1") for key, default in STARTUP_PARAMS.items()):
    CP.safetyConfigs[-1].safetyParam |= FORD_SAFETY_BP_LANE_CHANGE_UI


def display_state(lc_state: int, lc_dir: int, available: bool) -> int:
  if lc_state == PRE_LANE_CHANGE and lc_dir in PENDING:
    return PENDING[lc_dir]
  if lc_state in CHANGING_STATES and lc_dir in CHANGING:
    return CHANGING[lc_dir]
  return READY if available else OFF


class LaneChangeUi:
  def __init__(self):
    self.last_state = OFF
    self.clear_frames = 0
    self.values_last = None

  def display(self, lc_state: int, lc_dir: int, v_ego: float) -> int:
    state = display_state(lc_state, lc_dir, v_ego >= LANE_CHANGE_SPEED_MIN)
    if self.last_state in CHANGING.values() and state in (READY, OFF):
      self.clear_frames = CLEAR_FRAMES
    self.last_state = state
    if self.clear_frames > 0:
      self.clear_frames -= 1
      return OFF
    return state

  def update(self, hands_free: bool, CC, CC_SP, CS, packer, CAN, frame: int) -> list:
    stock = CS.bp.lane_change_disp_stock
    if stock is None:  # a CAN Ford, or no camera frame yet
      return []

    values = stock
    if hands_free and CC.latActive and published_bool(CC_SP, "BPLaneChangeCluster", LANE_CHANGE_PARAMS):
      li = CC_SP.lateralInputs
      # invalid inputs read as no lane change: hold what the cluster shows until they are valid again
      state = self.display(li.laneChangeState, li.laneChangeDirection, CS.out.vEgo) if li.valid else self.last_state
      values = {**stock, "LaneChgStat_D_Dsply": state, "LaneChgStat2_D_Dsply": state}
    else:
      self.last_state = OFF
      self.clear_frames = 0

    # 1 Hz and on change, as the camera sends it
    if (frame % CarControllerParams.LKAS_UI_STEP) == 0 or values != self.values_last:
      self.values_last = values
      return [packer.make_can_msg("LaneChange_Disp", CAN.main, values)]
    return []
