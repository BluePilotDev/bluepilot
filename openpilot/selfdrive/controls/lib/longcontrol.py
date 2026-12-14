import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState
# BluePilot: bleed rate (m/s^2/s) for a positive integral during mild negative targets; strong braking zeroes immediately
POS_INTEGRAL_BLEED_RATE = 2.0
# End BluePilot


def long_control_state_trans(CP_SP, active, long_control_state,
                             should_stop, brake_pressed, cruise_standstill):
  # Gas Interceptor
  cruise_standstill = cruise_standstill and not CP_SP.enableGasInterceptor

  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.pid:
      if should_stop:
        long_control_state = LongCtrlState.stopping

  return long_control_state

class LongControl:
  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    # BluePilot: opt-in 2-pole Smith reference model for Ford openpilot longitudinal (FordSmithLong)
    from openpilot.common.bluepilot import is_bluepilot
    self._smith_long = None
    if is_bluepilot():
      from openpilot.bluepilot.selfdrive.controls.smith_long_bp import make_smith_long
      self._smith_long = make_smith_long(CP)
    # End BluePilot

  def reset(self):
    self.pid.reset()

  def update(self, active, CS, a_target, should_stop, accel_limits):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    self.long_control_state = long_control_state_trans(self.CP_SP, active, self.long_control_state,
                                                       should_stop, CS.brakePressed,
                                                       CS.cruiseState.standstill)
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.
      # BluePilot: track live aEgo while off for bumpless Smith entry
      if self._smith_long is not None:
        self._smith_long.on_inactive(CS.aEgo)
      # End BluePilot

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        # TODO: can we just go straight to stopAccel?
        output_accel -= 1.0 * DT_CTRL  # m/s^2/s while trying to stop
      # BluePilot: hold 0.0 m/s^2 on Explorer during post-override standstill release and track live aEgo
      if self._smith_long is not None:
        if self._smith_long.hold_post_override(self.CP.carFingerprint, should_stop, CS.cruiseState.standstill, self.last_output_accel):
          output_accel = 0.0
        self._smith_long.on_inactive(CS.aEgo)
      # End BluePilot
      self.reset()

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      # BluePilot: use Smith disturbance-only error (a_pred - CS.aEgo) while keeping feedforward undelayed,
      # and drop/bleed a wound-up positive integral while the plan asks to slow down
      if self._smith_long is not None:
        error = self._smith_long.pid_error(a_target, CS.aEgo, accel_limits, DT_CTRL)
        if a_target < 0.0:
          if self.pid.i > 0.0:
            if a_target <= -0.20 or error < 0.0:
              self.pid.i = 0.0
            else:
              self.pid.i = max(0.0, self.pid.i - POS_INTEGRAL_BLEED_RATE * DT_CTRL)
          if a_target <= -0.10:
            self.pid.pos_limit = 0.0
      # End BluePilot
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
