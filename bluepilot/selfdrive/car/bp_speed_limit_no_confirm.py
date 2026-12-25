"""BluePilot: "Apply Speed Limits Without Confirming", a setting for a Ford with ICBM on, where openpilot keeps the set
speed and ICBM presses Set+/Set- until the car's matches it: on Ford's own ACC, and under openpilot longitudinal
(bp_icbm_op_long.py, BluePilotDev/bluepilot#344). Off by default.

Speed Limit Assist asks for a +/- press before it takes a limit. With this setting on it takes each new limit at once,
at any speed, up as well as down, the way Ford's own speed-sign cruise does. The driver still has the last word: a
Set+/Set- press holds the driver's set speed until another limit is posted, also through a brake and a resume.

speed_limit_assist.py calls update_state_machine() in place of its own state machine while the setting is on. There is
no prompt here (preActive), so the states are disabled, inactive (the set speed stays as it is) and active (the limit
is the set speed). The cruise helper writes the limit into openpilot's set speed when the state turns active and when
the limit changes while active (cruise_ext.py), and ICBM walks the cluster to it."""
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers import get_minimum_set_speed
from openpilot.bluepilot.selfdrive.car.bp_cluster_set_speed import follows_cluster

PARAM = "BPSpeedLimitNoConfirm"
TITLE = "Apply Speed Limits Without Confirming"
DESCRIPTION = ("With Speed Limit Assist: a new speed limit becomes the set speed without a +/- press, also when it is higher, " +
               "so a wrong map or sign reading can speed the car up. A +/- press holds your own speed until the next limit.")

State = custom.LongitudinalPlanSP.SpeedLimit.AssistState
ACTIVE = (State.active, State.adapting)
ENGAGE_GUARD = 0.5  # s after an engage or a set speed change right after it, as in speed_limit_assist.py
WRITE_SETTLE = 0.5  # s for the set speed to show a written limit; bp_cluster_set_speed.py follows a press for 0.2 s after it
SAME_LIMIT_GAP = 60.  # s without a posted limit after which the same limit counts as a new one
V_CRUISE_MAX = 145.  # km/h, selfdrive/car/cruise.py


def available(CP, has_icbm: bool) -> bool:
  """Whether the settings show it: a Ford with ICBM on, with or without openpilot longitudinal."""
  return CP is not None and CP.brand == "ford" and CP.pcmCruise and has_icbm


def applies(CP, CP_SP) -> bool:
  """Whether a drive can use it: ICBM moves this Ford's set speed. The same cars whose target follows the cluster
  through a driver's press (bp_cluster_set_speed.py), which the wait after a write here counts on."""
  return follows_cluster(CP, CP_SP)


def same(a: float, b: float | None) -> bool:
  """One limit, whichever source gave it: closer than any two posted limits."""
  return b is not None and abs(a - b) < 0.5  # m/s


class SpeedLimitNoConfirm:
  def __init__(self):
    self.on = False
    self.reset()

  def reset(self) -> None:
    self.own_write_conv = None  # the set speed the cruise helper's last write shows
    self.settling = 0           # samples left for that write to show and stay
    self.shown = 0              # samples in a row it has shown
    self.write_again = False    # the write was lost to a press that was still being followed: once more
    self.retried = False
    self.last_limit = 0.        # the limit last posted, m/s
    self.gap = 0                # samples since a limit was posted
    self.overridden = None      # the limit the driver pressed away from
    self.engaged = 0            # samples since the engage

  def read_params(self, params) -> None:
    self.on = params.get_bool(PARAM)
    if not self.on:
      self.reset()

  @staticmethod
  def written_kph(sla) -> float:
    """The limit as the cruise helper stores it: tenths of a km/h, between its lowest and highest set speed."""
    return min(max(round(sla._speed_limit_final_last * CV.MS_TO_KPH, 1), get_minimum_set_speed(sla.is_metric)), V_CRUISE_MAX)

  def v_target(self, sla) -> float:
    """The limit in m/s, as stored: the raw limit beside the stored one can round to different whole mph for ICBM
    (65 mph plus 10%: 71.49999 against 71.52). A limit outside the helper's range is followed as it is."""
    stored = round(sla._speed_limit_final_last * CV.MS_TO_KPH, 1)
    return stored * CV.KPH_TO_MS if stored == self.written_kph(sla) else sla._speed_limit_final_last

  def _track_limits(self, sla) -> tuple[bool, bool]:
    """Whether a limit is posted now, not only kept from before, and whether it is new."""
    limit = sla._speed_limit if sla._has_speed_limit else 0.
    posted = limit > 0
    new = posted and sla.speed_limit_changed
    self.gap = 0 if posted else self.gap + 1
    if self.gap > SAME_LIMIT_GAP / DT_MDL or (new and not same(limit, self.overridden)):
      self.overridden = None
    if posted:
      self.last_limit = limit
    return posted, new

  def _press_holds(self, sla) -> None:
    sla.state = State.inactive
    self.overridden = self.last_limit
    self.write_again = False

  def update_state_machine(self, sla) -> tuple[bool, bool]:
    sla.long_engaged_timer = max(0, sla.long_engaged_timer - 1)
    sla.pre_active_timer = 0
    posted, new = self._track_limits(sla)
    can_take = posted and not same(sla._speed_limit, self.overridden)  # not one the driver has already pressed away from
    changed = sla.v_cruise_cluster_changed
    lower = sla.speed_limit_final_last_conv < sla.v_cruise_cluster_conv
    own_write = self.own_write_conv is not None and sla.v_cruise_cluster_conv == self.own_write_conv

    if not sla.long_enabled or not sla.enabled:
      sla.state = State.disabled
      self.engaged = 0

    elif sla.state == State.disabled:
      self.engaged += 1
      if changed and self.engaged > ENGAGE_GUARD / DT_MDL:
        self._press_holds(sla)  # the car's own set speed has long shown: this is the driver's
      elif not sla.long_enabled_prev or changed:
        sla.long_engaged_timer = int(ENGAGE_GUARD / DT_MDL)
      elif sla.long_engaged_timer <= 0:
        # a limit kept from an earlier road does not move the set speed at an engage: nobody is asked about it here
        sla.state = State.active if can_take else State.inactive

    elif sla.state in ACTIVE:
      if posted and sla.speed_limit_final_last_conv != sla.prev_speed_limit_final_last_conv:
        if changed and not own_write and not lower:
          self._press_holds(sla)  # a higher limit does not override a press on the same sample; else the helper writes it
      elif self.settling > 0:
        # a press still being followed puts the cluster's set speed back over the write. Shown twice in a row it stays
        self.shown = self.shown + 1 if own_write else 0
        self.settling = 0 if self.shown >= 2 else self.settling - 1
        if self.settling == 0 and self.shown == 0:
          if self.retried:
            self._press_holds(sla)
          sla.state = State.inactive
          self.write_again = self.retried = not self.retried
      elif changed:
        self._press_holds(sla)

    elif can_take and (self.write_again or new or sla.state == State.preActive):  # preActive: turned on with a prompt showing
      if changed and not lower:
        self._press_holds(sla)
      else:
        sla.state = State.active
    else:
      if changed and self.gap <= SAME_LIMIT_GAP / DT_MDL and self.last_limit > 0:
        # a press with no limit taken is a press away from the last one posted, also in a short gap in the data
        self.overridden = self.last_limit
      sla.state = State.inactive
      self.write_again = False

    # the cruise helper writes the limit on this sample: what the set speed will show for it
    if sla.state in ACTIVE and (sla._state_prev not in ACTIVE or sla.speed_limit_final_last_conv != sla.prev_speed_limit_final_last_conv):
      speed_conv = CV.MS_TO_KPH if sla.is_metric else CV.MS_TO_MPH
      self.own_write_conv = round(self.written_kph(sla) * CV.KPH_TO_MS * speed_conv)
      self.settling, self.shown = int(WRITE_SETTLE / DT_MDL), 0
      self.retried, self.write_again = self.write_again, False
    return sla.state in ACTIVE, sla.state in ACTIVE
