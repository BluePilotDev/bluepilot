"""BluePilot: "Apply Speed Limits Without Confirming", a setting for a Ford with ICBM on, where openpilot keeps the set
speed and ICBM presses Set+/Set- until the car's matches it: on Ford's own ACC, and under openpilot longitudinal
(bp_icbm_op_long.py, BluePilotDev/bluepilot#344). Off by default.

Speed Limit Assist asks for a +/- press before it takes a limit. With this setting on it takes each new limit at once,
at any speed, up as well as down, the way Ford's own speed-sign cruise does. The driver still has the last word: a
Set+/Set- press holds the driver's set speed until another limit is posted, also through a brake and a resume.

A second setting keeps the press for the big changes: a limit that would move the set speed by that many mph (km/h)
or more is asked about first, with Speed Limit Assist's own prompt, and a smaller one is taken at once. At its highest
position, the default, nothing is asked.

speed_limit_assist.py calls update_state_machine() in place of its own state machine while the setting is on. The
states are disabled, inactive (the set speed stays as it is), active (the limit is the set speed) and, only for a
change that is asked about, preActive (the prompt shows and the set speed stays as it is). The cruise helper writes
the limit into openpilot's set speed when the state turns active and when the limit changes while active
(cruise_ext.py), and ICBM walks the cluster to it."""
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers import get_minimum_set_speed
from openpilot.bluepilot.selfdrive.car.bp_cluster_set_speed import follows_cluster

PARAM = "BPSpeedLimitNoConfirm"
TITLE = "Apply Speed Limits Without Confirming"
DESCRIPTION = ("With Speed Limit Assist: a new speed limit becomes the set speed without a +/- press, also when it is higher, " +
               "so a wrong map or sign reading can speed the car up. A +/- press holds your own speed until the next limit.")

CONFIRM_PARAM = "BPSpeedLimitConfirmChange"
CONFIRM_TITLE = "Still Confirm A Change Of"
CONFIRM_DESCRIPTION = ("With limits applied without confirming: a limit that would move the set speed by this much or more still " +
                       "asks for a +/- press first. At the highest position nothing is asked.")
CONFIRM_MIN, CONFIRM_STEP = 5, 5  # mph, or km/h on a metric car
CONFIRM_NEVER = 100               # the highest position, and the default: no change is asked about

State = custom.LongitudinalPlanSP.SpeedLimit.AssistState
ACTIVE = (State.active, State.adapting)
ENGAGE_GUARD = 0.5  # s after an engage or a set speed change right after it, as in speed_limit_assist.py
WRITE_SETTLE = 0.5  # s for the set speed to show a written limit; bp_cluster_set_speed.py follows a press for 0.2 s after it
ASK_TIME = 5.  # s the prompt shows, as in speed_limit_assist.py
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
    self.confirm_change = CONFIRM_NEVER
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
    self.asking = False         # the prompt on show is this module's: a change big enough to be asked about

  def read_params(self, params) -> None:
    self.on = params.get_bool(PARAM)
    self.confirm_change = params.get(CONFIRM_PARAM, return_default=True)
    if not self.on:
      self.reset()

  @staticmethod
  def written_kph(sla) -> float:
    """The limit as the cruise helper stores it: tenths of a km/h, between its lowest and highest set speed."""
    return min(max(round(sla._speed_limit_final_last * CV.MS_TO_KPH, 1), get_minimum_set_speed(sla.is_metric)), V_CRUISE_MAX)

  def written_conv(self, sla) -> int:
    """What the set speed shows for that write, in the car's unit."""
    return round(self.written_kph(sla) * CV.KPH_TO_MS * (CV.MS_TO_KPH if sla.is_metric else CV.MS_TO_MPH))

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

  def _take(self, sla) -> None:
    """The limit becomes the set speed, or, if that would move the set speed far enough, the driver is asked first."""
    if self.confirm_change < CONFIRM_NEVER and abs(self.written_conv(sla) - sla.v_cruise_cluster_conv) >= self.confirm_change:
      sla._plus_hold = sla._minus_hold = 0.  # a press from before this prompt does not answer it
      sla.state = State.preActive
      sla.pre_active_timer = int(ASK_TIME / DT_MDL)
      self.asking = True
    else:
      sla.state = State.active

  def update_state_machine(self, sla) -> tuple[bool, bool]:
    sla.long_engaged_timer = max(0, sla.long_engaged_timer - 1)
    sla.pre_active_timer = max(0, sla.pre_active_timer - 1)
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
        if can_take:
          self._take(sla)
        else:
          sla.state = State.inactive

    elif sla.state in ACTIVE:
      if posted and sla.speed_limit_final_last_conv != sla.prev_speed_limit_final_last_conv:
        if changed and not own_write and not lower:
          self._press_holds(sla)  # a higher limit does not override a press on the same sample
        else:
          self._take(sla)         # stays active and the helper writes it, unless it is asked about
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

    elif self.asking and sla.state == State.preActive:
      away = abs(self.written_conv(sla) - sla.v_cruise_cluster_conv) > abs(self.written_conv(sla) - sla.prev_v_cruise_cluster_conv)
      if not can_take:
        sla.state = State.inactive  # the limit went away: nothing is left to ask about
      elif new:
        self._take(sla)             # another limit while the prompt shows: taken if it is near, else asked about afresh
      elif sla._update_non_pcm_long_confirmed_state():
        sla.state = State.active    # a press toward it, or the set speed brought to it by hand
      elif (changed and away) or sla.pre_active_timer <= 0:
        self._press_holds(sla)      # a press away from it, or no answer: the driver's set speed holds against this limit

    elif can_take and (self.write_again or new or sla.state == State.preActive):  # preActive: turned on with a prompt showing
      if changed and not lower:
        self._press_holds(sla)
      elif self.write_again and not new:
        sla.state = State.active    # a write lost to a press, once more: not asked about a second time
      else:
        self._take(sla)
    else:
      if changed and self.gap <= SAME_LIMIT_GAP / DT_MDL and self.last_limit > 0:
        # a press with no limit taken is a press away from the last one posted, also in a short gap in the data
        self.overridden = self.last_limit
      sla.state = State.inactive
      self.write_again = False

    # the cruise helper writes the limit on this sample: what the set speed will show for it
    if sla.state in ACTIVE and (sla._state_prev not in ACTIVE or sla.speed_limit_final_last_conv != sla.prev_speed_limit_final_last_conv):
      self.own_write_conv = self.written_conv(sla)
      self.settling, self.shown = int(WRITE_SETTLE / DT_MDL), 0
      self.retried, self.write_again = self.write_again, False
    self.asking = self.asking and sla.state == State.preActive
    return sla.state in ACTIVE or self.asking, sla.state in ACTIVE
