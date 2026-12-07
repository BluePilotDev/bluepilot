"""Driving scenarios for the UI simulation: each edits the replayed drive's messages for a few seconds to stage a
situation the drive may not have had, such as a lead braking hard, a lane change, a car in the blind spot, an
override or an alert.

The replay calls Player.edit() on every message before sending it. A scenario changes only the fields the UI reads
for that situation; everything else is the logged drive. Between scenarios the drive plays as logged for GAP s. The
drive is shown engaged throughout, as the scenarios assume, unless the replay is asked for the drive as logged.

Frames, as the model and the UI use them: x forward, y right in modelV2; radarState's yRel is left positive.
"""
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from openpilot.cereal import custom, log, messaging

LCS, LCD = log.LaneChangeState, log.LaneChangeDirection
OPState = log.SelfdriveState.OpenpilotState
AlertSize, AlertStatus = log.SelfdriveState.AlertSize, log.SelfdriveState.AlertStatus
MADSState = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventName = log.OnroadEvent.EventName

LANE_W = 3.6  # m between lane lines
GAP = 3.0  # s of the drive as logged between scenarios
LC_WAIT, LC_MOVE, LC_FINISH = 2.0, 3.0, 1.0  # s in each lane change phase
LC_PLAN_X = 45.0  # m ahead where the path reaches the new lane
MPH = 0.44704  # m/s


def smoothstep(u):
  u = np.clip(u, 0.0, 1.0)
  return u * u * (3 - 2 * u)


@dataclass
class Edit:
  """One message to edit: its service, the message (b.<service>), its event builder, the s into the scenario."""
  name: str
  msg: Any  # a capnp builder: its fields depend on the service
  b: Any
  t: float
  extra: list = field(default_factory=list)  # more messages to send now: (service, event builder)


@dataclass(frozen=True)
class Scenario:
  name: str
  title: str  # shown as a small alert while no other alert is up, with the label on
  duration: float
  edit: Callable[[Edit], None]


# ---------- the pieces scenarios are made of ----------

def event_alert(event: int, event_type: str):
  """The alert openpilot shows for an event, from its events table, so the text and style match a real drive."""
  from openpilot.selfdrive.selfdrived.events import EVENT_NAME, EVENTS  # heavy: only when a scenario needs it
  alert: Any = EVENTS[event][event_type]
  if callable(alert):  # a callback picks the alert from the car's state; these only read soft_disable_time
    alert = alert(None, None, None, False, 200, None)
  alert.alert_type = f"{EVENT_NAME[event]}/{event_type}"
  return alert


def show_alert(ss, alert) -> None:
  ss.alertText1, ss.alertText2 = alert.alert_text_1, alert.alert_text_2
  ss.alertStatus, ss.alertSize = alert.alert_status, alert.alert_size
  ss.alertHudVisual, ss.alertSound, ss.alertType = alert.visual_alert, alert.audible_alert, alert.alert_type


def set_engaged(e: Edit, on: bool, state=None) -> None:
  """openpilot's engagement as the UI reads it: selfdriveState, MADS in selfdriveStateSP, carControl."""
  if e.name == 'selfdriveState':
    e.msg.enabled = e.msg.active = on
    e.msg.state = state if state is not None else (OPState.enabled if on else OPState.disabled)
  elif e.name == 'selfdriveStateSP':
    mads = e.msg.mads
    mads.enabled = mads.active = on
    mads.state = MADSState.enabled if on else MADSState.disabled
  elif e.name == 'carControl':
    e.msg.enabled = e.msg.latActive = e.msg.longActive = on


def set_lead(e: Edit, which: str, d_rel: float, y_rel: float = 0.0, v_rel: float = 0.0, radar: bool = True) -> None:
  """A lead in radarState (which: leadOne or leadTwo), d_rel m ahead and y_rel m to the left."""
  d_rel, y_rel, v_rel = float(d_rel), float(y_rel), float(v_rel)
  if e.name == 'radarState':
    lead = getattr(e.msg, which)
    lead.present, lead.radar, lead.modelProb = True, radar, 0.95
    lead.dRel, lead.yRel, lead.vRel = d_rel, y_rel, v_rel
    lead.vLead = lead.vLeadK = max(0.0, v_rel + 25.0)
    lead.aLeadK = 0.0
  elif e.name == 'longitudinalPlan' and which == 'leadOne':
    e.msg.hasLead = True


def no_lead(e: Edit, which: str) -> None:
  if e.name == 'radarState':
    getattr(e.msg, which).present = False


def bend_model(m, dy: float = 0.0, k: float = 0.0, path_dy=None) -> None:
  """Move the model's lines and road edges dy m right (the car moving left of them), bend them and the path into a
  curve of curvature k (1/m, right positive), and add path_dy(x) to the path, such as a lane change plan. The path
  doesn't take dy: it starts at the car."""
  def move(xs, ys, extra=None, shift=0.0):
    x = np.asarray(xs, dtype=np.float64)
    y = np.asarray(ys, dtype=np.float64) + shift + 0.5 * k * x * x
    if extra is not None:
      y = y + extra(x)
    return y.tolist()

  for ln in list(m.laneLines) + list(m.roadEdges):
    ln.y = move(ln.x, ln.y, shift=dy)
  m.position.y = move(m.position.x, m.position.y, path_dy)


def set_speed(e: Edit, v: float) -> None:
  """The car's speed: what the UI shows and what moves the rendered road."""
  if e.name == 'carState':
    e.msg.vEgo = e.msg.vEgoCluster = e.msg.vEgoRaw = float(v)
    e.msg.standstill = v < 0.1


# ---------- the scenarios ----------

def _lane_change(direction: int) -> Callable[[Edit], None]:
  """Blinker, wait, move over one lane (the lines, edges and path move with the car), finish."""
  sign = 1.0 if direction == LCD.right else -1.0
  left = direction == LCD.left

  def phase(t: float):
    if t < 1.0:
      return LCS.off, 0.0
    t -= 1.0
    if t < LC_WAIT:
      return LCS.preLaneChange, 0.0
    if t < LC_WAIT + LC_MOVE:
      return LCS.laneChangeStarting, LANE_W * float(smoothstep((t - LC_WAIT) / LC_MOVE))
    if t < LC_WAIT + LC_MOVE + LC_FINISH:
      return LCS.laneChangeFinishing, LANE_W
    return LCS.off, 0.0  # in the new lane: the logged lines are its lines

  def edit(e: Edit) -> None:
    state, moved = phase(e.t)
    if e.name == 'modelV2':
      e.msg.meta.laneChangeState = state
      e.msg.meta.laneChangeDirection = direction if state != LCS.off else LCD.none
      if state in (LCS.laneChangeStarting, LCS.laneChangeFinishing):
        rest = LANE_W - moved
        bend_model(e.msg, dy=-sign * moved, path_dy=lambda x: sign * rest * smoothstep(x / LC_PLAN_X))
    elif e.name == 'carState':
      on = state in (LCS.preLaneChange, LCS.laneChangeStarting)
      e.msg.leftBlinker, e.msg.rightBlinker = on and left, on and not left
    elif e.name == 'selfdriveState':
      if state == LCS.preLaneChange:
        show_alert(e.msg, event_alert(EventName.preLaneChangeLeft if left else EventName.preLaneChangeRight, 'warning'))
      elif state == LCS.laneChangeStarting:
        show_alert(e.msg, event_alert(EventName.laneChange, 'warning'))
  return edit


def _lane_change_blocked(e: Edit) -> None:
  """Left blinker with a car in the left blind spot: the lane change waits."""
  blocked = 1.0 <= e.t < 6.0
  if e.name == 'modelV2':
    e.msg.meta.laneChangeState = LCS.preLaneChange if blocked else LCS.off
    e.msg.meta.laneChangeDirection = LCD.left if blocked else LCD.none
  elif e.name == 'carState':
    e.msg.leftBlinker = e.msg.leftBlindspot = blocked
  elif e.name == 'selfdriveState' and blocked:
    show_alert(e.msg, event_alert(EventName.laneChangeBlocked, 'warning'))


def _blind_spots(e: Edit) -> None:
  """A car passes through the right blind spot, then the left; no blinker."""
  if e.name == 'carState':
    e.msg.rightBlindspot = 0.5 <= e.t < 3.5
    e.msg.leftBlindspot = 4.5 <= e.t < 7.5


def _follow(e: Edit) -> None:
  """A lead at a steady gap that eases closer and back; radar first, then vision only."""
  d = 30.0 + 8.0 * np.cos(e.t * 2 * np.pi / 10.0)
  v_rel = -8.0 * 2 * np.pi / 10.0 * np.sin(e.t * 2 * np.pi / 10.0)
  set_lead(e, 'leadOne', d, v_rel=v_rel, radar=e.t < 6.0)
  no_lead(e, 'leadTwo')


def _hard_brake(e: Edit) -> None:
  """The lead brakes hard and the gap closes: forward collision warning, then the lead pulls away."""
  if e.t < 5.0:
    d, v_rel = 45.0 - 39.0 * float(smoothstep(e.t / 5.0)), -12.0 * float(np.sin(np.pi * e.t / 5.0))
  else:
    d, v_rel = 6.0 + 4.0 * (e.t - 5.0), 4.0
  set_lead(e, 'leadOne', d, v_rel=v_rel)
  no_lead(e, 'leadTwo')
  if e.name == 'radarState':
    e.msg.leadOne.deprecated.fcw = 3.0 <= e.t < 5.5
  elif e.name == 'selfdriveState' and 3.0 <= e.t < 5.5:
    show_alert(e.msg, event_alert(EventName.fcw, 'permanent'))


def _cut_in(e: Edit) -> None:
  """A car in the lane to the left, ahead, moves into this lane close in front, then drops back."""
  y = LANE_W * (1.0 - float(smoothstep((e.t - 2.0) / 3.0)))
  d = 16.0 + (1.5 * (e.t - 5.0) if e.t > 5.0 else 0.0)
  if e.t < 2.0:  # beside: the second lead; the lane ahead is clear
    no_lead(e, 'leadOne')
    set_lead(e, 'leadTwo', d, y_rel=y, v_rel=1.0)
  else:
    set_lead(e, 'leadOne', d, y_rel=y, v_rel=-1.0 if e.t < 5.0 else 1.5)
    no_lead(e, 'leadTwo')


def _stop_and_go(e: Edit) -> None:
  """Slow behind a lead to a stop, wait, then pull away behind it."""
  t = e.t
  if t < 6.0:
    f = 1.0 - float(smoothstep(t / 6.0))
  elif t < 11.0:
    f = 0.0
  else:
    f = float(smoothstep((t - 11.0) / 6.0))
  v = 22.0 * f
  set_speed(e, v)
  set_lead(e, 'leadOne', 4.0 + 1.2 * v, v_rel=0.0)
  no_lead(e, 'leadTwo')
  if e.name == 'carState':
    e.msg.aEgo = -3.0 if t < 6.0 else (1.5 if t >= 11.0 else 0.0)


def _curves(e: Edit) -> None:
  """An S bend: right, then left, tighter than most roads (150 m radius)."""
  k = (1 / 150.0) * float(np.sin(np.pi * e.t / 6.0)) if e.t < 12.0 else 0.0
  if e.name == 'modelV2':
    bend_model(e.msg, k=k)
    v = float(np.asarray(e.msg.velocity.x)[0]) if len(e.msg.velocity.x) else 20.0
    e.msg.orientationRate.z = [v * k] * len(e.msg.orientationRate.z)
  elif e.name == 'carState':
    e.msg.steeringAngleDeg = float(np.degrees(np.arctan(2.9 * k)) * 15.0)
  elif e.name == 'selfdriveState' and abs(k) > 0.9 / 150.0:
    show_alert(e.msg, event_alert(EventName.steerSaturated, 'warning'))


def _speeds(e: Edit) -> None:
  """The set speed steps up, and the speed limit changes from 45 to 55 mph (the sign shows if its setting is on)."""
  set_kph = (60 if e.t < 4.0 else 65) * MPH * 3.6
  limit = (45 if e.t < 5.0 else 55) * MPH
  if e.name == 'carState':
    e.msg.vCruise = e.msg.vCruiseCluster = set_kph
    e.msg.cruiseState.speed = e.msg.cruiseState.speedCluster = set_kph / 3.6
  elif e.name == 'controlsState':
    e.msg.deprecated.vCruise = e.msg.deprecated.vCruiseCluster = set_kph
  elif e.name == 'longitudinalPlanSP':
    r = e.msg.speedLimit.resolver
    r.speedLimit = r.speedLimitLast = r.speedLimitFinal = r.speedLimitFinalLast = limit
    r.speedLimitValid = r.speedLimitLastValid = True
    r.source = custom.LongitudinalPlanSP.SpeedLimit.Source.map
    a = e.msg.speedLimit.assist
    a.enabled, a.active = True, 5.0 <= e.t < 7.0
    a.state = custom.LongitudinalPlanSP.SpeedLimit.AssistState.adapting if 5.0 <= e.t < 7.0 else \
      custom.LongitudinalPlanSP.SpeedLimit.AssistState.active


def _gas_override(e: Edit) -> None:
  """The driver presses the gas: openpilot keeps steering and stops controlling speed."""
  on = 1.0 <= e.t < 5.0
  if not on:
    return
  if e.name == 'carState':
    e.msg.gasPressed = True
  elif e.name == 'selfdriveState':
    e.msg.state = OPState.overriding
  elif e.name == 'carControl':
    e.msg.longActive = False
    e.msg.cruiseControl.override = True
  elif e.name == 'modelV2':  # the event the UI reads it from; sent alongside, as selfdrived sends it on change
    ev = messaging.new_message('onroadEvents', 1)
    ev.onroadEvents[0].name = EventName.gasPressedOverride
    ev.onroadEvents[0].overrideLongitudinal = True
    e.extra.append(('onroadEvents', ev))


def _steer_override(e: Edit) -> None:
  """The driver steers: lateral is overridden."""
  if not 1.0 <= e.t < 4.0:
    return
  if e.name == 'carState':
    e.msg.steeringPressed = True
    e.msg.steeringTorque = 120.0
  elif e.name == 'selfdriveState':
    e.msg.state = OPState.overriding
  elif e.name == 'selfdriveStateSP':
    e.msg.mads.state = MADSState.overriding
  elif e.name == 'carControl':
    e.msg.latActive = False


def _disengage(e: Edit) -> None:
  """The brake disengages openpilot; it is engaged again 5 s later."""
  if 1.0 <= e.t < 6.0:
    set_engaged(e, False)
    if e.name == 'carState':
      e.msg.brakePressed = e.t < 2.0


def _distracted(e: Edit) -> None:
  """The driver looks away: the three distraction alerts, in turn."""
  if e.name != 'selfdriveState' or e.t < 1.0:
    return
  stage = EventName.driverDistracted1 if e.t < 4.0 else EventName.driverDistracted2 if e.t < 7.0 \
    else EventName.driverDistracted3
  show_alert(e.msg, event_alert(stage, 'permanent'))


def _take_control(e: Edit) -> None:
  """Steering assist becomes unavailable: the full-screen take control alert, then openpilot disengages."""
  if e.name == 'selfdriveState' and 1.0 <= e.t < 4.0:
    e.msg.state = OPState.softDisabling
    show_alert(e.msg, event_alert(EventName.steerTempUnavailable, 'softDisable'))
  elif 4.0 <= e.t < 6.0:
    set_engaged(e, False)


def _faded_lines(e: Edit) -> None:
  """Worn lines: the model grows unsure of them and they fade, then come back."""
  if e.name == 'modelV2':
    fade = float(np.sin(np.pi * min(e.t, 8.0) / 8.0))
    e.msg.laneLineProbs = [p * (1.0 - 0.95 * fade) for p in e.msg.laneLineProbs]
    e.msg.laneLineStds = [s + 1.5 * fade for s in e.msg.laneLineStds]


SCENARIOS: list[Scenario] = [
  Scenario('lane_change_left', 'lane change left', 8.0, _lane_change(LCD.left)),
  Scenario('lane_change_right', 'lane change right', 8.0, _lane_change(LCD.right)),
  Scenario('lane_change_blocked', 'lane change blocked', 7.0, _lane_change_blocked),
  Scenario('blind_spots', 'blind spots', 8.0, _blind_spots),
  Scenario('follow', 'following a lead', 12.0, _follow),
  Scenario('hard_brake', 'lead brakes hard', 9.0, _hard_brake),
  Scenario('cut_in', 'cut-in', 9.0, _cut_in),
  Scenario('stop_and_go', 'stop and go', 18.0, _stop_and_go),
  Scenario('curves', 'S bend', 12.0, _curves),
  Scenario('speeds', 'set speed and speed limit', 9.0, _speeds),
  Scenario('gas_override', 'gas override', 6.0, _gas_override),
  Scenario('steer_override', 'driver steering', 5.0, _steer_override),
  Scenario('disengage', 'brake disengage', 8.0, _disengage),
  Scenario('distracted', 'distracted driver', 10.0, _distracted),
  Scenario('take_control', 'take control', 7.0, _take_control),
  Scenario('faded_lines', 'faded lane lines', 9.0, _faded_lines),
]
BY_NAME = {s.name: s for s in SCENARIOS}


def pick(spec: str) -> list[Scenario]:
  """'all', 'none', or names separated by commas."""
  if spec == 'all':
    return list(SCENARIOS)
  if spec == 'none':
    return []
  names = [n.strip() for n in spec.split(',') if n.strip()]
  unknown = [n for n in names if n not in BY_NAME]
  if unknown:
    raise ValueError(f"unknown scenario {', '.join(unknown)}; known: {', '.join(BY_NAME)}")
  return [BY_NAME[n] for n in names]


class Player:
  """Runs the scenarios in turn, GAP s apart, looping, and edits each message for the one running."""

  def __init__(self, scenarios: list[Scenario], engaged: bool = True, label: bool = True):
    self.scenarios, self.engaged, self.label = scenarios, engaged, label
    self.cycle = sum(s.duration + GAP for s in scenarios)
    self._last: str | None = None

  def current(self, t: float) -> tuple[Scenario | None, float]:
    """The scenario running t s into the replay and the s into it; None in a gap."""
    if not self.scenarios:
      return None, 0.0
    t %= self.cycle
    for s in self.scenarios:
      if t < GAP:
        return None, 0.0
      t -= GAP
      if t < s.duration:
        return s, t
      t -= s.duration
    return None, 0.0

  def edit(self, name: str, b, t: float) -> list:
    """Edit message b (an event builder) of service name, t s into the replay. Returns more messages to send."""
    scenario, st = self.current(t)
    now = scenario.name if scenario else None
    extra: list = []
    if now != self._last:
      print('scenario', now or '-', flush=True)
      extra.append(('onroadEvents', messaging.new_message('onroadEvents', 0)))  # clear an event a scenario sent
      self._last = now
    e = Edit(name, getattr(b, name), b, float(st), extra)
    if self.engaged:
      set_engaged(e, True)
    if scenario is not None:
      scenario.edit(e)
    if name == 'selfdriveState' and self.label and scenario is not None and e.msg.alertSize == AlertSize.none:
      e.msg.alertText1, e.msg.alertText2 = f"Sim: {scenario.title}", ""
      e.msg.alertSize, e.msg.alertStatus, e.msg.alertType = AlertSize.small, AlertStatus.normal, 'uiSim/label'
    return e.extra
