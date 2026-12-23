import time
from types import SimpleNamespace

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase

from bluepilot.selfdrive.selfdrived.steer_limit_bp import (CLEARANCE, HALF_WIDTH, HOLD_FRAMES, LAG_FRAMES, LINE_PROB,
                                                            NEAR_HOLD_FRAMES, NOTE_PARAM, NOTE_READ_FRAMES, SERVICE,
                                                            SHORTFALL, SteerLimitBP)

V = 20.  # m/s
ASKED = 2.5  # m/s^2 of turn asked, to the left
MADE = ASKED / V  # rad/s of yaw that makes all of it
LaneChangeState = log.LaneChangeState


def _status(alert: bool):
  msg = messaging.new_message(SERVICE)
  msg.controllerStateBP.lateral.pscmLimitAlert = alert
  return messaging.log_from_bytes(msg.to_bytes())


class _SM(messaging.SubMaster):
  """The service's SubMaster with nothing new on its socket: each status is handed in as received at a given time, and
  each read runs SubMaster's own bookkeeping (alive) at the time of the read."""
  def update(self, timeout: int = 100) -> None:
    self.update_msgs(time.monotonic(), [])

  def limit(self, alert: bool, age: float = 0.) -> None:
    self.update_msgs(time.monotonic() - age, [_status(alert)])


def _helper(alert: bool | None, age: float = 0.) -> tuple[SteerLimitBP, _SM]:
  """The helper with the library's last status (None: none received), received age seconds ago."""
  sm = _SM([SERVICE])
  if alert is not None:
    sm.limit(alert, age)
  return SteerLimitBP(sm), sm


def _lanes(clearance: float = 0.8, prob: float = 0.9, lane_change=LaneChangeState.off):
  """modelV2's lane lines with the car's side `clearance` m inside each of the two nearest (y to the right), and its
  lane change state."""
  y = HALF_WIDTH + clearance
  lines = [SimpleNamespace(y=[-y - 3.6]), SimpleNamespace(y=[-y]), SimpleNamespace(y=[y]), SimpleNamespace(y=[y + 3.6])]
  return SimpleNamespace(laneLines=lines, laneLineProbs=[prob] * 4, meta=SimpleNamespace(laneChangeState=lane_change))


class _Drive:
  """selfdrived's frames, one call each, inside its gate."""
  def __init__(self, helper: SteerLimitBP):
    self.helper = helper
    self.frame = 0
    self.model = None  # no lane lines

  def run(self, frames: int, asked: float = ASKED, yaw: float | None = MADE, speed: float = V) -> list[bool]:
    out = []
    for _ in range(frames):
      out.append(self.helper.saturated(self.frame, asked, speed, yaw, self.model))
      self.frame += 1
    return out

  def short(self, frames: int, asked: float = ASKED, by: float = SHORTFALL + 0.2) -> list[bool]:
    """The car makes `by` m/s^2 less of the turn than asked."""
    return self.run(frames, asked, (asked - by) / V if asked > 0 else (asked + by) / V)


class TestSteerLimitBP(OpenpilotTestCase):
  def test_the_note_needs_its_setting(self):
    """Show Steering at Limit (off by default) decides whether selfdrived shows the note; the limit is tracked either
    way, and the alert doesn't depend on it."""
    drive = _Drive(_helper(True)[0])
    drive.run(100)
    self.assertTrue(drive.helper.at_limit)
    self.assertFalse(drive.helper.note)
    Params().put_bool(NOTE_PARAM, True)
    drive.run(NOTE_READ_FRAMES)  # read again within a second
    self.assertTrue(drive.helper.note)
    self.assertTrue(any(drive.short(HOLD_FRAMES + 5)), "the alert with the note on")
    self.assertFalse(drive.helper.note, "never the note and the alert together")
    Params().put_bool(NOTE_PARAM, False)
    drive.run(NOTE_READ_FRAMES + 1)
    self.assertTrue(drive.helper.at_limit)
    self.assertFalse(drive.helper.note)

  def test_the_alert_without_the_note(self):
    drive = _Drive(_helper(True)[0])
    self.assertTrue(any(drive.short(HOLD_FRAMES + 5)))

  def test_at_the_limit_and_holding_the_turn(self):
    """The Super Duty's case: the module reports its limit in the curve, the truck makes the turn. No alert, only the
    quiet indicator."""
    drive = _Drive(_helper(True)[0])
    self.assertFalse(any(drive.run(300)))
    self.assertTrue(drive.helper.at_limit)

  def test_the_indicator_gives_way_to_the_alert(self):
    """Running wide: the indicator while the shortfall builds, then the alert in its place."""
    drive = _Drive(_helper(True)[0])
    drive.short(HOLD_FRAMES - 2)
    self.assertTrue(drive.helper.at_limit)
    self.assertTrue(any(drive.short(5)))
    self.assertFalse(drive.helper.at_limit)

  def test_no_indicator_below_the_limit_or_on_a_straight(self):
    drive = _Drive(_helper(False)[0])
    drive.run(100)
    self.assertFalse(drive.helper.at_limit)
    drive = _Drive(_helper(True)[0])
    drive.run(100, asked=0.9, yaw=0.9 / V)
    self.assertFalse(drive.helper.at_limit)

  def test_at_the_limit_and_running_wide(self):
    """The shortfall held for HOLD with the module at its limit raises it, and not a frame before."""
    drive = _Drive(_helper(True)[0])
    out = drive.short(HOLD_FRAMES + 50)
    self.assertEqual(out.index(True), HOLD_FRAMES - 1)
    self.assertTrue(all(out[HOLD_FRAMES - 1:]))

  def test_to_the_right(self):
    drive = _Drive(_helper(True)[0])
    self.assertTrue(any(drive.short(HOLD_FRAMES + 10, asked=-ASKED)))

  def test_turning_the_other_way_is_short(self):
    """The car yawing away from the turn asked is the whole request short and more."""
    drive = _Drive(_helper(True)[0])
    self.assertTrue(any(drive.run(HOLD_FRAMES + 10, yaw=-MADE)))

  def test_short_by_less_than_the_threshold(self):
    drive = _Drive(_helper(True)[0])
    self.assertFalse(any(drive.short(300, by=SHORTFALL - 0.05)))

  def test_running_wide_without_the_modules_word(self):
    """Running wide with the module below its limit is openpilot's own check's case (selfdrived, unchanged), not this."""
    drive = _Drive(_helper(False)[0])
    self.assertFalse(any(drive.short(300)))

  def test_not_on_a_straight(self):
    """selfdrived's `turning`: over 1.0 m/s^2 asked. A shortfall on a gentle bend is no alert."""
    drive = _Drive(_helper(True)[0])
    self.assertFalse(any(drive.run(300, asked=0.9, yaw=0.)))

  def test_into_a_curve_faster_than_the_car_follows(self):
    """The request rising by 1 m/s^2 every 0.1 s, the car a response lag (LAG) behind: no shortfall on the way in."""
    drive = _Drive(_helper(True)[0])
    asked = [min(1. + 0.1 * i, 4.) for i in range(200)]
    out = [drive.helper.saturated(i, a, V, asked[max(i - LAG_FRAMES + 1, 0)] / V) for i, a in enumerate(asked)]
    self.assertFalse(any(out))

  def test_once_per_curve(self):
    """The module flickers off and back on, and the shortfall comes and goes, through one curve: one alert. A new
    curve, after the request has dropped below the turn threshold, can raise it again."""
    helper, sm = _helper(True)
    drive = _Drive(helper)
    self.assertTrue(any(drive.short(HOLD_FRAMES + 20)))
    sm.limit(False)
    self.assertFalse(any(drive.short(20)))
    sm.limit(True)
    self.assertFalse(any(drive.short(HOLD_FRAMES + 50)))
    self.assertFalse(any(drive.run(50)))  # holding the turn
    self.assertFalse(any(drive.short(HOLD_FRAMES + 50)))
    self.assertFalse(any(drive.run(10, asked=0.5, yaw=0.5 / V)))  # out of the curve
    self.assertTrue(any(drive.short(LAG_FRAMES + HOLD_FRAMES)))  # the next one, once the lag has passed

  def test_a_frame_missed_starts_over(self):
    """selfdrived calls this only inside its gate: a frame missed is the driver's hands on the wheel (or openpilot's
    own check raising it). The shortfall's hold starts over after it."""
    drive = _Drive(_helper(True)[0])
    self.assertFalse(any(drive.short(HOLD_FRAMES - 10)))
    drive.frame += 1
    self.assertFalse(any(drive.short(HOLD_FRAMES - 10)))
    self.assertTrue(any(drive.short(20)))

  def test_without_a_pose(self):
    """No calibrated pose yet: nothing to measure the turn by, so no alert."""
    drive = _Drive(_helper(True)[0])
    self.assertFalse(any(drive.run(300, yaw=None)))

  def test_a_car_that_publishes_no_status(self):
    """Every car but a BluePilot-steered Ford: controllerStateBP is never seen, and openpilot's own check is the only one."""
    drive = _Drive(_helper(None)[0])
    self.assertFalse(any(drive.short(300)))

  def test_not_on_a_stale_status(self):
    """The car process stopped publishing: a status older than ten of its frames counts for nothing."""
    drive = _Drive(_helper(True, age=0.5)[0])
    self.assertFalse(any(drive.short(300)))


class TestSteerLimitBPLaneLine(OpenpilotTestCase):
  """The long fast curve: the car makes the turn asked of it, the request falls short of the road, and the car drifts
  to the outer line."""
  def _curve(self, alert: bool = True):
    helper, sm = _helper(alert)
    drive = _Drive(helper)
    drive.model = _lanes()
    drive.run(50)  # into the curve, the module at its limit, well inside the lane
    sm.limit(False)  # the flag drops before the car reaches the line
    return drive, sm

  def test_drifting_to_the_outer_line(self):
    drive, _ = self._curve()
    self.assertFalse(any(drive.run(100)))
    drive.model = _lanes(CLEARANCE - 0.05)
    out = drive.run(NEAR_HOLD_FRAMES + 20)
    self.assertEqual(out.index(True), NEAR_HOLD_FRAMES - 1)

  def test_over_the_line(self):
    drive, _ = self._curve()
    drive.model = _lanes(-0.5)
    self.assertTrue(any(drive.run(NEAR_HOLD_FRAMES + 5)))

  def test_to_the_right_it_is_the_left_line(self):
    helper = _helper(True)[0]
    drive = _Drive(helper)
    drive.model = _lanes()
    drive.run(50, asked=-ASKED, yaw=-MADE)
    lanes = _lanes()
    lanes.laneLines[2].y = [HALF_WIDTH]  # the inner (right) line close: not the one a right turn runs wide to
    drive.model = lanes
    self.assertFalse(any(drive.run(100, asked=-ASKED, yaw=-MADE)))
    lanes.laneLines[1].y = [-HALF_WIDTH]  # the outer (left) one
    self.assertTrue(any(drive.run(NEAR_HOLD_FRAMES + 5, asked=-ASKED, yaw=-MADE)))

  def test_at_the_line_only_briefly(self):
    drive, _ = self._curve()
    drive.model = _lanes(0.)
    drive.run(NEAR_HOLD_FRAMES - 5)
    drive.model = _lanes()
    drive.run(1)
    drive.model = _lanes(0.)
    self.assertFalse(any(drive.run(NEAR_HOLD_FRAMES - 5)))

  def test_without_the_modules_flag_in_the_curve(self):
    """Near the line with the module below its limit throughout: not this check's case."""
    drive, _ = self._curve(alert=False)
    drive.model = _lanes(0.)
    self.assertFalse(any(drive.run(300)))

  def test_the_flag_is_forgotten_after_the_curve(self):
    drive, _ = self._curve()
    drive.run(10, asked=0.5, yaw=0.5 / V)  # out of the curve
    drive.model = _lanes(0.)
    self.assertFalse(any(drive.run(300)), "the next curve, the module never at its limit in it")

  def test_a_line_the_model_is_unsure_of(self):
    drive, _ = self._curve()
    drive.model = _lanes(0., prob=LINE_PROB - 0.1)
    self.assertFalse(any(drive.run(300)))

  def test_no_lane_lines(self):
    drive, _ = self._curve()
    drive.model = SimpleNamespace(laneLines=[], laneLineProbs=[])
    self.assertFalse(any(drive.run(300)))

  def test_once_per_curve_with_the_shortfall(self):
    """The shortfall's alert and the line's are one alert per curve between them."""
    helper = _helper(True)[0]
    drive = _Drive(helper)
    drive.model = _lanes()
    self.assertTrue(any(drive.short(HOLD_FRAMES + 20)))
    drive.run(20)
    drive.model = _lanes(0.)
    self.assertFalse(any(drive.run(300)))

  def test_openpilots_own_alert_is_no_gap(self):
    """selfdrived calls this on every frame in its gate, whichever check raises the alert, so after it the curve's
    alert is spent: a frame missed is the gate closing, not openpilot's own check firing."""
    drive, _ = self._curve()
    drive.model = _lanes(0.)
    self.assertTrue(any(drive.run(NEAR_HOLD_FRAMES + 5)))
    drive.model = _lanes()
    drive.run(50)
    drive.model = _lanes(0.)
    self.assertFalse(any(drive.run(300)))

  def test_a_lane_change_to_the_outside_of_the_curve(self):
    """Moving out a lane in the curve crosses the outer line on purpose: no alert, while the car's side nears and
    crosses it, after the model's lines move to the new lane, or once it is in the new lane."""
    drive, _ = self._curve()
    for clearance in (0.5, 0., -0.5, -1.0):
      drive.model = _lanes(clearance, lane_change=LaneChangeState.laneChangeStarting)
      self.assertFalse(any(drive.run(NEAR_HOLD_FRAMES + 5)), clearance)
    drive.model = _lanes(lane_change=LaneChangeState.laneChangeFinishing)
    self.assertFalse(any(drive.run(50)))
    drive.model = _lanes()
    self.assertFalse(any(drive.run(300)), "in the new lane, inside its lines")

  def test_the_line_counts_again_after_the_lane_change(self):
    drive, _ = self._curve()
    drive.model = _lanes(-0.5, lane_change=LaneChangeState.laneChangeStarting)
    drive.run(50)
    drive.model = _lanes(0.)
    out = drive.run(NEAR_HOLD_FRAMES + 5)
    self.assertEqual(out.index(True), NEAR_HOLD_FRAMES - 1, "held anew once the lane change is over")

  def test_waiting_to_change_lanes_still_counts(self):
    """preLaneChange: the blinker is on and the car hasn't started to move over, so drifting out is running wide."""
    drive, _ = self._curve()
    drive.model = _lanes(0., lane_change=LaneChangeState.preLaneChange)
    self.assertTrue(any(drive.run(NEAR_HOLD_FRAMES + 5)))

  def test_the_shortfall_still_applies_in_a_lane_change(self):
    drive = _Drive(_helper(True)[0])
    drive.model = _lanes(-0.5, lane_change=LaneChangeState.laneChangeStarting)
    self.assertTrue(any(drive.short(HOLD_FRAMES + 5)))
